"""Run the M4 Rule policy in the existing RoomNav interpreter, without ROS."""
from contextlib import closing
import json
from pathlib import Path
import socket
import sys


def run(channel, config):
    root = Path(config["root"])
    sys.path[:0] = [str(root / "src"), str(Path(__file__).parent)]
    from worker import project, verify
    from roomnav.multidoor import MultiDoorSearchSession, TERMINAL
    from roomnav.offline_video import iter_video
    from roomnav.rgb_perception import YOLOWorldDetector
    from roomnav.search_io import EpisodeLog, rgb_command

    def send(row):
        channel.sendall((json.dumps(row, allow_nan=False) + "\n").encode())

    path = Path(config["output"])
    session = MultiDoorSearchSession(config["session"], config["target"],
                                     origin="recorded_video", policy="rule")
    detector = YOLOWorldDetector(weights=config["weights"], device=config["device"])
    log = EpisodeLog(path)
    seq = 0

    def apply(cmd, **kwargs):
        nonlocal seq
        session.apply(cmd, **kwargs)
        log.flush(session)
        seq += 1
        row = session.records[-1]
        event = project(session, row, seq)
        if cmd["type"] == "frame":
            data = cmd["perception"]
            ocr = data["ocr"]
            event.update(
                image_size=cmd["image_size"], source_frame=cmd["source_frame"],
                rgb_sha256=cmd["rgb_sha256"], detections=data["detections"], ocr=ocr,
                detector_s=row["timing"]["detector_s"], ocr_s=row["timing"]["ocr_s"],
            )
            if data["perception_error"] or any(r["error"] for r in ocr):
                raise RuntimeError(f"Perception failed at {event['frame_id']}. Inspect local log.")
        send({"event": event})

    try:
        log.flush(session)
        frames = iter_video(Path(config["video"]), stride=config["stride"])
        with closing(frames):
            for n, frame in enumerate(frames, 1):
                cmd, timing = rgb_command(frame, detector, origin=session.origin)
                apply(cmd, rgb=frame.rgb, timing=timing)
                # A recorded route cannot acknowledge actions or reselect a lost door.
                if session.recovery:
                    apply({"type": "fail", "at_s": session.last_at,
                           "reason": "missing_operator_reacquisition"})
                    break
                if session.state in TERMINAL or n == config["frames"]:
                    break
        if session.state not in TERMINAL:
            apply({"type": "fail", "at_s": max(0, session.last_at),
                   "reason": "video_or_frame_budget_ended"})
    finally:
        log.close()

    summary, _ = verify(root, path)
    send({"summary": summary})


if __name__ == "__main__":
    with socket.socket(fileno=int(sys.argv[1])) as sock:
        run(sock, json.loads(sys.argv[2]))
