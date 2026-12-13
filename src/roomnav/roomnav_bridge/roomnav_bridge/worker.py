"""Isolated RoomNav interpreter. No ROS imports or network endpoints."""
import json
from pathlib import Path
import socket
import sys


def project(session, row, seq):
    cmd, out = row["input"], row["output"]
    if out["motion_authorized"] is not False:
        raise ValueError("M4 replay must be observation only")
    return {
        "seq": seq, "event": cmd["type"], "event_s": cmd["at_s"],
        "frame_id": session.stamp.frame_id if session.stamp else None,
        "capture_clock": session.capture_clock or (
            "source_pts" if session.last_source else "unknown"
        ),
        "source_s": session.last_source.timestamp_s if session.last_source else None,
        "state": out["state"], "active_track": out["active_track"],
        "active_landmark": out["active_landmark"], "advice": out["advice"],
        "failure_reason": out["failure_reason"], "motion_authorized": False,
    }


def verify(root, path):
    sys.path.insert(0, str(root / "src"))
    from roomnav.multidoor import TERMINAL, replay

    events = []

    def capture(session, row):
        events.append(project(session, row, len(events) + 1))

    with path.open(encoding="utf-8") as log:
        session = replay((json.loads(line) for line in log), on_event=capture)
    if not events or session.state not in TERMINAL:
        raise ValueError("Expected a complete M4 episode")
    header = session.records[0]
    return {
        "session_id": header["session_id"], "origin": header["origin"],
        "target": header["target"], "policy": header["policy"],
        "events": len(events), "frames": sum(e["event"] == "frame" for e in events),
        "terminal": session.state.value, "reason": session.failure,
        "worker_python": sys.version.split()[0],
    }, events


def main():
    fd, root, path = sys.argv[1:]
    with socket.socket(fileno=int(fd)) as channel:
        # Never emit a prefix of an episode that fails strict M4 replay.
        summary, events = verify(Path(root), Path(path))
        for row in [summary, *events]:
            channel.sendall((json.dumps(row, allow_nan=False) + "\n").encode())


if __name__ == "__main__":
    main()
