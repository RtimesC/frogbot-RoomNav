"""Compare an installed video_m4 node against an independent RoomNav CLI run."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import time

import rclpy
from std_msgs.msg import String


def read_log(path):
    return [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines()]


def check(source, actual, status, diagnostics):
    assert len(source) == len(actual) == len(status) + 1
    assert source[0] == actual[0]
    assert [d["phase"] for d in diagnostics] == ["started", "complete"], diagnostics
    summary = diagnostics[-1]
    final = source[-1]["output"]
    assert summary["terminal"] == final["state"], "terminal"
    assert summary["reason"] == final["failure_reason"], "reason"
    assert all(d["target"] == final["target"] for d in diagnostics), "diagnostic target"
    assert summary["strict_replay"] and summary["events"] == len(status)
    assert summary["frames"] == sum(e["event"] == "frame" for e in status)
    expected = dict(session_id=source[0]["session_id"], schema="roomnav.video.v1",
                    origin="recorded_video", policy="rule", mode="video", run_id=summary["run_id"])
    assert expected["run_id"], "run_id"
    for topic, messages in (("status", status), ("diagnostics", diagnostics)):
        for index, message in enumerate(messages):
            for field, value in expected.items():
                assert message[field] == value, (topic, index, field)
            assert message["motion_authorized"] is False, (topic, index, "motion_authorized")
    ocr_frames = 0
    frame_id, source_s, clock = None, None, "unknown"
    for i, (ref, row, event) in enumerate(zip(source[1:], actual[1:], status), 1):
        assert row["input"] == ref["input"], f"Independent inference differs at event {i}"
        assert row["output"] == ref["output"], f"Decision differs at event {i}"
        cmd = ref["input"]
        assert event["event"] == cmd["type"] and event["seq"] == i
        assert event["event_s"] == cmd["at_s"]
        if cmd["type"] == "frame":
            if any(item["readings"] for item in cmd["perception"]["ocr"]):
                ocr_frames += 1
            frame_id = cmd["perception"]["frame"]["frame_id"]
            source_frame = cmd.get("source_frame")
            source_s = source_frame["timestamp_s"] if source_frame else None
            clock = cmd.get("capture_clock") or ("source_pts" if source_frame else "unknown")
            for k in ("source_frame", "rgb_sha256", "image_size"):
                assert cmd[k] == event[k], (i, k)
            for k in ("detections", "ocr"):
                assert cmd["perception"][k] == event[k], (i, k)
            for k in ("detector_s", "ocr_s"):
                assert row["timing"][k] == event[k], (i, k)
        assert event["frame_id"] == frame_id
        assert event["source_s"] == source_s, (i, "source_s")
        assert event["capture_clock"] == clock, (i, "capture_clock")
        for k in ("target", "advice", "state", "active_track", "active_landmark", "failure_reason"):
            assert event[k] == ref["output"][k], (i, k)
    assert summary["ocr_frames"] == ocr_frames, "ocr_frames"
    print(f"PASS {summary['frames']} frames, {len(status)} events, "
          f"{summary['ocr_frames']} frames with OCR, terminal={summary['reason']}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("video", type=Path)
    parser.add_argument("reference", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--expect-duplicate-stop", action="store_true",
                        help="Require the two-frame duplicate RGB regression scenario")
    parser.add_argument("--device", default="cpu")
    parser.add_argument("--stride", type=int, default=15)
    parser.add_argument("--root", type=Path, default=Path.home() / "projects/room-sign-guided-navigation")
    args = parser.parse_args()
    if os.environ.get("ROS_LOCALHOST_ONLY") != "1":
        parser.error("Use ROS_LOCALHOST_ONLY=1")
    source = read_log(args.reference)
    status, diagnostics = [], []
    cmd = ["ros2", "run", "roomnav_bridge", "video_m4", str(args.video),
           "--output", str(args.output), "--root", str(args.root),
           "--device", args.device, "--stride", str(args.stride),
           "--session", source[0]["session_id"], "--target", source[0]["target"], "--wait", "12"]
    rclpy.init()
    node = rclpy.create_node("roomnav_video_test")
    try:
        node.create_subscription(String, "/roomnav/status",
                                 lambda msg: status.append(json.loads(msg.data)), 512)
        node.create_subscription(String, "/roomnav/diagnostics",
                                 lambda msg: diagnostics.append(json.loads(msg.data)), 20)
        with subprocess.Popen(cmd) as process:
            deadline = time.monotonic() + 600
            try:
                while process.poll() is None:
                    if time.monotonic() > deadline:
                        raise TimeoutError("Inference timed out")
                    rclpy.spin_once(node, timeout_sec=0.1)
                assert process.returncode == 0, process.returncode
                end = time.monotonic() + 3
                while (len(diagnostics) < 2 or len(status) < len(source)-1) and time.monotonic() < end:
                    rclpy.spin_once(node, timeout_sec=0.05)
            finally:
                if process.poll() is None:
                    process.terminate()
        check(source, read_log(args.output), status, diagnostics)
        if args.expect_duplicate_stop:
            assert len(status) == 2
            first, stop = status
            assert first["rgb_sha256"] == stop["rgb_sha256"]
            assert (first["frame_id"], first["source_s"]) == ("video_frame_00000000", 0.0)
            assert (stop["frame_id"], stop["source_s"]) == ("video_frame_00000001", 0.5)
            assert stop["state"] == "STOPPED"
            assert stop["failure_reason"] == "stale_duplicate_or_pre_feedback_frame"
            assert stop["target"] == "LSS119"
            print("PASS duplicate RGB: frame 1 at 0.5s, STOPPED, strict replay complete")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
