"""Run with the ROS system interpreter after sourcing install/setup.bash."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import tempfile
import time

import rclpy
from std_msgs.msg import String


def run(node, root, path, expected=None):
    received, diagnostics = [], []
    subs = [
        node.create_subscription(String, "/roomnav/status",
                                 lambda msg: received.append(json.loads(msg.data)), 512),
        node.create_subscription(String, "/roomnav/diagnostics",
                                 lambda msg: diagnostics.append(json.loads(msg.data)), 20),
    ]
    topics = set()
    cmd = ["ros2", "run", "roomnav_bridge", "replay_m4", str(path),
           "--root", str(root), "--interval", "0.008", "--wait", "12"]
    try:
        with tempfile.TemporaryFile() as log, subprocess.Popen(
            cmd, stdout=log, stderr=subprocess.STDOUT
        ) as proc:
            until = time.monotonic() + 35
            try:
                while time.monotonic() < until:
                    rclpy.spin_once(node, timeout_sec=0.05)
                    if not topics and received and proc.poll() is None:
                        topics.update(t for t, _ in node.get_publisher_names_and_types_by_node(
                            "roomnav_replay", "/"))
                    if proc.poll() is not None and diagnostics:
                        if not expected or len(received) >= expected[0]:
                            break
                if proc.poll() is None:
                    raise TimeoutError("Replay command timed out")
                log.seek(0)
                detail = log.read().decode()[-1800:]
                if not expected:
                    assert proc.returncode != 0 and not received, detail
                    assert [d["phase"] for d in diagnostics] == ["error"], detail
                    assert diagnostics[0]["run_id"] and not diagnostics[0]["motion_authorized"]
                    print("PASS invalid log rejected before first publication:", path.name)
                    return
                assert proc.returncode == 0, detail
            finally:
                if proc.poll() is None:
                    proc.terminate()
    finally:
        for sub in subs:
            node.destroy_subscription(sub)

    count, policy, frames, terminal, reason = expected
    assert topics - {"/rosout", "/parameter_events"} == {
        "/roomnav/status", "/roomnav/diagnostics"
    }, topics
    assert [d["phase"] for d in diagnostics] == ["verified", "complete"], diagnostics
    summary = diagnostics[-1]
    assert (summary["terminal"], summary["reason"]) == (terminal, reason)
    assert summary["events"] == count and summary["frames"] == frames
    assert summary["policy"] == policy
    assert len(received) == count, len(received)
    assert sum(e["event"] == "frame" for e in received) == frames
    assert all(e["run_id"] == summary["run_id"] and e["mode"] == "replay"
               and e["motion_authorized"] is False for e in diagnostics + received)
    rows = [json.loads(line) for line in path.read_text().splitlines()]
    assert summary["target"] == rows[1]["output"]["target"]
    frame_id, source_s, clock = None, None, "unknown"
    events = [r for r in rows[1:] if "output" in r]
    assert len(events) == count
    for seq, (event, row) in enumerate(zip(received, events), 1):
        cmd = row["input"]
        if cmd["type"] == "frame":
            frame_id = cmd["perception"]["frame"]["frame_id"]
            source = cmd.get("source_frame")
            source_s = source["timestamp_s"] if source else None
            clock = cmd.get("capture_clock") or ("source_pts" if source else "unknown")
        assert (event["source_s"], event["capture_clock"]) == (source_s, clock), seq
        assert (event["seq"], event["event"], event["event_s"], event["frame_id"]) == (
            seq, cmd["type"], cmd["at_s"], frame_id)
        assert event["published_monotonic_ns"] >= event["received_monotonic_ns"]
        for key in ("state", "active_track", "active_landmark", "advice",
                    "target", "failure_reason", "motion_authorized"):
            assert event[key] == row["output"][key], (seq, key)
    print(f"PASS {policy}: {count} matched events, {frames} frames, 0 authorized, "
          f"worker Python {summary['worker_python']}, topics {sorted(topics)}")
    return summary["run_id"]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--root", type=Path, default=Path.home() / "projects/room-sign-guided-navigation")
    root = parser.parse_args().root
    assert os.environ.get("ROS_LOCALHOST_ONLY") == "1", "Use a local-only test domain"
    base = root / "outputs/m4-engineering"
    rclpy.init()
    node = rclpy.create_node("roomnav_replay_test")
    try:
        ids = set()
        for folder, count, policy in [("sequential", 89, "sequential"),
                                      ("reviewed", 86, "rule"), ("qwen", 90, "qwen")]:
            path = base / ("isaac-" + folder) / "episode.jsonl"
            ids.add(run(node, root, path, (count, policy, 64, "FAILED", "simulation_frame_budget")))
        assert len(ids) == 3
        with tempfile.TemporaryDirectory() as directory:
            duplicate = Path(directory) / "duplicate.jsonl"
            subprocess.run([root / ".venv/bin/python", "-I", "-B",
                            Path(__file__).with_name("duplicate_episode.py"), root, duplicate],
                           check=True)
            run(node, root, duplicate, (2, "rule", 2, "STOPPED", "stale_duplicate_or_pre_feedback_frame"))
            lines = path.read_text().splitlines()
            last = json.loads(lines[-1])
            last["output"]["state"] = "FOUND"
            for name, data in [("truncated", lines[:-1]),
                               ("tampered", lines[:-1] + [json.dumps(last)])]:
                bad = Path(directory) / (name + ".jsonl")
                bad.write_text("\n".join(data) + "\n")
                run(node, root, bad)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
