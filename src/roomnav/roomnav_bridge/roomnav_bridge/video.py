"""Publish observed M4 video events, followed by strict replay diagnostics."""
import argparse
import json
import os
from pathlib import Path
import socket
import subprocess
import sys
import time
import uuid

import rclpy
from rclpy.duration import Duration
from rclpy.utilities import remove_ros_args
from std_msgs.msg import String

from .node import publish, seconds


def positive(value):
    n = int(value)
    if n <= 0:
        raise argparse.ArgumentTypeError("Expected a positive integer")
    return n


def settings(args):
    root = args.root.expanduser().resolve()
    video = args.video.expanduser().resolve(strict=True)
    output = args.output.expanduser().absolute()
    weights = (args.weights or root / "yoloe-11s-seg.pt").expanduser().resolve(strict=True)
    for item in (root / ".venv/bin/python", root / "src/roomnav/multidoor.py",
                 video, weights, root / "mobileclip_blt.ts"):
        if not item.is_file():
            raise FileNotFoundError(item)
    if output.exists() or output.is_symlink():
        raise FileExistsError("Select an unused --output JSONL path")
    return dict(root=str(root), video=str(video), weights=str(weights), output=str(output),
                device=args.device, target=args.target, session=args.session,
                stride=args.stride, frames=args.frames)


def receive(lines, base, emit):
    count = frames = reads = 0
    last = summary = None
    stamp = -1
    for line in lines:
        packet = json.loads(line)
        if summary is not None:
            raise ValueError("Data after video summary")
        if set(packet) == {"summary"}:
            summary = packet["summary"]
            continue
        event = packet["event"]
        count += 1
        if event["seq"] != count or event["motion_authorized"] is not False:
            raise ValueError("Invalid video event sequence or authorization")
        if event["event"] == "frame":
            if not event["source_s"] > stamp:
                raise ValueError("Non-increasing PTS")
            stamp = event["source_s"]
            reads += int(any(o["readings"] for o in event["ocr"]))
            frames += 1
        elif event["event"] != "fail":
            raise ValueError("Unexpected operator input")
        last = event
        emit({**event, **base, "received_monotonic_ns": time.monotonic_ns()})
    if not summary or not frames or (summary["events"], summary["frames"]) != (count, frames):
        raise ValueError("Missing or incomplete video verification")
    if any(summary[k] != base[k] for k in ("session_id", "policy", "origin", "target")):
        raise ValueError("Video session mismatch")
    if (summary["terminal"], summary["reason"]) != (last["state"], last["failure_reason"]):
        raise ValueError("Unexpected final state")
    return {**summary, **base, "ocr_frames": reads, "strict_replay": True}


def infer(config, base, emit):
    root = Path(config["root"])
    reader, writer = socket.socketpair()
    with reader, writer:
        reader.settimeout(180)
        worker = Path(__file__).with_name("video_worker.py")
        env = dict(os.environ, YOLO_OFFLINE="true", YOLO_AUTOINSTALL="false", HF_HUB_OFFLINE="1")
        with subprocess.Popen(
            [root / ".venv/bin/python", "-I", "-B", worker, str(writer.fileno()),
             json.dumps(config)], pass_fds=(writer.fileno(),), cwd=root, env=env,
        ) as proc:
            writer.close()
            try:
                with reader.makefile("rb") as stream:
                    summary = receive(stream, base, emit)
                if proc.wait(timeout=30):
                    raise RuntimeError("Video worker failed")
                return summary
            finally:
                if proc.poll() is None:
                    proc.kill()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("video", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--root", type=Path, default=Path.home() / "projects/room-sign-guided-navigation")
    parser.add_argument("--target", required=True)
    parser.add_argument("--session", default="video")
    parser.add_argument("--weights", type=Path)
    parser.add_argument("--stride", type=positive, default=15)
    parser.add_argument("--frames", type=positive)
    parser.add_argument("--device", default="cpu")
    parser.add_argument("--wait", type=seconds, default=0)
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])
    if os.environ.get("ROS_LOCALHOST_ONLY") != "1":
        parser.error("Set ROS_LOCALHOST_ONLY=1 before publishing local OCR text")
    config = settings(args)
    base = dict(schema="roomnav.video.v1", mode="video", run_id=uuid.uuid4().hex,
                origin="recorded_video", policy="rule", session_id=args.session,
                target=args.target.strip().upper(), motion_authorized=False)
    rclpy.init()
    node = rclpy.create_node("roomnav_video")
    status = node.create_publisher(String, "/roomnav/status", 256)
    diagnostics = node.create_publisher(String, "/roomnav/diagnostics", 10)
    try:
        deadline = time.monotonic() + args.wait
        while args.wait and not (status.get_subscription_count() and diagnostics.get_subscription_count()):
            if time.monotonic() >= deadline:
                raise TimeoutError("Missing status or diagnostics subscriber")
            rclpy.spin_once(node, timeout_sec=0.05)
        publish(diagnostics, dict(base, phase="started"))
        summary = infer(config, base, lambda event: publish(status, event))
        if not status.wait_for_all_acked(Duration(seconds=5)):
            raise TimeoutError("Status acknowledgement timed out")
        publish(diagnostics, dict(summary, phase="complete"))
        if not diagnostics.wait_for_all_acked(Duration(seconds=5)):
            raise TimeoutError("Diagnostics acknowledgement timed out")
        print(json.dumps(summary))
        return 0
    except Exception as exc:
        if rclpy.ok():
            publish(diagnostics, dict(base, phase="error", error=type(exc).__name__))
            diagnostics.wait_for_all_acked(Duration(seconds=2))
            node.get_logger().error(str(exc))
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
