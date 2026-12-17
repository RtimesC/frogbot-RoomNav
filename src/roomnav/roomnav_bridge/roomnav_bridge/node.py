"""One-shot replay publisher. No motion topics or action clients."""
import argparse
import json
import math
from pathlib import Path
import sys
import time
import uuid

import rclpy
from rclpy.duration import Duration
from rclpy.utilities import remove_ros_args
from std_msgs.msg import String

from .protocol import load_episode


def seconds(value):
    number = float(value)
    if not math.isfinite(number) or number < 0:
        raise argparse.ArgumentTypeError("Expected nonnegative finite seconds")
    return number


def publish(pub, record):
    data = dict(record, published_monotonic_ns=time.monotonic_ns())
    pub.publish(String(data=json.dumps(data, allow_nan=False)))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("episode", type=Path)
    parser.add_argument("--root", type=Path, default=Path.home() / "projects/room-sign-guided-navigation")
    parser.add_argument("--interval", type=seconds, default=0.05, help="Seconds between events")
    parser.add_argument("--wait", type=seconds, default=0, help="Wait for a reader on each topic")
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])
    run_id = uuid.uuid4().hex
    rclpy.init()
    node = rclpy.create_node("roomnav_replay")
    status = node.create_publisher(String, "/roomnav/status", 256)
    diagnostics = node.create_publisher(String, "/roomnav/diagnostics", 10)
    try:
        deadline = time.monotonic() + args.wait
        while args.wait and not (status.get_subscription_count() and diagnostics.get_subscription_count()):
            if time.monotonic() >= deadline:
                raise TimeoutError("Missing status or diagnostics subscriber")
            rclpy.spin_once(node, timeout_sec=0.05)
        summary, events = load_episode(args.root, args.episode, run_id=run_id)
        publish(diagnostics, dict(summary, phase="verified"))
        for event in events:
            if not rclpy.ok():
                raise InterruptedError("Replay interrupted")
            if args.interval and event["seq"] > 1:
                time.sleep(args.interval)
            publish(status, event)
        if not status.wait_for_all_acked(Duration(seconds=5)):
            raise TimeoutError("Status DDS acknowledgement timed out")
        publish(diagnostics, dict(summary, phase="complete"))
        if not diagnostics.wait_for_all_acked(Duration(seconds=5)):
            raise TimeoutError("Diagnostics DDS acknowledgement timed out")
        print(json.dumps(summary))
        return 0
    except Exception as exc:
        if rclpy.ok():
            publish(diagnostics, dict(schema="roomnav.replay.v1", mode="replay",
                                      phase="error", run_id=run_id, error=str(exc), motion_authorized=False))
            diagnostics.wait_for_all_acked(Duration(seconds=2))
            node.get_logger().error(str(exc))
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
