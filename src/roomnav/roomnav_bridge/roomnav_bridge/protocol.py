"""Private socketpair carrying a single, finite replay per worker."""
import json
from pathlib import Path
import socket
import subprocess
import time
import uuid


def decode(lines, run_id):
    summary = json.loads(next(lines))
    if type(summary["events"]) is not int or summary["events"] < 1:
        raise ValueError("Empty or invalid episode")
    base = {
        "schema": "roomnav.replay.v1", "mode": "replay", "run_id": run_id,
        "motion_authorized": False,
        **{k: summary[k] for k in ("session_id", "target", "origin", "policy")},
    }
    events = []
    for seq, line in enumerate(lines, 1):
        event = json.loads(line)
        if event["motion_authorized"] is not False or event["seq"] != seq:
            raise ValueError("Invalid authorization or event sequence")
        events.append({**event, **base, "received_monotonic_ns": time.monotonic_ns()})
    if len(events) != summary["events"] or summary["frames"] != sum(
        e["event"] == "frame" for e in events
    ):
        raise ValueError("Incomplete replay stream")
    if (events[-1]["state"], events[-1]["failure_reason"]) != (
        summary["terminal"], summary["reason"]
    ):
        raise ValueError("Terminal state mismatch")
    return {**summary, **base}, events


def load_episode(root, path, timeout=60, *, run_id=None):
    root = Path(root).expanduser().resolve()
    python = root / ".venv/bin/python"
    if not python.is_file() or not (root / "src/roomnav/multidoor.py").is_file():
        raise FileNotFoundError(f"Missing RoomNav checkout or virtual environment: {root}")
    path = Path(path).expanduser().resolve(strict=True)
    worker = Path(__file__).with_name("worker.py")
    start = time.monotonic()
    reader, writer = socket.socketpair()
    with reader, writer:
        reader.settimeout(timeout)
        with subprocess.Popen(
            [python, "-I", "-B", worker, str(writer.fileno()), root, path],
            pass_fds=(writer.fileno(),),
        ) as proc:
            writer.close()
            try:
                with reader.makefile("rb") as stream:
                    try:
                        summary, events = decode(iter(stream), run_id or uuid.uuid4().hex)
                    except StopIteration as exc:
                        raise ValueError("No verified episode (see worker stderr)") from exc
                if proc.wait(timeout=timeout):
                    raise ValueError("RoomNav worker failed strict replay (see stderr)")
            finally:
                if proc.poll() is None:
                    proc.kill()
    summary["verification_s"] = time.monotonic() - start
    return summary, events
