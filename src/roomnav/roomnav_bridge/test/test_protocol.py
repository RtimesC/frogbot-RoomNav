import json

import pytest

from roomnav_bridge.protocol import decode, load_episode


def packets(**change):
    header = dict(session_id="demo", policy="rule", target="101", origin="synthetic",
                  events=1, frames=1, terminal="STOPPED", reason="operator")
    event = dict(seq=1, event="frame", state="STOPPED", failure_reason="operator",
                 motion_authorized=False)
    event.update(change)
    return [json.dumps(header), json.dumps(event)]


def test_valid_packets_are_replay_only():
    summary, events = decode(iter(packets(mode="live", run_id="old")), "new")
    assert summary["run_id"] == events[0]["run_id"] == "new"
    assert events[0]["mode"] == "replay"
    assert events[0]["motion_authorized"] is False


@pytest.mark.parametrize("bad", [
    {"seq": 2}, {"motion_authorized": True}, {"motion_authorized": 0},
    {"event": "next"}, {"state": "FOUND"}, {"failure_reason": "different"}
])
def test_reject_inconsistent_stream(bad):
    with pytest.raises(ValueError):
        decode(iter(packets(**bad)), "demo")


def test_reject_truncated_stream():
    with pytest.raises(ValueError):
        decode(iter(packets()[:1]), "demo")


def test_missing_core(tmp_path):
    with pytest.raises(FileNotFoundError):
        load_episode(tmp_path, tmp_path / "episode.jsonl")
