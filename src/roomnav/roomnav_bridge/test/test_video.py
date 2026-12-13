import argparse
import json

import pytest

from roomnav_bridge.video import positive, receive


def example():
    base = dict(session_id="recording", policy="rule", target="LSS119",
                origin="recorded_video", motion_authorized=False)
    first = dict(seq=1, event="frame", source_s=0.0, ocr=[dict(readings=["ABC"])],
                 motion_authorized=False)
    last = dict(seq=2, event="fail", state="FAILED", failure_reason="ended",
                motion_authorized=False)
    summary = dict(base, events=2, frames=1, terminal="FAILED", reason="ended")
    return base, [{"event": first}, {"event": last}, {"summary": summary}]


def test_streams_before_end_of_input():
    base, packets = example()
    received = []

    def lines():
        yield json.dumps(packets[0])
        assert len(received) == 1
        yield from map(json.dumps, packets[1:])

    summary = receive(lines(), base, received.append)
    assert summary["strict_replay"] and summary["ocr_frames"] == 1
    assert len(received) == 2


@pytest.mark.parametrize("change", [{"motion_authorized": True}, {"seq": 7},
                                    {"source_s": -1.0}, {"event": "feedback"}])
def test_reject_unsafe_first_packet(change):
    base, packets = example()
    packets[0]["event"].update(change)
    received = []
    with pytest.raises(ValueError):
        receive(map(json.dumps, packets), base, received.append)
    assert not received


def test_truncation_has_no_completed_summary():
    base, packets = example()
    with pytest.raises(ValueError):
        receive(map(json.dumps, packets[:-1]), base, lambda _: None)


def test_reject_repeated_source_timestamp():
    base, packets = example()
    packets[1] = {"event": dict(packets[0]["event"], seq=2)}
    with pytest.raises(ValueError, match="PTS"):
        receive(map(json.dumps, packets), base, lambda _: None)


def test_invalid_sampling():
    with pytest.raises(argparse.ArgumentTypeError, match="positive integer"):
        positive("0")
