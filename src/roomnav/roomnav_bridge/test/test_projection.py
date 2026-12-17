from types import SimpleNamespace

import pytest

from roomnav_bridge.worker import project


@pytest.mark.parametrize("source, clock, expected", [
    ({"timestamp_s": 0.5}, None, (0.5, "source_pts")),
    ({"timestamp_s": 0.0}, "camera", (0.0, "camera")),
    (None, None, (None, "unknown")),
])
def test_stopped_frame_uses_command_not_previous_stamp(source, clock, expected):
    session = SimpleNamespace(stamp=SimpleNamespace(frame_id="video_frame_00000000"),
                              last_source=SimpleNamespace(timestamp_s=0.0),
                              capture_clock="old_clock")
    cmd = dict(type="frame", at_s=0.5, source_frame=source, capture_clock=clock,
               perception={"frame": {"frame_id": "video_frame_00000001"}})
    out = dict(state="STOPPED", active_track=None, active_landmark=None,
               advice={"action": "STOP"}, motion_authorized=False,
               failure_reason="stale_duplicate_or_pre_feedback_frame")
    event = project(session, dict(input=cmd, output=out), 2)
    assert event["frame_id"] == "video_frame_00000001"
    assert (event["source_s"], event["capture_clock"]) == expected
    assert event["state"] == "STOPPED" and event["failure_reason"] == out["failure_reason"]
