"""The subscriber must catch single-field corruption independently of M4 replay."""
from copy import deepcopy

import pytest

from verify_video import check


def sample():
    stamp = dict(frame_id="video_frame_00000000", timestamp_s=0.0)
    perception = dict(frame=stamp, detections=[], ocr=[])
    image = dict(source_frame=stamp, rgb_sha256="a" * 64, image_size=[320, 240])
    cmd = dict(type="frame", at_s=0.0, perception=perception, capture_clock=None, **image)
    out = dict(target="LSS119", active_track=None, active_landmark=None,
               advice={"action": "STOP_REOBSERVE"}, state="SEARCH", failure_reason=None)
    timing = dict(detector_s=0.0, ocr_s=0.0)
    end = dict(out, state="FAILED", failure_reason="video_or_frame_budget_ended",
               advice={"action": "STOP"})
    rows = [dict(target="lss119"), dict(input=cmd, output=out, timing=timing),
            dict(input=dict(type="fail", at_s=0.0), output=end, timing={})]
    meta = dict(mode="video", run_id="test", motion_authorized=False)
    clock = dict(frame_id=stamp["frame_id"], event_s=0.0, capture_clock="source_pts", source_s=0.0)
    status = [dict(seq=1, event="frame", detections=[], ocr=[], **image, **timing,
                   **meta, **clock, **out),
              dict(seq=2, event="fail", **meta, **clock, **end)]
    diagnostics = [dict(phase="started", target="LSS119", **meta),
                   dict(phase="complete", strict_replay=True, events=2, frames=1,
                        ocr_frames=0, target="LSS119", terminal=end["state"],
                        reason=end["failure_reason"], **meta)]
    return rows, deepcopy(rows), deepcopy(status), deepcopy(diagnostics)


def test_unmodified_observation_passes():
    check(*sample())


@pytest.mark.parametrize("index, field, value", [
    (None, "terminal", "FOUND"),
    (None, "reason", None),
    (0, "target", "LSS999"),
    (0, "source_s", 99),
    (0, "capture_clock", "wrong"),
    (1, "target", "LSS999"),
    (1, "source_s", None),
    (1, "capture_clock", "unknown"),
])
def test_reject_one_corrupted_field(index, field, value):
    source, actual, status, diagnostics = sample()
    message = diagnostics[-1] if index is None else status[index]
    message[field] = value
    with pytest.raises(AssertionError, match=field):
        check(source, actual, status, diagnostics)
