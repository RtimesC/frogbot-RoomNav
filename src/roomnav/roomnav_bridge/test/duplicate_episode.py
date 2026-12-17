"""Build a two-frame log with RoomNav itself, including the rejected frame."""
import json
from pathlib import Path
import sys


def create(root, path):
    sys.path.insert(0, str(root / "src"))
    from roomnav.multidoor import MultiDoorSearchSession
    from roomnav.offline_video import FrameStamp

    session = MultiDoorSearchSession("duplicate", "lss119", origin="recorded_video")
    for i in range(2):
        stamp = FrameStamp(i, i, "1/2").to_dict()
        session.apply(dict(
            type="frame", at_s=stamp["timestamp_s"], source_frame=stamp,
            image_size=[320, 240], rgb_sha256="a" * 64, capture_clock=None,
            perception=dict(type="frame", frame=stamp, mode="detector", detections=[],
                            ocr=[], manual_links=[], review_frame_id=None, perception_error=None),
        ))
    assert session.records[-1]["output"]["target"] == "LSS119"
    with path.open("x", encoding="utf-8") as log:
        for row in session.records:
            print(json.dumps(row), file=log)


if __name__ == "__main__":
    create(Path(sys.argv[1]), Path(sys.argv[2]))
