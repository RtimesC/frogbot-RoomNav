"""Paired perception-only check. Does not run the search policy or issue feedback."""
import argparse
import json
from pathlib import Path

import cv2

from roomnav.offline_video import iter_video, VideoFrame
from roomnav.rgb_perception import YOLOWorldDetector
from roomnav.search_io import rgb_command


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("video", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--device", default="cpu")
    parser.add_argument("--stride", type=int, default=15)
    args = parser.parse_args()
    weights = Path("yoloe-11s-seg.pt")
    if not weights.is_file() or not Path("mobileclip_blt.ts").is_file():
        parser.error("Run in the provisioned RoomNav checkout with local weights")
    detector = YOLOWorldDetector(weights=str(weights), device=args.device)
    with args.output.open("x", encoding="utf-8") as output:
        for frame in iter_video(args.video, stride=args.stride):
            if frame.rgb.shape[:2] != (1080, 1920):
                raise ValueError("Expected the original 1920 x 1080 route")
            small = cv2.resize(frame.rgb, (640, 360), interpolation=cv2.INTER_AREA)
            views = {
                "1080p": frame.rgb,
                "720p": cv2.resize(frame.rgb, (1280, 720), interpolation=cv2.INTER_AREA),
                "640x480": cv2.copyMakeBorder(small, 60, 60, 0, 0, cv2.BORDER_CONSTANT),
            }
            for label, rgb in views.items():
                cmd, timing = rgb_command(VideoFrame(frame.stamp, rgb), detector,
                                          origin="recorded_video")
                data = cmd["perception"]
                if data["perception_error"] or any(o["error"] for o in data["ocr"]):
                    raise RuntimeError(f"Inference failed on {frame.stamp.frame_id} ({label})")
                output.write(json.dumps(dict(view=label, frame=cmd["source_frame"],
                                             perception=data, timing=timing)) + "\n")
            output.flush()
    print("Paired inference complete:", args.output)


if __name__ == "__main__":
    main()
