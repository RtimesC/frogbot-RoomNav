#!/usr/bin/env bash
# Exercise real decoding, both M4 processes, and a separate ROS 2 subscriber.
set -eo pipefail
cd "$(dirname "$0")/../../../.."
export PATH="/usr/bin:/bin:$PATH"
unset PYTHONHOME PYTHONPATH
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID="${ROOMNAV_TEST_DOMAIN:-85}"
export YOLO_OFFLINE=true YOLO_AUTOINSTALL=false HF_HUB_OFFLINE=1
core="$(realpath "${1:-$HOME/projects/room-sign-guided-navigation}")"
device="${2:-cpu}"
run="$(mktemp -d)"
echo "Duplicate frame artifacts: $run"
ffmpeg -nostdin -loglevel error -f lavfi -i color=black:s=320x240:r=2 \
    -frames:v 2 -c:v ffv1 "$run/duplicate.mkv"
(
    cd "$core"
    .venv/bin/python -I -B -m roomnav.search_cli video "$run/duplicate.mkv" \
        --target lss119 --session duplicate --weights yoloe-11s-seg.pt \
        --device "$device" --stride 1 --output "$run/reference.jsonl"
)
/usr/bin/python3 src/roomnav/roomnav_bridge/test/verify_video.py \
    "$run/duplicate.mkv" "$run/reference.jsonl" "$run/bridge.jsonl" \
    --root "$core" --device "$device" --stride 1 --expect-duplicate-stop
