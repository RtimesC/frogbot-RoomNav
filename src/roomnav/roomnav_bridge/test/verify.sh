#!/usr/bin/env bash
# Use system ROS tools even when invoked from a Conda terminal.
set -eo pipefail
cd "$(dirname "$0")/../../../.."
export PATH="/usr/bin:/bin:$PATH"
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID="${ROOMNAV_TEST_DOMAIN:-85}"
unset PYTHONHOME PYTHONPATH
source /opt/ros/humble/setup.bash
pkg=src/roomnav/roomnav_bridge
colcon build --base-paths "$pkg" --packages-select roomnav_bridge
source install/setup.bash
colcon test --base-paths "$pkg" --packages-select roomnav_bridge --return-code-on-test-failure
colcon test-result --test-result-base build/roomnav_bridge --verbose
/usr/bin/python3 -u "$pkg/test/verify_ros.py" "$@"
