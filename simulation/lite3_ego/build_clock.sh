#!/usr/bin/env bash
# Only invoked for --mid360, in the disposable Results directory.
set -eo pipefail
# shellcheck disable=SC1091
source /opt/ros/noetic/setup.bash
[[ $ROS_DISTRO == noetic && $(pkg-config --modversion gazebo) == 11.* ]]
read -ra flags <<<"$(pkg-config --cflags gazebo roscpp sensor_msgs)"
read -ra libs <<<"$(pkg-config --libs gazebo roscpp sensor_msgs)"
g++ -O2 -shared -fPIC "${flags[@]}" -std=c++17 lite3_ego/RayClock.cc -o libLite3RayClock.so "${libs[@]}"
ldd libLite3RayClock.so >clock-linked.txt
if grep -q 'not found' clock-linked.txt; then cat clock-linked.txt; exit 1; fi
sha256sum libLite3RayClock.so >>plugin.sha256
