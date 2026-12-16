#!/usr/bin/env bash
# Run on this machine's Noetic/Gazebo toolchain. Only writes to the output directory.
set -eo pipefail
[[ $# == 1 ]] || { echo 'usage: bash build.sh OUTPUT_DIR' >&2; exit 2; }
out=$(realpath -m "$1")
mkdir -p "$out"
cd "$(dirname "$(realpath "$0")")"
# shellcheck disable=SC1091
source /opt/ros/noetic/setup.bash
[[ $ROS_DISTRO == noetic && $(pkg-config --modversion gazebo) == 11.* ]]
packages=(gazebo roscpp geometry_msgs sensor_msgs std_msgs)
read -ra includes <<<"$(pkg-config --cflags "${packages[@]}")"
read -ra libs <<<"$(pkg-config --libs "${packages[@]}")"
g++ -O2 -shared -fPIC "${includes[@]}" -std=c++17 MotionPlugin.cc -o "$out/libLite3Motion.so" "${libs[@]}"
ldd "$out/libLite3Motion.so" >"$out/linked.txt"
if grep -q 'not found' "$out/linked.txt"; then cat "$out/linked.txt" >&2; exit 1; fi
(cd "$out"; sha256sum libLite3Motion.so >plugin.sha256)
sha256sum Gait.hh MotionPlugin.cc "$out/libLite3Motion.so"
