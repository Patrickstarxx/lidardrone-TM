#!/usr/bin/env bash
set -eo pipefail
jobs=${JOBS:-2}
[[ $jobs =~ ^[1-9][0-9]*$ ]] || { echo "JOBS must be a positive integer" >&2; exit 2; }
ws=$(mktemp -d /tmp/lidardrone-catkin.XXXXXXXX)
echo "Workspace $ws"
if [[ $# == 0 ]]; then
  # Livox-SDK2 v1.3.1. Only build the static library, never install it.
  rev=f5d9375f84efe2b15bc0a052d3e18482ed13adf4
  sha=f469dc57b38cd64c71381eb54d9525bfc3574feb0152c2b65239283107c4fa29
  archive="$ws/sdk.tar.gz"
  if [[ -n ${SDK2_ARCHIVE:-} ]]; then
    cp "$SDK2_ARCHIVE" "$archive"
  else
    curl -fsSL --retry 2 --max-time 120 "https://codeload.github.com/Livox-SDK/Livox-SDK2/tar.gz/$rev" -o "$archive"
  fi
  echo "$sha  $archive" | sha256sum -c -
  tar -xzf "$archive" -C "$ws"
  sdk="$ws/Livox-SDK2-$rev"
  cmake -S "$sdk" -B "$ws/sdk-build" -DCMAKE_BUILD_TYPE=Release
  cmake --build "$ws/sdk-build" --target livox_lidar_sdk_static -j"$jobs"
  headers="$sdk/include"
  library="$ws/sdk-build/sdk_core/liblivox_lidar_sdk_static.a"
elif [[ $# == 2 && -f "$1/livox_lidar_api.h" && -f "$2" ]]; then
  headers=$(realpath "$1")
  library=$(realpath "$2")
else
  echo "Usage: bash build_ros1.sh [SDK2_INCLUDE_DIR /path/to/liblivox_lidar_sdk_static.a]" >&2
  exit 2
fi
cd "$(dirname "$0")"
tar --exclude=build --exclude=devel --exclude=install --exclude=.git --exclude=__pycache__ --exclude='*.pyc' -cf - src | tar -xf - -C "$ws"
cd "$ws"
driver=src/odometry/src/livox_ros_driver2
cp "$driver/package_ROS1.xml" "$driver/package.xml"
unset CMAKE_PREFIX_PATH ROS_PACKAGE_PATH PYTHONPATH LD_LIBRARY_PATH
source /opt/ros/noetic/setup.bash
overlay=${MAVROS_OVERLAY_ROOT:-$HOME/.local/share/lidardrone/noetic-mavros/root}/opt/ros/noetic
if [[ -d "$overlay/share/mavros_msgs" ]]; then
  export CMAKE_PREFIX_PATH="$overlay:$CMAKE_PREFIX_PATH"
fi
catkin_make -j"$jobs" -DLIVOX_LIDAR_SDK_INCLUDE_DIR="$headers" -DLIVOX_LIDAR_SDK_LIBRARY="$library" -DCMAKE_BUILD_TYPE=Release
echo "Built $ws/devel/setup.bash"
