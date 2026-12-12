#!/usr/bin/env bash
# Headless, disarmed PX4/Gazebo/MAVROS check; no project or hardware nodes.
set -eo pipefail
self="$(realpath "$0")"
if [[ "${1:-}" != --inside ]]; then
  exec unshare --user --map-root-user --net --pid --fork --mount-proc --kill-child bash "$self" --inside
fi
[[ "$$" == 1 && "$(ip -o link show | wc -l)" == 1 ]] ||
  { echo 'Private PID and loopback-only network namespaces are required.' >&2; exit 2; }
ip link set lo up
trap 'exit 130' INT
trap 'exit 143' TERM
PX4_DIR="${PX4_DIR:-$HOME/PX4-Autopilot}"
[ "$(git -C "$PX4_DIR" describe --tags --exact-match 2>/dev/null)" = v1.15.2 ] ||
  { echo 'PX4_DIR must contain PX4 v1.15.2.' >&2; exit 2; }
build="$PX4_DIR/build/px4_sitl_default"
[[ -x "$build/bin/px4" && -f "$build/build_gazebo-classic/libgazebo_mavlink_interface.so" ]] ||
  { echo 'Build the Gazebo Classic target first (see simulation/README.md).' >&2; exit 2; }
source /opt/ros/noetic/setup.bash
[[ "$ROS_DISTRO" == noetic ]] || exit 2
root="${MAVROS_OVERLAY_ROOT:-$HOME/.local/share/lidardrone/noetic-mavros/root}"
prefix=/opt/ros/noetic
if [[ -x "$root/opt/ros/noetic/lib/mavros/mavros_node" ]]; then
  prefix="$root/opt/ros/noetic"
  export ROS_PACKAGE_PATH="$prefix/share:${ROS_PACKAGE_PATH:-}"
  export CMAKE_PREFIX_PATH="$prefix:${CMAKE_PREFIX_PATH:-}"
  export LD_LIBRARY_PATH="$prefix/lib:$root/usr/lib/x86_64-linux-gnu:${LD_LIBRARY_PATH:-}"
  export PYTHONPATH="$prefix/lib/python3/dist-packages:${PYTHONPATH:-}"
  export GEOGRAPHICLIB_GEOID_PATH="$root/usr/share/GeographicLib/geoids"
fi
[[ -x "$prefix/lib/mavros/mavros_node" ]] || { echo 'MAVROS not found.' >&2; exit 2; }
state_dir="${XDG_STATE_HOME:-$HOME/.local/state}/lidardrone"
mkdir -p "$state_dir"
run="$(mktemp -d "$state_dir/sitl.XXXXXX")"
echo "Logs: $run"
export ROS_IP=127.0.0.1 ROS_MASTER_URI=http://127.0.0.1:11311 ROS_HOME="$run/ros"
export ROS_LOG_DIR="$run/ros-log" GAZEBO_MASTER_URI=http://127.0.0.1:11345
export GAZEBO_MODEL_DATABASE_URI='' HEADLESS=1 NO_PXH=1
unset ROS_HOSTNAME ROS_NAMESPACE DONT_RUN
roscore >"$run/roscore.log" 2>&1 &
for ((i=0; i<30; ++i)); do
  if timeout 1 rosparam list >/dev/null 2>&1; then break; fi
  sleep 0.2
done
timeout 3 rosparam list >/dev/null
rosparam load "$prefix/share/mavros/launch/px4_config.yaml" /mavros
rosparam load "$prefix/share/mavros/launch/px4_pluginlists.yaml" /mavros
rosparam set /mavros/fcu_url 'udp://127.0.0.1:14540@127.0.0.1:14557'
rosparam set /mavros/gcs_url ''
"$prefix/lib/mavros/mavros_node" __name:=mavros >"$run/mavros.log" 2>&1 &
bash "$PX4_DIR/Tools/simulation/gazebo-classic/sitl_run.sh" \
  "$build/bin/px4" none iris none "$PX4_DIR" "$build" >"$run/px4-gazebo.log" 2>&1 &
if ! timeout 55 /usr/bin/python3 "$(dirname "$self")/check_sitl.py"; then
  tail -30 "$run/mavros.log" "$run/px4-gazebo.log" >&2
  exit 1
fi
