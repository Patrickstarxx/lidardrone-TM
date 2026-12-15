#!/usr/bin/env bash
set -eo pipefail
here=$(dirname "$(realpath "$0")")
if [[ ${1-} != --inside ]]; then
    [[ $# == 0 || ( $# == 1 && $1 == --camera ) ]] || exit 2
    if pgrep -x gzserver >/dev/null || pgrep -x px4 >/dev/null; then
        echo 'Existing Gazebo/PX4 process detected; leaving it untouched.' >&2
        exit 3
    fi
    umask 077
    state="${XDG_STATE_HOME:-$HOME/.local/state}/lidardrone"
    run=$(mktemp -d "$state/model-sensor-smoke.XXXXXXXX")
    echo "$run"
    if timeout -k 5 50 unshare -Urnmpf --mount-proc --kill-child bash "$here/smoke.sh" --inside "$run" "$@"; then
        printf 'namespace_exit=0; private process namespace closed\n' | tee "$run/exit.log"
    else
        rc=$?
        printf 'namespace_exit=%s; private process namespace closed\n' "$rc" | tee "$run/exit.log"
        exit "$rc"
    fi
    exit
fi
test "$$" -eq 1
test "$(ip -o link show | wc -l)" -eq 1
ip link set lo up
cd "$2"
shift 2
if [[ ${1-} == --camera ]]; then
    tmp_xauth="${XAUTHORITY:-$HOME/.Xauthority}"
    XAUTHORITY="$tmp_xauth" timeout 3 xdpyinfo >/dev/null 2>&1 || { echo 'existing X display unavailable in namespace'; exit 4; }
    export XAUTHORITY="$tmp_xauth"
    camera=true
else
    unset DISPLAY
    camera=false
fi
export HOME="$PWD" ROS_HOME="$PWD/ros" ROS_LOG_DIR="$PWD/ros" PYTHONDONTWRITEBYTECODE=1
unset ROS_HOSTNAME ROS_NAMESPACE ROS_PACKAGE_PATH PYTHONPATH CMAKE_PREFIX_PATH LD_LIBRARY_PATH GAZEBO_MODEL_PATH GAZEBO_PLUGIN_PATH
source /opt/ros/noetic/setup.bash
source /usr/share/gazebo/setup.sh
export ROS_IP=127.0.0.1 ROS_MASTER_URI=http://127.0.0.1:11311
export GAZEBO_IP=127.0.0.1 GAZEBO_MASTER_URI=http://127.0.0.1:11345 GAZEBO_MODEL_DATABASE_URI=
export GAZEBO_MODEL_PATH="$here:/usr/share/gazebo-11/models"
ip -o link show > isolation.txt
readlink /proc/self/ns/{pid,net} >> isolation.txt
python3 -B "$here/smoke.py" world "$@" > static.world
gz sdf -k static.world > sdf.log 2>&1
roscore > core.log 2>&1 &
for i in {1..25}; do
    if timeout 2 rosparam list >/dev/null 2>&1; then break; fi
    sleep .2
done
rosparam set /use_sim_time true
remap=()
for topic in raw/cloud raw/imu points imu raw/camera/image_raw raw/camera/camera_info camera/image_raw camera/camera_info; do
    remap+=("/delivery_sim/sensors/$topic:=/delivery_model_smoke/$topic")
done
python3 -B "$here/../sensors/adapter.py" "_camera:=$camera" "${remap[@]}" > adapter.log 2>&1 &
gzserver --verbose -s libgazebo_ros_api_plugin.so static.world > server.log 2>&1 &
python3 -B "$here/smoke.py" check "$@" | tee check.log
