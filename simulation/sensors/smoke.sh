#!/bin/bash
set -eo pipefail
here=$(dirname "$(realpath "$0")")
if [[ $1 != --inside ]]; then
    [[ $# == 0 || ( $# == 1 && $1 == --camera ) ]] || exit 2
    run=$(mktemp -d /tmp/delivery-sensors.XXXXXXXX)
    echo "Logs in $run"
    exec timeout -k 4 60 unshare --user --map-root-user --net --pid --fork --mount-proc --kill-child bash "$here/smoke.sh" --inside "$run" "$@"
fi
[[ $$ == 1 && $(ip -o link show | wc -l) == 1 ]] || exit 2
ip link set lo up
cd "$2"
shift 2
export XAUTHORITY="${XAUTHORITY:-$HOME/.Xauthority}"
export HOME="$PWD" ROS_HOME="$PWD/ros" ROS_LOG_DIR="$PWD/log" PYTHONDONTWRITEBYTECODE=1
unset ROS_HOSTNAME ROS_NAMESPACE ROS_PACKAGE_PATH PYTHONPATH CMAKE_PREFIX_PATH LD_LIBRARY_PATH GAZEBO_MODEL_PATH GAZEBO_PLUGIN_PATH
source /opt/ros/noetic/setup.bash
source /usr/share/gazebo/setup.sh
export ROS_IP=127.0.0.1 ROS_MASTER_URI=http://127.0.0.1:11311
export GAZEBO_IP=127.0.0.1 GAZEBO_MASTER_URI=http://127.0.0.1:11345 GAZEBO_MODEL_DATABASE_URI=''
if [[ $# == 0 ]]; then unset DISPLAY; camera=false; else camera=true; fi
python3 "$here/fixture.py" "$@" > fixture.world
roscore > core.log 2>&1 &
for i in {1..30}; do
    if timeout 2 rosparam list >/dev/null 2>&1; then break; fi
    sleep .2
done
rosparam set /use_sim_time true
python3 "$here/adapter.py" "_camera:=$camera" > adapter.log 2>&1 &
gzserver --verbose -s libgazebo_ros_api_plugin.so fixture.world > server.log 2>&1 &
python3 "$here/check.py" "$@"
