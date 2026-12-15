#!/usr/bin/env bash
# Static Gazebo-only experiment. No autopilot, motor, MAVROS or flight software.
set -eo pipefail
umask 077
here=$(dirname "$(realpath "$0")")
if [[ ${1-} != --inside ]]; then
    [[ $# == 2 && -f "$1" && ! -e "$2" && $UID != 0 ]] ||
        { echo "Usage: bash probe.sh RUN/assembled.world NEW_OUTPUT_DIRECTORY"; exit 2; }
    exec 9>"/tmp/lidardrone-disarmed-$UID.lock"
    flock -n 9 || { echo 'Another project simulation holds the lock.' >&2; exit 3; }
    world=$(realpath "$1")
    mkdir -p "$2"
    cd "$2"
    cp "$world" flight.world
    readlink /proc/self/ns/net > parent.ns
    rc=0
    timeout -k 4 60 env -i PATH=/usr/local/bin:/usr/bin:/bin:/usr/sbin:/sbin LANG=C.UTF-8 \
        HOME="$PWD" PYTHONDONTWRITEBYTECODE=1 \
        unshare --user --map-root-user --net --pid --mount --propagation private --fork --mount-proc --kill-child \
        bash "$here/probe.sh" --inside </dev/null || rc=$?
    echo "namespace_exit=$rc" | tee exit.log
    exit "$rc"
fi
[[ $$ == 1 && $HOME == "$PWD" && $(ip -o link show | wc -l) == 1 ]]
readlink /proc/self/ns/net > private.ns
! cmp -s parent.ns private.ns || exit 2
ip link set lo up
ip -br address > links
source /opt/ros/noetic/setup.bash
source /usr/share/gazebo/setup.sh
export ROS_HOME="$PWD/ros" ROS_LOG_DIR="$PWD/ros-log"
export GAZEBO_MODEL_PATH="$(realpath "$here/../../models"):/usr/share/gazebo-11/models"
export ROS_IP=127.0.0.1 ROS_MASTER_URI=http://127.0.0.1:11311
export GAZEBO_IP=127.0.0.1 GAZEBO_MASTER_URI=http://127.0.0.1:11345 GAZEBO_MODEL_DATABASE_URI=''
python3 -B "$here/probe.py" build
gz sdf -k probe.world >sdf.log 2>&1
roscore >core.log 2>&1 &
for i in {1..30}; do
    if timeout 2 rosparam list >/dev/null 2>&1; then break; fi
    sleep .2
done
rosparam set /use_sim_time true
gzserver --verbose --seed 42 -s libgazebo_ros_api_plugin.so "$PWD/probe.world" >gazebo.log 2>&1 &
python3 -B "$here/probe.py" observe 2>&1 | tee results.log
sha256sum flight.world probe.world probe.bag probe.json series.csv >inputs.sha256
