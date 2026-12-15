#!/usr/bin/env bash
set -eo pipefail
here=$(dirname "$(realpath "$0")")
src=src/odometry/src/FAST_LIO
if [[ ${1-} != --inside ]]; then
    [[ $# == 2 && ( $1 == --check || $1 == --run ) ]] || exit 2
    ws=$(realpath "$2")
    [[ $ws =~ ^/tmp/lidardrone-catkin\.[[:alnum:]]+$ && -x $ws/devel/lib/fast_lio/fastlio_mapping ]]
    diff -qr "$here/../../$src" "$ws/$src" --exclude=Log
    strings "$ws/devel/lib/fast_lio/fastlio_mapping" | grep -Fx "$ws/$src/"
    umask 077
    state="${XDG_STATE_HOME:-$HOME/.local/state}/lidardrone"
    mkdir -p "$state"
    run=$(mktemp -d "$state/model-sensor-motion.XXXXXXXX")
    echo "$run"
    cd "$run"
    python3 -B "$here/motion.py"
    GAZEBO_MODEL_DATABASE_URI='' gz sdf -k motion.world > sdf.log 2>&1
    git -C "$here" rev-parse HEAD > revision
    sha256sum "$ws/devel/lib/fast_lio/fastlio_mapping" "$here"/{motion.sh,motion.py,assemble.py,delivery_quad/model.sdf} "$here"/../sensors/{motion_world.py,sensors.xml} *.py *.launch iris_limits.json motion.world > sha256
    [[ $1 == --run ]] || exit 0
    if pgrep -x gzserver >/dev/null || pgrep -x px4 >/dev/null; then
        echo 'Existing Gazebo/PX4 found; exiting.' >&2; exit 3
    fi
    rc=0
    timeout -k 5 130 unshare -Urnmpf --mount-proc --kill-child bash "$here/motion.sh" --inside "$ws" || rc=$?
    echo "namespace_exit=$rc" | tee exit.log
    exit "$rc"
fi
[[ $$ == 1 && $(ip -o link show | wc -l) == 1 ]]
ip link set lo up
ip -o link show > isolation.txt
ws=$2
mkdir debug
mount --bind "$PWD/debug" "$ws/$src/Log"
export HOME="$PWD" ROS_HOME="$PWD/ros" ROS_LOG_DIR="$PWD/log" PYTHONDONTWRITEBYTECODE=1
unset DISPLAY ROS_HOSTNAME ROS_NAMESPACE ROS_PACKAGE_PATH PYTHONPATH CMAKE_PREFIX_PATH LD_LIBRARY_PATH GAZEBO_MODEL_PATH GAZEBO_PLUGIN_PATH
source "$ws/devel/setup.bash"
source /usr/share/gazebo/setup.sh
[[ $(rospack find fast_lio) == "$ws/$src" ]]
export ROS_IP=127.0.0.1 ROS_MASTER_URI=http://127.0.0.1:11311
export GAZEBO_IP=127.0.0.1 GAZEBO_MASTER_URI=http://127.0.0.1:11345 GAZEBO_MODEL_DATABASE_URI=''
roscore > core.log 2>&1 &
for i in {1..30}; do
    if timeout 2 rosparam list >/dev/null 2>&1; then break; fi
    sleep .2
done
rosparam set /use_sim_time true
python3 timed.py > sensors.log 2>&1 &
roslaunch "$PWD/delivery.launch" > lio.log 2>&1 &
gzserver -u --verbose -s libgazebo_ros_api_plugin.so motion.world > server.log 2>&1 &
python3 record.py delivery
python3 score.py measurements.bag
