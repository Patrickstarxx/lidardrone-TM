#!/bin/bash
set -eo pipefail
here=$(dirname "$(realpath "$0")")
source_path=src/odometry/src/FAST_LIO
if [[ $1 != --inside ]]; then
    [[ ( $# == 1 || ( $# == 2 && $2 == --iris ) ) && -x $1/devel/lib/fast_lio/fastlio_mapping ]] || {
        echo "Usage: bash simulation/sensors/run_lio.sh /tmp/lidardrone-catkin.XXXXXXXX [--iris]"; exit 2; }
    ws=$(realpath "$1")
    [[ $ws =~ ^/tmp/lidardrone-catkin\.[[:alnum:]]+$ ]] || exit 2
    diff -qr "$here/../../$source_path" "$ws/$source_path" --exclude=Log
    strings "$ws/devel/lib/fast_lio/fastlio_mapping" | grep -Fx "$ws/$source_path/"
    run=$(mktemp -d /tmp/delivery-lio.XXXXXXXX)
    echo "Results $run"
    git -C "$here" rev-parse HEAD > "$run/revision"
    sha256sum "$ws/devel/lib/fast_lio/fastlio_mapping" "$here"/*.{py,sh,xml,launch} > "$run/sha256"
    if [[ $2 == --iris ]]; then
        echo '{"pass":false,"error":"incomplete run, inspect logs"}' > "$run/result.json"
        px=$(realpath "${PX4_DIR:-$HOME/PX4-Autopilot}")
        [[ $(git -C "$px" describe --tags --exact-match) == v1.15.2 ]]
        classic=$px/Tools/simulation/gazebo-classic/sitl_gazebo-classic
        export IRIS_SDF="$classic/models/iris/iris.sdf"
        git -C "$classic" rev-parse HEAD > "$run/classic-revision"
        cp "$here/iris_limits.json" "$run/"
        sha256sum "$IRIS_SDF" "$here/iris_limits.json" >> "$run/sha256"
    fi
    exec timeout -k 5 110 unshare --mount --propagation private --user --map-root-user --net --pid --fork --mount-proc --kill-child bash "$here/run_lio.sh" --inside "$run" "$ws" "$2"
fi
[[ $$ == 1 && $(ip -o link show | wc -l) == 1 ]] || exit 2
ip link set lo up
cd "$2"
ws=$3
# FAST-LIO opens debug files under its compile-time source tree unconditionally.
mkdir debug
mount --bind "$PWD/debug" "$ws/$source_path/Log"
export HOME="$PWD" ROS_HOME="$PWD/ros" ROS_LOG_DIR="$PWD/log" PYTHONDONTWRITEBYTECODE=1
unset DISPLAY ROS_HOSTNAME ROS_NAMESPACE ROS_PACKAGE_PATH PYTHONPATH CMAKE_PREFIX_PATH LD_LIBRARY_PATH GAZEBO_MODEL_PATH GAZEBO_PLUGIN_PATH
source "$ws/devel/setup.bash"
source /usr/share/gazebo/setup.sh
[[ $(rospack find fast_lio) == "$ws/$source_path" ]]
export ROS_IP=127.0.0.1 ROS_MASTER_URI=http://127.0.0.1:11311
export GAZEBO_IP=127.0.0.1 GAZEBO_MASTER_URI=http://127.0.0.1:11345 GAZEBO_MODEL_DATABASE_URI=''
launch=fastlio
if [[ $4 == --iris ]]; then
    launch=iris
    python3 "$here/iris_fixture.py" "$IRIS_SDF" > motion.world
else
    python3 "$here/motion_world.py" > motion.world
fi
roscore > core.log 2>&1 &
for i in {1..30}; do
    if timeout 2 rosparam list >/dev/null 2>&1; then break; fi
    sleep .2
done
rosparam set /use_sim_time true
python3 "$here/timed.py" > sensors.log 2>&1 &
roslaunch "$here/$launch.launch" > lio.log 2>&1 &
gzserver -u --verbose -s libgazebo_ros_api_plugin.so motion.world > server.log 2>&1 &
python3 "$here/record.py" "$launch"
python3 "$here/score.py" measurements.bag
