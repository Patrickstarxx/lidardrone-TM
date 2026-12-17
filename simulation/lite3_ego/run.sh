#!/usr/bin/env bash
# One isolated Noetic / Gazebo Classic instance. No use of a host ROS graph.
set -eo pipefail
umask 077
self=$(realpath "$0")
here=$(dirname "$self")
sim=$(dirname "$here")
if [[ ${1-} != --inside ]]; then
    set -u
    export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
    scenario=ground
    wall_budget=125
    case "$#:${1-}" in
        1:--test)
            cd "$sim"
            /usr/bin/python3 -B -m unittest discover -s lite3_motion/tests -v
            exec /usr/bin/python3 -B -m unittest discover -v -s lite3_ego -t . ;;
        1:--run|3:--run) args=("${2-1.20}" "${3-0.30}") ;;
        1:--detour) scenario=detour; args=(--detour); wall_budget=225 ;;
        1:--mid360) scenario=mid360; args=(--mid360); wall_budget=225 ;;
        *) echo "Usage: bash run.sh --test | --run [X Y] | --detour | --mid360" >&2; exit 2 ;;
    esac
    [[ $UID != 0 ]] || { echo "Use a regular user." >&2; exit 2; }
    exec 9>>"/tmp/lidardrone-disarmed-$UID.lock"
    flock -n 9 || { echo "Another project simulation holds the lock. No action taken." >&2; exit 3; }
    matches() {
        [[ $1 =~ ^/tmp/lidardrone-catkin\.[[:alnum:]]+$ && -O $1 && -r $1/devel/setup.bash &&
           -x $1/devel/lib/ego_planner/ego_planner_node && -x $1/devel/lib/ego_planner/traj_server ]] &&
            diff -qr --exclude=build --exclude=devel --exclude=install --exclude=.git \
                --exclude=__pycache__ --exclude='*.pyc' "$sim/../src/planner" "$1/src/planner"
    }
    ws=${EGO_WS:-}
    if [[ -z $ws ]]; then
        for d in /tmp/lidardrone-catkin.*; do
            if matches "$d" >/dev/null; then ws=$d; break; fi
        done
    fi
    matches "$ws" || { echo "Set EGO_WS to the matching build_ros1.sh workspace." >&2; exit 2; }
    root=$(realpath -m "${RESULTS_DIR:-${XDG_STATE_HOME:-$HOME/.local/state}/lidardrone/lite3-ego}")
    [[ $root != /tmp && $root != /tmp/* && $root != "$sim" && $root != "$sim/"* ]]
    mkdir -p "$root"
    run=$(mktemp -d "$root/$scenario.XXXXXXXX")
    echo "Results: $run"
    cd "$run"
    finish_log() { local code=$?; date -Is >end.time; echo "exit=$code" | tee -a exit.log; }
    trap finish_log EXIT
    date -Is >start.time
    printf 'EGO_WS=%q RESULTS_DIR=%q bash %q' "$ws" "$root" "$self" >reproduce.txt
    printf ' %q' "$@" >>reproduce.txt
    echo >>reproduce.txt
    mkdir -p lite3_motion/tests lite3_ego
    cp "$sim"/lite3_motion/*.{py,cc,hh,sh} lite3_motion/
    cp "$sim"/lite3_motion/tests/*.py lite3_motion/tests/
    cp "$here"/*.{py,sh} lite3_ego/
    cp "$sim"/{avoidance/ego.launch,metrics/proposed.json} .
    r3="$sim/quadruped_lite3"
    sha256sum "$r3"/{stand.world,source/Lite3.urdf,models/lite3/model.sdf,models/lite3/meshes/*.STL} \
        "$ws/devel/lib/ego_planner/"{ego_planner_node,traj_server} \
        "$ws/src/planner/planner/plan_manage/src/"{ego_replan_fsm,traj_server}.cpp \
        /opt/ros/noetic/lib/libgazebo_ros_p3d.so >inputs.sha256
    readlink /proc/self/ns/{net,pid,mnt,user} >parent.ns
    if [[ $scenario == mid360 ]]; then
        mkdir sensors
        cp "$here/RayClock.cc" lite3_ego/
        cp "$sim"/sensors/{mid360.py,sensors.xml,motion_world.py} sensors/
        sha256sum /opt/ros/noetic/lib/libgazebo_ros_block_laser.so sensors/* >>inputs.sha256
    fi
    bash lite3_ego/run.sh --test >interface.log 2>&1 || { cat interface.log; exit 1; }
    /usr/bin/python3 -B -m lite3_ego.prepare "$r3" "${args[@]}"
    bash lite3_motion/build.sh . >build.log 2>&1 || { tail -30 build.log; exit 1; }
    if [[ $scenario == mid360 ]]; then
        bash lite3_ego/build_clock.sh >>build.log 2>&1 || { tail -30 build.log; exit 1; }
    fi
    sha256sum lite3_motion/*.* lite3_motion/tests/*.py lite3_ego/*.* ./*.json ./*.launch ./*.world >source.sha256
    if [[ $scenario == mid360 ]]; then sha256sum lidar.xml >>source.sha256; fi
    rc=0
    timeout -k 6 "$wall_budget" env -i LANG=C.UTF-8 PATH=/usr/local/bin:/usr/bin:/bin:/usr/sbin:/sbin \
        HOME="$run" R3_DIR="$r3" EGO_WS="$ws" LITE3_SCENE="$scenario" PYTHONDONTWRITEBYTECODE=1 \
        OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
        unshare --user --map-root-user --net --pid --mount --propagation private \
        --fork --mount-proc --kill-child bash lite3_ego/run.sh --inside \
        </dev/null >instance.log 2>&1 || rc=$?
    echo "namespace_exit=$rc" | tee exit.log
    sha256sum -c inputs.sha256 plugin.sha256 source.sha256 >unchanged.log || rc=1
    if [[ $rc == 0 ]]; then
        ( set +u
          # shellcheck disable=SC1091,SC1090
          source "$ws/devel/setup.bash"
          ROS_HOME="$run/ros" /usr/bin/python3 -B -m lite3_ego.review ) >review.log 2>&1 || rc=$?
        cat review.log
    fi
    if (( rc )); then
        for file in instance.log stages.log gazebo.log lidar.log ego.log tracker.log ground.log settle.log; do
            if [[ -f $file ]]; then echo "---- $file"; tail -10 "$file"; fi
        done
    fi
    exit "$rc"
fi

[[ $# == 1 && $$ == 1 && $HOME == "$PWD" && $here == "$PWD/lite3_ego" ]]
stage=isolate
trap 'echo "stage=$stage exit=$?" >>stages.log' EXIT
readlink /proc/self/ns/{net,pid,mnt,user} >private.ns
[[ $(grep -Fcxf parent.ns private.ns) == 0 && $(ip -o link show | wc -l) == 1 ]]
ip link set lo up
ip -br address >links
[[ $(awk '{print $1}' links) == lo ]]
# Hide the host's /tmp and devices. Keep only the matching read-only Catkin workspace.
mkdir .pin
mount -n --bind "$EGO_WS" .pin
mount -n -t tmpfs -o mode=1777 tmpfs /tmp
mkdir -p "$EGO_WS"
mount -n --bind .pin "$EGO_WS"
mount -n -o remount,bind,ro "$EGO_WS"
umount -n .pin
for i in null zero random urandom full; do
    touch ".pin/$i"
    mount -n --bind "/dev/$i" ".pin/$i"
done
mount -n -t tmpfs -o mode=755 tmpfs /dev
for i in null zero random urandom full; do
    touch "/dev/$i"
    mount -n --bind ".pin/$i" "/dev/$i"
    umount -n ".pin/$i"
done
mkdir /dev/shm
mount -n -t tmpfs tmpfs /dev/shm
ln -s /proc/self/fd /dev/fd
ls -la /dev >devices.log
stage=environment
# shellcheck disable=SC1091,SC1090
source "$EGO_WS/devel/setup.bash"
# shellcheck disable=SC1091,SC1090
source /usr/share/gazebo/setup.sh
export ROS_HOME="$PWD/ros" ROS_LOG_DIR="$PWD/ros-log"
export ROS_IP=127.0.0.1 ROS_MASTER_URI=http://127.0.0.1:11311
export GAZEBO_IP=127.0.0.1 GAZEBO_MASTER_URI=http://127.0.0.1:11345 IGN_IP=127.0.0.1
export GAZEBO_MODEL_DATABASE_URI='' GAZEBO_MODEL_PATH="$R3_DIR/models" GAZEBO_PLUGIN_PATH="$PWD:$GAZEBO_PLUGIN_PATH"
mkdir -p "$ROS_HOME" "$ROS_LOG_DIR"
[[ $ROS_DISTRO == noetic && $(rospack find ego_planner) == "$EGO_WS/src/planner/planner/plan_manage" ]]
roslaunch --nodes "$PWD/planner.launch" >nodes.txt
diff -u <(printf '%s\n' /lite3_ego/ego /lite3_ego/trajectory) <(sort nodes.txt)
roslaunch --dump-params "$PWD/planner.launch" >params.yaml
stage=master
roscore >roscore.log 2>&1 &
master=$!
for _ in {1..50}; do
    if rosparam list >/dev/null 2>&1; then break; fi
    kill -0 "$master"
    sleep .1
done
rosparam set /use_sim_time true
stage=world
gzserver --seed 42 --verbose -s libgazebo_ros_api_plugin.so "$PWD/ground.world" >gazebo.log 2>&1 &
export GZ_PID=$!
read -ra topics <<<"$(/usr/bin/python3 -B -m lite3_ego.channels)"
/opt/ros/noetic/lib/rosbag/record -O ground.bag __name:=ground_record "${topics[@]}" >record.log 2>&1 &
export BAG_PID=$!
stage=planner
roslaunch "$PWD/planner.launch" >ego.log 2>&1 &
planner=$!
/usr/bin/python3 -Bu -m lite3_ego.tracker >tracker.log 2>&1 &
export TRACK_PID=$!
if [[ $LITE3_SCENE == mid360 ]]; then
    /usr/bin/python3 -Bu -m lite3_ego.lidar_node >lidar.log 2>&1 &
    export LIDAR_PID=$!
fi
stage=ground
rc=0
ground_budget=94
if [[ $LITE3_SCENE != ground ]]; then ground_budget=185; fi
timeout -k 3 "$ground_budget" /usr/bin/python3 -Bu -m lite3_ego.ground >ground.log 2>&1 || rc=$?
echo "ground_exit=$rc" >>stages.log
stage=close
# Only signal direct children of this disposable namespace's PID 1.
finish() {
    local pid=$1
    if [[ -e /proc/$pid/status ]]; then
        [[ $(awk '/^PPid:/ {print $2}' "/proc/$pid/status") == 1 ]] || return 1
        kill -INT "$pid" || return 1
    fi
    wait "$pid"
}
finish "$TRACK_PID" || rc=1
/usr/bin/python3 -B -m lite3_motion.settle >settle.log 2>&1 || rc=1
grep -F "$PWD/libLite3Motion.so" "/proc/$GZ_PID/maps" >plugin.maps || rc=1
grep -F "libgazebo_ros_p3d.so" "/proc/$GZ_PID/maps" >>plugin.maps || rc=1
if [[ $LITE3_SCENE == mid360 ]]; then
    grep -F "libgazebo_ros_block_laser.so" "/proc/$GZ_PID/maps" >>plugin.maps || rc=1
    grep -F "$PWD/libLite3RayClock.so" "/proc/$GZ_PID/maps" >>plugin.maps || rc=1
    finish "$LIDAR_PID" || rc=1
fi
finish "$BAG_PID" || rc=1
finish "$planner" || rc=1
finish "$GZ_PID" || rc=1
[[ -s ground.bag && ! -e ground.bag.active && -s physics.csv ]] || rc=1
if [[ $rc == 0 ]]; then stage="done"; fi
exit "$rc"
