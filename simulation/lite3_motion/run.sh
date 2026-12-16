#!/usr/bin/env bash
# Explicit launches only. No access to an existing ROS graph or Gazebo instance.
set -eo pipefail
umask 077
self=$(realpath "$0")
here=$(dirname "$self")
if [[ ${1-} != --inside ]]; then
    set -u
    audit=
    case "$#:$*" in
        1:--test)
            cd "$here/.."
            exec /usr/bin/python3 -B -m unittest discover -v -s lite3_motion/tests ;;
        1:--suite) mode=suite; audit=suite ;;
        2:--client\ *) mode=client; client=$(realpath "$2")
            [[ -r $client && -f $client && $client == *.py ]]
            if [[ $client == "$here/examples/reach_goal.py" ]]; then audit=point; fi
            if [[ $client == "$here/tests/disconnect.py" ]]; then audit=disconnect; fi ;;
        *) echo "Usage: bash run.sh --test | --suite | --client LOCAL_SCRIPT.py" >&2; exit 2 ;;
    esac
    [[ $UID != 0 ]] || { echo "Use a regular user." >&2; exit 2; }
    exec 9>>"/tmp/lidardrone-disarmed-$UID.lock"
    flock -n 9 || { echo "Another project simulation owns the lock. No action taken." >&2; exit 3; }
    root=$(realpath -m "${RESULTS_DIR:-${XDG_STATE_HOME:-$HOME/.local/state}/lidardrone/lite3-motion}")
    [[ $root != /tmp && $root != /tmp/* && $root != "$here" && $root != "$here/"* ]]
    mkdir -p "$root"
    run=$(mktemp -d "$root/$mode.XXXXXXXX")
    echo "Results: $run"
    cd "$run"
    lite=$(realpath "$here/../quadruped_lite3")
    date -Is >start.time
    printf 'RESULTS_DIR=%q bash %q --%s' "$root" "$self" "$mode" >reproduce.txt
    mkdir -p lite3_motion/tests
    cp "$here"/*.{py,cc,hh,sh} lite3_motion/
    cp "$here"/tests/*.py lite3_motion/tests/
    if [[ $mode == client ]]; then
        cp "$client" user_client.py
        printf ' %q' "$client" >>reproduce.txt
    fi
    echo >>reproduce.txt
    sha256sum "$lite"/{stand.world,source/Lite3.urdf,models/lite3/model.sdf,models/lite3/meshes/*.STL} >model.sha256
    readlink /proc/self/ns/{net,pid,mnt,user} >parent.ns
    /usr/bin/python3 -B -m unittest discover -s lite3_motion/tests -v >interface.log 2>&1
    /usr/bin/python3 -B -m lite3_motion.scene "$lite"
    bash lite3_motion/build.sh . >build.log 2>&1 || { tail -30 build.log; exit 1; }
    sha256sum lite3_motion/*.* lite3_motion/tests/*.py settings.json motion.world >source.sha256
    if [[ $mode == client ]]; then sha256sum user_client.py >>source.sha256; fi
    rc=0
    timeout -k 6 200 env -i LANG=C.UTF-8 PATH=/usr/local/bin:/usr/bin:/bin:/usr/sbin:/sbin \
        HOME="$run" R3_DIR="$lite" TASK="$mode" PYTHONDONTWRITEBYTECODE=1 \
        OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
        unshare --user --map-root-user --net --pid --mount --propagation private \
        --fork --mount-proc --kill-child bash lite3_motion/run.sh --inside \
        </dev/null >instance.log 2>&1 || rc=$?
    echo "namespace_exit=$rc" | tee exit.log
    sha256sum -c model.sha256 plugin.sha256 source.sha256 >unchanged.log || rc=1
    if [[ $rc == 0 && -n $audit ]]; then
        ( set +u
          # shellcheck disable=SC1091
          source /opt/ros/noetic/setup.bash
          ROS_HOME="$run/ros" PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 /usr/bin/python3 -B -m lite3_motion.review . "$audit" ) >review.log 2>&1 || rc=$?
        cat review.log
    fi
    if (( rc )); then
        for file in instance.log gazebo.log client.log settle.log; do
            if [[ -f $file ]]; then tail -12 "$file"; fi
        done
    fi
    date -Is >end.time
    echo "exit=$rc" | tee -a exit.log
    exit "$rc"
fi

[[ $# == 1 && $$ == 1 && $HOME == "$PWD" && $here == "$PWD/lite3_motion" ]]
stage=isolate
trap 'echo "stage=$stage exit=$?" >>stages.log' EXIT
readlink /proc/self/ns/{net,pid,mnt,user} >private.ns
[[ $(grep -Fcxf parent.ns private.ns) == 0 && $(ip -o link show | wc -l) == 1 ]]
ip link set lo up
ip -br address >links
[[ $(awk '{print $1}' links) == lo ]]
mount -n -t tmpfs -o mode=1777 tmpfs /tmp
for i in null zero random urandom full; do
    touch "/tmp/$i"
    mount -n --bind "/dev/$i" "/tmp/$i"
done
mount -n -t tmpfs -o mode=755 tmpfs /dev
for i in null zero random urandom full; do
    touch "/dev/$i"
    mount -n --bind "/tmp/$i" "/dev/$i"
    umount -n "/tmp/$i"
done
mkdir /dev/shm
mount -n -t tmpfs tmpfs /dev/shm
ln -s /proc/self/fd /dev/fd
ls -la /dev >devices.log
stage=environment
# shellcheck disable=SC1091
source /opt/ros/noetic/setup.bash
# shellcheck disable=SC1091
source /usr/share/gazebo/setup.sh
export ROS_HOME="$PWD/ros" ROS_LOG_DIR="$PWD/ros-log"
export ROS_IP=127.0.0.1 ROS_MASTER_URI=http://127.0.0.1:11311
export GAZEBO_IP=127.0.0.1 GAZEBO_MASTER_URI=http://127.0.0.1:11345 IGN_IP=127.0.0.1
export GAZEBO_MODEL_DATABASE_URI='' GAZEBO_MODEL_PATH="$R3_DIR/models" GAZEBO_PLUGIN_PATH="$PWD:$GAZEBO_PLUGIN_PATH"
mkdir -p "$ROS_HOME" "$ROS_LOG_DIR"
[[ $ROS_DISTRO == noetic ]]
stage=master
roscore >roscore.log 2>&1 &
master_pid=$!
for _ in {1..50}; do
    if rosparam list >/dev/null 2>&1; then break; fi
    kill -0 "$master_pid"
    sleep .1
done
rosparam set /use_sim_time true
stage=world
gzserver --seed 42 --verbose -s libgazebo_ros_api_plugin.so "$PWD/motion.world" >gazebo.log 2>&1 &
export GZ_PID=$!
topics=(/clock /rosout /gazebo/model_states /lite3_sim/body_velocity /lite3_sim/motion_status
        /lite3_sim/joint_states /delivery/robot_arrived /delivery/goal /dog_target)
/opt/ros/noetic/lib/rosbag/record -O motion.bag __name:=motion_record "${topics[@]}" >record.log 2>&1 &
export BAG_PID=$!
stage=client
rc=0
if [[ $TASK == suite ]]; then
    program=(-m lite3_motion.exercise)
else
    program=(user_client.py)
fi
timeout -k 3 155 /usr/bin/python3 -Bu "${program[@]}" >client.log 2>&1 || rc=$?
echo "client_exit=$rc" >>stages.log
if [[ $TASK == client ]]; then
    stage=settle
    /usr/bin/python3 -B -m lite3_motion.settle >settle.log 2>&1 || rc=1
fi
stage=close
# Only signal direct children in this disposable PID namespace.
close_child() {
    local pid=$1 exe=$2
    [[ $(awk '/^PPid:/ {print $2}' "/proc/$pid/status") == 1 &&
        $(readlink -f "/proc/$pid/exe") == "$(realpath "$exe")" ]] || return 1
    kill -INT "$pid" || return 1
    wait "$pid"
}
grep -F "$PWD/libLite3Motion.so" "/proc/$GZ_PID/maps" >plugin.maps || rc=1
close_child "$BAG_PID" /opt/ros/noetic/lib/rosbag/record || rc=1
close_child "$GZ_PID" /usr/bin/gzserver || rc=1
[[ -s motion.bag && ! -e motion.bag.active && -s physics.csv ]] || rc=1
if [[ $rc == 0 ]]; then stage="done"; fi
exit "$rc"
