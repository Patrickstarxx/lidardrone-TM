#!/bin/bash
# Opt-in process isolation only. Never build into an existing workspace.
set -eo pipefail
here=$(dirname "$(realpath "$0")")
if [[ ${1-} != --inside ]]; then
    [[ $# == 2 && $1 == --simulation-node-only ]] || exit 2
    ws=$(realpath "$2")
    [[ $ws =~ ^/tmp/lidardrone-catkin\.[[:alnum:]]+$ ]]
    binary=$ws/devel/lib/controller/offb_NAV
    [[ -x $binary ]]
    overlay=$HOME/.local/share/lidardrone/noetic-mavros/root/opt/ros/noetic
    umask 077
    run=$(mktemp -d /tmp/grid-private.XXXXXXXX)
    echo "$run"
    cd "$run"
    sha256sum "$here/../../src/controller/src/offb_NAV.cpp" "$binary" "$here"/{terminal_guard.py,private_node.sh,private_test.py,wide.yaml} > before.sha256
    readlink /proc/self/ns/{net,pid} > parent.ns
    rc=0
    timeout -k 5 90 unshare -Urnmpf --mount-proc --kill-child \
        bash "$here/private_node.sh" --inside "$ws" "$overlay" || rc=$?
    sha256sum -c before.sha256 > unchanged.log
    echo "namespace_exit=$rc" | tee exit.log
    exit "$rc"
fi
[[ $$ == 1 && $(ip -o link show | wc -l) == 1 && $PWD =~ ^/tmp/grid-private\.[[:alnum:]]+$ ]]
ip link set lo up
readlink /proc/self/ns/{net,pid} > private.ns
[[ $(grep -Fxf parent.ns private.ns | wc -l) == 0 ]]
ip -o link show > links
grep -q '^1: lo:' links
ws=$2
overlay=$3
export HOME="$PWD" ROS_HOME="$PWD/ros" ROS_LOG_DIR="$PWD/log" PYTHONDONTWRITEBYTECODE=1
unset DISPLAY ROS_HOSTNAME ROS_NAMESPACE ROS_PACKAGE_PATH PYTHONPATH CMAKE_PREFIX_PATH LD_LIBRARY_PATH ROS_MASTER_URI
source /opt/ros/noetic/setup.bash
export PYTHONPATH="$overlay/lib/python3/dist-packages:$PYTHONPATH"
export ROS_IP=127.0.0.1 ROS_MASTER_URI=http://127.0.0.1:11311
python3 -B "$here/private_test.py" --prepare
# No artifacts linked into PATH, the catkin workspace, or the default launcher.
trap 'if [[ -f ./private_test_node ]]; then unlink ./private_test_node; fi' EXIT
g++ -std=c++14 -O0 -fsanitize=undefined -fno-sanitize-recover=all -Werror=return-type \
    -DROSCONSOLE_BACKEND_LOG4CXX -DROS_BUILD_SHARED_LIBS=1 '-DROS_PACKAGE_NAME="controller"' \
    -I"$ws/devel/include" -I/opt/ros/noetic/include/xmlrpcpp -I"$overlay/include" \
    offb_NAV.cpp -o private_test_node $(pkg-config --cflags --libs roscpp) > compile.log 2>&1
sha256sum private_test_node offb_NAV.cpp > build.sha256
roscore > core.log 2>&1 &
for i in {1..40}; do
    if timeout 2 rosparam list >/dev/null 2>&1; then break; fi
    sleep .2
done
rosparam set /use_sim_time true
python3 -B "$here/private_test.py" --probe
