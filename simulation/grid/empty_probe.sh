#!/bin/bash
set -eo pipefail
here=$(dirname "$(realpath "$0")")
if [[ $# == 1 && $1 == --empty-only ]]; then
    if pgrep -ax 'gzserver|gzclient|px4|mavros_node|roscore|rosmaster|fastlio_mapping'; then exit 3; fi
    umask 077
    run=$(mktemp -d /tmp/grid-empty.XXXXXXXX)
    echo "$run"
    cd "$run"
    readlink /proc/self/ns/{net,pid} > parent.ns
    g++ -std=c++17 -O0 -shared -fPIC "$here/empty_mark.cpp" -o libempty_mark.so $(pkg-config --cflags --libs gazebo) >compile.log 2>&1
    if pgrep -ax 'gzserver|gzclient|px4|mavros_node|roscore|rosmaster|fastlio_mapping'; then exit 3; fi
    exec 9>"/tmp/lidardrone-disarmed-$UID.lock"
    flock -n 9 || exit 3
    rc=0
    timeout -k 2 20 unshare -Urnmpf --mount-proc --kill-child bash "$here/empty_probe.sh" --inside || rc=$?
    echo "namespace_exit=$rc" | tee exit.log
    exit "$rc"
fi
[[ $$ == 1 && $1 == --inside && $PWD =~ ^/tmp/grid-empty\.[[:alnum:]]+$ ]]
ip link set lo up
ip -o link show > links
[[ $(wc -l < links) == 1 && $(grep -c '^1: lo:' links) == 1 ]]
readlink /proc/self/ns/{net,pid} > private.ns
[[ $(grep -Fxf parent.ns private.ns | wc -l) == 0 ]]
export HOME=$PWD XDG_CACHE_HOME=$PWD/cache
unset DISPLAY ROS_MASTER_URI GAZEBO_MODEL_PATH GAZEBO_PLUGIN_PATH GAZEBO_RESOURCE_PATH
source /usr/share/gazebo/setup.sh
export GAZEBO_IP=127.0.0.1 GAZEBO_MASTER_URI=http://127.0.0.1:11345 GAZEBO_MODEL_DATABASE_URI=''
export GAZEBO_PLUGIN_PATH=$PWD EMPTY_TEST_ONLY=isolated
echo '<sdf version="1.6"><world name="thread_check"><plugin name="mark" filename="libempty_mark.so"/></world></sdf>' > empty.world
python3 -B "$here/empty_probe.py"
