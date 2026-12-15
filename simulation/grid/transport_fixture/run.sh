#!/bin/bash
set -euo pipefail
if [[ ${1:-} == --inside ]]; then
    [[ $# == 2 && $$ == 1 && ( $2 == plain || $2 == trace || $2 == pulse ) && $PWD =~ ^/tmp/grid-transport\.[[:alnum:]]+$ ]]
    ulimit -c 0
    ip link set lo up
    ip -o link show > links.txt
    [[ $(wc -l < links.txt) == 1 && $(grep -c '^1: lo:' links.txt) == 1 ]]
    readlink /proc/self/ns/{net,pid} > private.ns
    [[ $(grep -Fxf parent.ns private.ns | wc -l) == 0 ]]
    export HOME=$PWD XDG_CACHE_HOME=$PWD/cache GAZEBO_IP=127.0.0.1
    export GAZEBO_MASTER_URI=http://127.0.0.1:11345 GAZEBO_MODEL_DATABASE_URI=''
    unset DISPLAY ROS_MASTER_URI GAZEBO_MODEL_PATH GAZEBO_PLUGIN_PATH GAZEBO_RESOURCE_PATH
    if [[ $2 == pulse ]]; then
        here=$(dirname "$(realpath "$0")")
        for spec in 'async control' 'async late' 'blocking late' 'blocking control'; do
            read -r mode arm <<< "$spec"
            timeout -k 2 23 env TOY_GZ_TRACE="$PWD/native-$mode-$arm.csv" gdb -q -nx -batch -return-child-result -x "$here/native_probe.gdb" --args ./gate "$mode" "$arm" "pulse-$mode-$arm.csv" >"pulse-$mode-$arm.log" 2>&1
        done
        exit
    fi
    if [[ $2 == trace ]]; then
        here=$(dirname "$(realpath "$0")")
        export TOY_TRACE_ROOT="$here"
        for mode in async blocking; do
            timeout -k 2 23 env TOY_GZ_TRACE="$PWD/native-$mode.csv" gdb -q -nx -batch -return-child-result -x "$TOY_TRACE_ROOT/native_probe.gdb" --args ./gate "$mode" steady "gate-$mode.csv" >"gate-$mode.log" 2>&1
        done
        exit
    fi
    for spec in 'async steady' 'blocking steady' 'blocking jitter' 'async jitter'; do
        read -r mode pace <<< "$spec"
        timeout -k 2 25 ./probe "$mode" "$pace" "$mode-$pace.csv" >"$mode-$pace.log" 2>&1
    done
    for mode in async blocking; do
        timeout -k 2 20 ./gate "$mode" steady "gate-$mode.csv" >"gate-$mode.log" 2>&1
    done
    exit
fi
[[ $# == 1 && ( $1 == --transport-only || $1 == --trace-gate || $1 == --pulse-ab ) ]]
mode=plain
[[ $1 != --trace-gate ]] || mode=trace
[[ $1 != --pulse-ab ]] || mode=pulse
here=$(dirname "$(realpath "$0")")
umask 077
run=$(mktemp -d /tmp/grid-transport.XXXXXXXX)
echo "$run"
cd "$run"
readlink /proc/self/ns/{net,pid} > parent.ns
pkg-config --modversion gazebo > gazebo.version
for target in probe gate; do
    g++ -O2 "$here/$target.cpp" -o "$target" $(pkg-config --cflags --libs gazebo) >"compile-$target.log" 2>&1
done
exec 9>"/tmp/lidardrone-disarmed-$UID.lock"
flock -n 9
if pgrep -ax 'gate|probe|gzserver|gzclient|px4|mavros_node|roscore|rosmaster|fastlio_mapping'; then exit 3; fi
timeout -k 2 150 unshare -Urnmpf --mount-proc --kill-child bash "$here/run.sh" --inside "$mode"
