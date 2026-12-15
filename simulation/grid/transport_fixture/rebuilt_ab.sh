#!/bin/bash
set -euo pipefail
here=$(dirname "$(realpath "$0")")
if [[ ${1:-} == --inside ]]; then
    [[ $# == 2 && $$ == 1 && $PWD =~ ^/tmp/grid-transport-rebuilt\.[[:alnum:]]+$ ]]
    build=$2
    [[ $build =~ ^/tmp/gz-local-rebuild\.[[:alnum:]]+$ ]]
    ip link set lo up
    ip -o link show > links.txt
    [[ $(wc -l < links.txt) == 1 && $(grep -c '^1: lo:' links.txt) == 1 ]]
    readlink /proc/self/ns/{net,pid} > private.ns
    [[ $(grep -Fxf parent.ns private.ns | wc -l) == 0 ]]
    export HOME=$PWD XDG_CACHE_HOME=$PWD/cache GAZEBO_IP=127.0.0.1
    export GAZEBO_MASTER_URI=http://127.0.0.1:11345 GAZEBO_MODEL_DATABASE_URI=''
    unset DISPLAY ROS_MASTER_URI GAZEBO_MODEL_PATH GAZEBO_PLUGIN_PATH GAZEBO_RESOURCE_PATH
    unset LD_PRELOAD LD_AUDIT
    ulimit -c 0
    for spec in 'original async gate' 'patched async gate' 'patched blocking gate' 'original blocking gate' 'original async probe' 'patched async probe'; do
        read -r arm mode fixture <<< "$spec"
        run=$arm-$mode-$fixture
        library=$build/$arm-lib/libgazebo_transport.so.11
        timeout -k 2 25 env LD_LIBRARY_PATH="$build/$arm-lib" LD_DEBUG=libs LD_DEBUG_OUTPUT="$PWD/$run.loader" \
            "./$fixture" "$mode" steady "$run.csv" >"$run.log" 2>&1
        grep -F "calling init: $library" "$run.loader."* >"$run.loaded"
    done
    exit
fi
[[ $# == 2 && $1 == --compare ]]
build=$(realpath "$2")
[[ $build =~ ^/tmp/gz-local-rebuild\.[[:alnum:]]+$ ]]
[[ $(pkg-config --modversion gazebo) == 11.15.1 ]]
umask 077
run=$(mktemp -d /tmp/grid-transport-rebuilt.XXXXXXXX)
echo "$run"
cd "$run"
readlink /proc/self/ns/{net,pid} > parent.ns
sha256sum "$build"/{original-lib,patched-lib}/libgazebo_transport.so.11 > libraries.sha256
for target in probe gate; do
    g++ -O2 "$here/$target.cpp" -o "$target" $(pkg-config --cflags --libs gazebo) >"compile-$target.log" 2>&1
done
exec 9>"/tmp/lidardrone-disarmed-$UID.lock"
flock -n 9
if pgrep -ax 'gate|probe|gzserver|gzclient|px4|mavros_node|roscore|rosmaster|fastlio_mapping'; then exit 3; fi
timeout -k 2 150 unshare -Urnmpf --mount-proc --kill-child bash "$here/rebuilt_ab.sh" --inside "$build"
