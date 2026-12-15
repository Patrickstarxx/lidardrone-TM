#!/bin/bash
set -eo pipefail
here=$(dirname "$(realpath "$0")")
if [[ $# == 1 && $1 == --self-test ]]; then
    umask 077
    tmp=$(mktemp -d /tmp/grid-wchan.XXXXXXXX)
    echo "$tmp"
    cd "$tmp"
    readlink /proc/self/ns/{net,pid} >parent.ns
    exec timeout -k 2 25 unshare -Urnmpf --mount-proc --kill-child bash "$here/wait_fixture.sh" --inside
fi
[[ $# == 1 && $1 == --inside && $$ == 1 && $PWD =~ ^/tmp/grid-wchan\.[[:alnum:]]+$ ]]
[[ $(ip -o link show | wc -l) == 1 ]]
readlink /proc/self/ns/{net,pid} > private.ns
[[ $(grep -Fxf parent.ns private.ns | wc -l) == 0 ]]
g++ -std=c++14 -pthread -O2 "$here/wait_fixture.cpp" -o fixture
./fixture &
child=$!
python3 -B "$here/wait_fixture.py"
wait "$child"
