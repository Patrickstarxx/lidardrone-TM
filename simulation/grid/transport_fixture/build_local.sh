#!/bin/bash
set -euo pipefail
[[ $# == 1 && $1 == --temporary ]]
[[ $(pkg-config --modversion gazebo) == 11.15.1 ]]
here=$(dirname "$(realpath "$0")")
umask 077
build=$(mktemp -d /tmp/gz-local-rebuild.XXXXXXXX)
echo "$build"
cd "$build"
mkdir original patched obj obj-patched original-lib patched-lib
url=https://raw.githubusercontent.com/gazebosim/gazebo-classic/gazebo11_11.15.1/gazebo/transport
while read -r checksum path; do
    [[ $checksum =~ ^[0-9a-f]{64}$ && $path =~ ^original/[A-Za-z]+\.cc$ ]]
    curl -fsSL --connect-timeout 5 --max-time 15 "$url/${path#original/}" -o "$path"
done <"$here/upstream-11.15.1.sha256"
sha256sum -c "$here/upstream-11.15.1.sha256" > verified.log
python3 -B "$here/candidate.py" original/ConnectionManager.cc patched/ConnectionManager.cc
compile() {
    local file=$1 out=$2
    g++ -O2 -g0 -fPIC -fvisibility=hidden -I/usr/include/gazebo-11/gazebo/transport \
        -DBUILDING_DLL_GZ_TRANSPORT -DGAZEBO_DEFAULT_MASTER_HOST='"localhost"' -DGAZEBO_DEFAULT_MASTER_PORT=11345 \
        $(pkg-config --cflags gazebo) -c "$file" -o "$out" >"${out%.o}.log" 2>&1
}
export -f compile
for file in original/*.cc; do echo "$file"; done | \
    xargs -P 3 -I ITEM bash -c 'compile "$1" "obj/$(basename "${1%.cc}").o"' _ ITEM
compile patched/ConnectionManager.cc obj-patched/ConnectionManager.o
link_library() {
    local output=$1
    shift
    g++ -shared -Wl,-soname,libgazebo_transport.so.11 -Wl,--no-undefined "$@" -o "$output" \
        -lgazebo_common -lgazebo_msgs -lboost_thread -lboost_system -lboost_filesystem -lboost_regex \
        -lboost_iostreams -lprotobuf -ltbb -lignition-math6 -pthread
}
link_library original-lib/libgazebo_transport.so.11 obj/*.o
others=()
for f in obj/*.o; do [[ $f == obj/ConnectionManager.o ]] || others+=("$f"); done
link_library patched-lib/libgazebo_transport.so.11 "${others[@]}" obj-patched/ConnectionManager.o
sha256sum {original-lib,patched-lib}/libgazebo_transport.so.11 > libraries.sha256
