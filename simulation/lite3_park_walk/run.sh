#!/usr/bin/env bash
# Run only the Lite3 ground robot and the original park on a dedicated local Gazebo master.
set -e
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SIM="$(dirname "$HERE")"
mode=${1:-gui}
case "$mode" in
  gui|frames|headless) ;;
  *) echo "usage: $0 [gui|frames|headless]" >&2; exit 2 ;;
esac
dir="$(mktemp -d "${TMPDIR:-/tmp}/lite3-park.XXXXXXXX")"
echo "Results: $dir"
cd "$dir"
if [[ -n ${LITE3_PLUGIN:-} ]]; then
  cp -n "$LITE3_PLUGIN" "$dir/libLite3ParkWalk.so"
else
  pkg-config --exists gazebo || { echo "Install Gazebo Classic 11 development headers (libgazebo11-dev / libgazebo-dev)." >&2; exit 1; }
  g++ -shared -fPIC -O1 $(pkg-config --cflags gazebo) -std=c++17 "$HERE/ParkWalk.cc" -o "$dir/libLite3ParkWalk.so" $(pkg-config --libs gazebo)
fi
export GAZEBO_MODEL_DATABASE_URI="" GAZEBO_IP=127.0.0.1 IGN_IP=127.0.0.1
export GAZEBO_MODEL_PATH="$SIM/industrial_park/models:$SIM/quadruped_lite3/models${GAZEBO_MODEL_PATH:+:$GAZEBO_MODEL_PATH}"
export GAZEBO_PLUGIN_PATH="$dir${GAZEBO_PLUGIN_PATH:+:$GAZEBO_PLUGIN_PATH}"
port=$(python3 - <<'PY'
import socket
with socket.socket() as s:
    s.bind(('127.0.0.1',0))
    print(s.getsockname()[1])
PY
)
export GAZEBO_MASTER_URI="http://127.0.0.1:$port" IGN_PARTITION=lite3_park_"$port"
echo "Gazebo local master: $GAZEBO_MASTER_URI"
case "$mode" in
  headless) python3 "$HERE/scene.py" --fast
    python3 "$HERE/headless.py"
    python3 "$HERE/report.py" lite3.csv ;;
  gui) python3 "$HERE/scene.py"
    exec gazebo --verbose --seed 42 "$dir/lite3_park.world" ;;
  frames) python3 "$HERE/scene.py" --frames
    echo "Press Play after each pause at 2.000, 5.437 and 11.040 s; close after the third frame."
    exec gazebo --verbose --seed 42 "$dir/lite3_park.world" ;;
esac

