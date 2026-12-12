#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
python3 -B worlds.py
HOME=$(mktemp -d /tmp/parcel-worlds.XXXXXXXX)
export HOME XDG_CACHE_HOME="$HOME/.cache"
echo "Logs $HOME"
export GAZEBO_MASTER_URI=http://127.0.0.1:11345 GAZEBO_IP=127.0.0.1 GAZEBO_MODEL_DATABASE_URI=""
for scene in indoor outdoor; do
  timeout -k 3 25 unshare --user --map-root-user --net --pid --fork --mount-proc --kill-child bash -ec '
    ip link set lo up
    gz sdf -k "$PWD/$1.world"
    gzserver --verbose --seed 42 "$PWD/$1.world" >"$HOME/$1.log" 2>&1 &
    server=$!
    sleep 2
    pose=$(gz model -w default -m delivery_pad -p)
    echo "$1 delivery_pad $pose"
    python3 -c "import json,sys; goal=json.load(open(sys.argv[1]))[\"goal_xyz_m\"]; sys.exit(list(map(float,sys.argv[2:5])) != goal[:2]+[0.005])" "$1.json" $pose
    kill -INT "$server"
  ' bash "$scene" 2>"$HOME/$scene.stderr"
done
