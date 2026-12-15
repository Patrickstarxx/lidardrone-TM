#!/usr/bin/env bash
# Gazebo Classic map only. Source no ROS/PX4/controller environment.
set -euo pipefail
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
world="$here/industrial_park.world"
export GAZEBO_MODEL_PATH="$here/models${GAZEBO_MODEL_PATH:+:$GAZEBO_MODEL_PATH}"
export GAZEBO_MODEL_DATABASE_URI=""
port="${TM_PARK_PORT:-11471}"
if ! [[ $port =~ ^[1-9][0-9]{3,4}$ ]] || (( port < 1024 || port > 65535 )); then
  echo "TM_PARK_PORT must be between 1024 and 65535" >&2
  exit 2
fi
export GAZEBO_MASTER_URI="http://127.0.0.1:$port"
export GAZEBO_IP=127.0.0.1 IGN_IP=127.0.0.1 IGN_PARTITION="tm_park_$port"
usage() {
  echo 'Usage: ./run.sh [gui|yard|aisle|truck|forklift|server|check|verify|sweep|measure|help]'
  echo '  gui       Gazebo Classic with GUI (default)'
  echo '  yard, aisle, truck, forklift   close-up camera presets'
  echo '  server    gzserver only, no GUI'
  echo '  check     local geometry and resource checks, then gz sdf -k'
  echo '  verify    isolated CPU ray, contact and clearance probes'
  echo '  sweep     compare ray and gpu_ray at 13 stations (requires X11/GL)'
  echo '  measure   isolated map-only headless timing sample'
}
if (( $# > 1 )); then usage >&2; exit 2; fi
case "${1:-gui}" in
  gui) exec gazebo --verbose "$world" ;;
  yard|aisle|truck|forklift) exec python3 -B "$here/tools/views.py" "$1" ;;
  server) exec gzserver --verbose "$world" ;;
  check)
    python3 -B "$here/tools/check.py"
    exec gz sdf -k "$world"
    ;;
  sweep) exec python3 -B "$here/tools/sweep.py" ;;
  verify|measure) exec python3 -B "$here/tools/probe.py" "$1" ;;
  help|-h|--help) usage ;;
  *) usage >&2; exit 2 ;;
esac
