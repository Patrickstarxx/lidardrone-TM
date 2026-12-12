#!/usr/bin/env bash
set -eo pipefail
here=$(dirname "$(realpath "$0")")
if [[ ${1:-} != --inside ]]; then
  [[ $# == 0 || ( $# == 1 && $1 == --gui ) ]] || { echo "Usage: bash simulation/run_avoidance.sh [--gui]"; exit 2; }
  base=${XDG_STATE_HOME:-$HOME/.local/state}/lidardrone
  mkdir -p "$base"
  run=$(mktemp -d "$base/avoidance.XXXXXXXX")
  echo "Results: $run"
  if [[ -z ${EGO_WS:-} ]]; then
    bash "$here/../build_ros1.sh" >"$run/build.log" 2>&1 || {
      echo '{"pass":false,"stage":"build","reason":"see build.log"}' > "$run/result.json"
      tail -25 "$run/build.log"
      exit 1
    }
    EGO_WS=$(sed -n 's|^Built \(.*\)/devel/setup.bash$|\1|p' "$run/build.log")
    export EGO_WS
  fi
  exec timeout -k 5 140 unshare --user --map-root-user --net --pid --fork --mount-proc --kill-child bash "$here/run_avoidance.sh" --inside "$run" "${1:-}"
fi
[[ $$ == 1 && $(ip -o link show | wc -l) == 1 ]] || exit 2
ip link set lo up
run=$2
cd "$run"
trap 'exit 130' INT TERM
stage="PX4 v1.15.2 or SITL binary unavailable"
startup_result() {
  if [[ ! -s result.json ]]; then
    printf '{"pass":false,"stage":"startup","reason":"%s"}\n' "$stage" > result.json
  fi
}
trap startup_result EXIT
px=$(realpath "${PX4_DIR:-$HOME/PX4-Autopilot}")
build=$px/build/px4_sitl_default
[[ $(git -C "$px" describe --tags --exact-match) == v1.15.2 && -x $build/bin/px4 ]]
stage="Invalid EGO_WS or missing EGO executables"
[[ -x "$EGO_WS/devel/lib/ego_planner/ego_planner_node" && -x "$EGO_WS/devel/lib/ego_planner/traj_server" ]] || { echo 'Invalid EGO_WS'; exit 2; }
stage="ROS or Gazebo environment setup failed"
unset ROS_HOSTNAME ROS_NAMESPACE ROS_MASTER_URI ROS_PACKAGE_PATH PYTHONPATH CMAKE_PREFIX_PATH LD_LIBRARY_PATH GAZEBO_MODEL_PATH GAZEBO_PLUGIN_PATH
source "$EGO_WS/devel/setup.bash"
export ROS_IP=127.0.0.1 ROS_MASTER_URI=http://127.0.0.1:11311 ROS_HOME="$run/ros" ROS_LOG_DIR="$run/ros-log"
export GAZEBO_IP=127.0.0.1 GAZEBO_MASTER_URI=http://127.0.0.1:11345 GAZEBO_MODEL_DATABASE_URI=''
export PX4_SIM_MODEL=gazebo-classic_iris PX4_SIM_WORLD=none
source "$px/Tools/simulation/gazebo-classic/setup_gazebo.bash" "$px" "$build"
iris="$px/Tools/simulation/gazebo-classic/sitl_gazebo-classic/models/iris/iris.sdf"
stage="Iris serial-disabled configuration not found"
grep -q '<serialEnabled>0</serialEnabled>' "$iris"
root="${MAVROS_OVERLAY_ROOT:-$HOME/.local/share/lidardrone/noetic-mavros/root}"
prefix=/opt/ros/noetic
if [[ -x "$root/opt/ros/noetic/lib/mavros/mavros_node" ]]; then
  prefix="$root/opt/ros/noetic"
  export ROS_PACKAGE_PATH="$prefix/share:$ROS_PACKAGE_PATH"
  export LD_LIBRARY_PATH="$prefix/lib:$root/usr/lib/x86_64-linux-gnu:$LD_LIBRARY_PATH"
  export PYTHONPATH="$prefix/lib/python3/dist-packages:$PYTHONPATH"
  export GEOGRAPHICLIB_GEOID_PATH="$root/usr/share/GeographicLib/geoids"
fi
stage="ROS master or MAVROS setup failed"
roscore >roscore.log 2>&1 &
for i in {1..30}; do
  if timeout 2 rosparam list >/dev/null 2>&1; then break; fi
  sleep .2
done
rosparam set /use_sim_time true
ns=/delivery_sim/mavros
rosparam load "$prefix/share/mavros/launch/px4_config.yaml" "$ns"
rosparam load "$prefix/share/mavros/launch/px4_pluginlists.yaml" "$ns"
rosparam set "$ns/fcu_url" 'udp://127.0.0.1:14540@127.0.0.1:14557'
rosparam set "$ns/gcs_url" ''
"$prefix/lib/mavros/mavros_node" __ns:=/delivery_sim __name:=mavros >mavros.log 2>&1 &
gzserver --verbose -s libgazebo_ros_api_plugin.so "$here/avoidance/delivery.world" >gazebo.log 2>&1 &
if [[ $3 == --gui ]]; then
  stage="DISPLAY required for GUI"
  [[ -n ${DISPLAY:-} ]] || { echo 'DISPLAY required'; exit 2; }
  gzclient >gui.log 2>&1 &
fi
stage="simulator or mission failed to start or timed out, see process logs"
mkdir sitl
(cd sitl && exec "$build/bin/px4" -d "$build/etc") >px4.log 2>&1 &
roslaunch "$here/avoidance/ego.launch" >ego.log 2>&1 &
ROS_NAMESPACE=/delivery_sim timeout -k 3 110 /usr/bin/python3 -B "$here/avoidance/mission.py"
