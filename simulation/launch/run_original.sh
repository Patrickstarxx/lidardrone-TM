#!/usr/bin/env bash
set -eo pipefail
self=$(realpath "$0")
here=$(dirname "$self")
repo=$(realpath "$here/../..")
if [[ ${1:-} != --inside ]]; then
  export D_SCENE=single D_SHADOW=0 D_EV=0 D_MOVE=0
  if [[ ${1:-} == --scene ]]; then
    [[ ${2:-} == indoor || ${2:-} == outdoor ]] || exit 2
    export D_SCENE=$2
    shift 2
  fi
  if [[ ${1:-} == --fusion-move ]]; then
    [[ $D_SCENE == indoor && $# == 2 && $2 == --script-start ]] || exit 2
    export D_SHADOW=1 D_EV=1 D_MOVE=1
    shift
  fi
  if [[ ${1:-} == --fusion-check ]]; then
    [[ $D_SCENE == indoor && $# == 1 ]] || exit 2
    export D_SHADOW=1 D_EV=1
    shift
  fi
  if [[ ${1:-} == --shadow-lio ]]; then
    [[ $D_SCENE == indoor && $# == 2 && $2 == --script-start ]] || exit 2
    export D_SHADOW=1
    shift
  fi
  [[ $# == 0 || ( $# == 1 && $1 == --script-start ) ]] || exit 2
  base=${XDG_STATE_HOME:-$HOME/.local/state}/lidardrone
  mkdir -p "$base"
  run=$(mktemp -d "$base/integration.XXXXXXXX")
  echo "Results: $run"
  if [[ -z ${EGO_WS:-} ]]; then
    bash "$repo/build_ros1.sh" >"$run/build.log" 2>&1 || { tail -20 "$run/build.log"; exit 1; }
    EGO_WS=$(sed -n 's|^Built \(.*\)/devel/setup.bash$|\1|p' "$run/build.log")
  fi
  export EGO_WS=$(realpath "$EGO_WS")
  rc=0
  timeout -k 4 255 unshare --mount --propagation private --user --map-root-user --net --pid --fork --mount-proc --kill-child bash "$self" --inside "$run" "${1:-}" || rc=$?
  if [[ $D_EV == 1 ]]; then exit "$rc"; fi
  if [[ $D_SHADOW == 1 && -s $run/shadow.bag ]]; then
    source /opt/ros/noetic/setup.bash
    if [[ -s "$run/manifest.json" && -s "$run/actual.csv" ]]; then
      /usr/bin/python3 -B "$here/../metrics/replay.py" --config "$run/thresholds.json" "$run" >"$run/replay.json" || rc=1
    fi
    /usr/bin/python3 -B "$here/../adapters/score_shadow.py" "$run" || exit 1
  fi
  exit "$rc"
fi
[[ $$ == 1 && $(ip -o link show | wc -l) == 1 ]]
ip link set lo up
cd "$2"
trap 'exit 130' INT TERM
stage="workspace checks"
startup_failure() {
  if [[ ! -s result.json ]]; then
    printf '{"pass":false,"reason":"%s"}\n' "$stage" >result.json
  fi
}
trap startup_failure EXIT
for d in controller planner/planner msg; do
  diff -qr --exclude=build --exclude=devel --exclude='*.pyc' --exclude=__pycache__ "$repo/src/$d" "$EGO_WS/src/$d"
done
for exe in offb_NAV cxr_egoctrl_v1; do
  sha256sum "$EGO_WS/devel/lib/controller/$exe" >> binaries.sha256
done
stage="simulator dependencies"
px=$(realpath "${PX4_DIR:-$HOME/PX4-Autopilot}")
build=$px/build/px4_sitl_default
[[ $(git -C "$px" describe --tags --exact-match) == v1.15.2 && -x $build/bin/px4 ]]
gz=$px/Tools/simulation/gazebo-classic
grep -q '<serialEnabled>0</serialEnabled>' "$gz/sitl_gazebo-classic/models/iris/iris.sdf"
unset ROS_HOSTNAME ROS_NAMESPACE ROS_MASTER_URI ROS_PACKAGE_PATH PYTHONPATH CMAKE_PREFIX_PATH LD_LIBRARY_PATH GAZEBO_MODEL_PATH GAZEBO_PLUGIN_PATH
source "$EGO_WS/devel/setup.bash"
if [[ $D_SHADOW == 1 ]]; then
  source /usr/share/gazebo/setup.sh
  unset DISPLAY
fi
source "$gz/setup_gazebo.bash" "$px" "$build"
export ROS_IP=127.0.0.1 ROS_MASTER_URI=http://127.0.0.1:11311 ROS_HOME="$PWD/ros" ROS_LOG_DIR="$PWD/ros-log"
export GAZEBO_IP=127.0.0.1 GAZEBO_MASTER_URI=http://127.0.0.1:11345 GAZEBO_MODEL_DATABASE_URI=''
export PX4_SIM_MODEL=gazebo-classic_iris PX4_SIM_WORLD=none
root="${MAVROS_OVERLAY_ROOT:-$HOME/.local/share/lidardrone/noetic-mavros/root}"
prefix=/opt/ros/noetic
if [[ -x "$root/opt/ros/noetic/lib/mavros/mavros_node" ]]; then
  prefix="$root/opt/ros/noetic"
  export ROS_PACKAGE_PATH="$prefix/share:$ROS_PACKAGE_PATH"
  export LD_LIBRARY_PATH="$prefix/lib:$root/usr/lib/x86_64-linux-gnu:$LD_LIBRARY_PATH"
  export PYTHONPATH="$prefix/lib/python3/dist-packages:$PYTHONPATH"
  export GEOGRAPHICLIB_GEOID_PATH="$root/usr/share/GeographicLib/geoids"
fi
world="$here/../avoidance/delivery.world"
planner="$here/../avoidance/ego.launch"
controller="$here/original.launch"
args=()
if [[ $D_SCENE != single ]]; then
  stage="scene preparation"
  /usr/bin/python3 -B "$here/../check_scene_bounds.py" "$here/../worlds/$D_SCENE.json" --map-size 50 20 7 --xy-padding .6 >bounds.log
  /usr/bin/python3 -B "$here/../adapters/prepare_scene.py" "$D_SCENE" "$3"
  world="$PWD/assembled.world"
  planner="$PWD/planner.launch"
  controller="$PWD/controller.launch"
  args=(--seed "$(cat seed)")
fi
if [[ $D_SHADOW == 1 ]]; then
  stage="shadow prerequisites"
  [[ $D_SCENE == indoor && ( $3 == --script-start || ( $D_EV == 1 && -z $3 ) ) && $EGO_WS =~ ^/tmp/lidardrone-catkin\.[[:alnum:]]+$ ]]
  sensors=$(realpath "$here/../sensors")
  lio=src/odometry/src/FAST_LIO
  bin="$EGO_WS/devel/lib/fast_lio/fastlio_mapping"
  diff -qr --exclude=Log "$repo/$lio" "$EGO_WS/$lio"
  strings "$bin" | grep -Fx "$EGO_WS/$lio/"
  mkdir debug
  mount --bind "$PWD/debug" "$EGO_WS/$lio/Log"
  [[ $(rospack find fast_lio) == "$EGO_WS/$lio" ]]
  iris="$gz/sitl_gazebo-classic/models/iris/iris.sdf"
  sha256sum "$bin" "$iris" "$sensors"/*.{py,xml,launch} >shadow.sha256
  PYTHONPATH="$sensors:$PYTHONPATH" /usr/bin/python3 -B "$here/../adapters/mount_shadow.py" "$iris"
fi
if [[ $D_EV == 1 ]]; then
  bridge=src/odometry/src/lidar_to_mavros
  diff -qr "$repo/$bridge" "$EGO_WS/$bridge"
  bridge_bin="$EGO_WS/devel/lib/lidar_to_mavros/lidar_to_mavros"
  sha256sum "$bridge_bin" >>binaries.sha256
  sed -i 's|to="truth"|to="lio/odom"|g;s|to="obstacle"|to="lio/cloud"|g' planner.launch
  sed -i 's|to="truth"|to="mavros/local_position/odom"|g;s|to="truth_pose"|to="mavros/local_position/pose"|g;s|to="truth_velocity"|to="mavros/local_position/velocity"|g' controller.launch
  sed -i 's/"shadow": "sensor_lio"/"fusion_check": true/;s/--scene indoor"/--scene indoor --fusion-check"/' manifest.json
fi
stage="isolated ROS setup"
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
export MAVROS_PID=$! MAVROS_EXE="$prefix/lib/mavros/mavros_node"
stage="SITL or ROS nodes failed or timed out"
if [[ $D_SHADOW == 1 ]]; then
  args+=(--verbose)
  export PYTHONDONTWRITEBYTECODE=1
  extra=()
  if [[ $D_EV == 1 ]]; then
    extra=(/delivery_sim/mavros/{state,vision_pose/pose,local_position/odom})
    "$bridge_bin" __ns:=/delivery_sim __name:=bridge /Odometry:=/delivery_sim/lio/odom >bridge.log 2>&1 &
  fi
  /opt/ros/noetic/lib/rosbag/record "${extra[@]}" -O shadow.bag /clock /evaluation/truth \
    /delivery_sim/{truth,nav_mode,mavros/local_position/pose,lio/odom,lio/cloud,lio/tf_static,sensors/ray_grid,sensors/raw/cloud,sensors/raw/imu,sensors/timed,sensors/imu} >bag.log 2>&1 &
  recorder=$!
  /usr/bin/python3 -B "$here/../adapters/resources.py" >resources.log 2>&1 &
fi
gzserver "${args[@]}" -s libgazebo_ros_api_plugin.so "$world" >gazebo.log 2>&1 &
export GZ_PID=$! GZ_EXE="$(command -v gzserver)"
mkdir sitl
startup=()
if [[ $D_MOVE == 1 ]]; then
  # Reboot-required on PX4 1.15.2. Apply before EKF2 starts, in this run only.
  sed '/^\. px4-rc.params$/a param set EKF2_HGT_REF 3\nparam set EKF2_EV_CTRL 3' "$build/etc/init.d-posix/rcS" >sitl/vision.rcS
  startup=(-s "$PWD/sitl/vision.rcS")
fi
(cd sitl && exec "$build/bin/px4" -d "$build/etc" "${startup[@]}") >px4.log 2>&1 &
export SITL_PID=$! SITL_EXE="$build/bin/px4"
roslaunch "$planner" >ego.log 2>&1 &
roslaunch "$controller" >controllers.log 2>&1 &
if [[ $D_SHADOW == 1 ]]; then
  # Allow the body to settle after spawn before initial IMU integration.
  /usr/bin/python3 -B -c 'import rospy; rospy.init_node("settle"); rospy.sleep(1.5)'
  /usr/bin/python3 -B "$here/../adapters/ray_grid.py" >grid.log 2>&1 &
  /usr/bin/python3 -B "$sensors/timed.py" /delivery_sim/sensors/raw/cloud:=/delivery_sim/sensors/ray_grid >timed.log 2>&1 &
  roslaunch "$here/shadow.launch" >lio.log 2>&1 &
  stage="missing FAST-LIO data, inspect gazebo.log, timed.log and lio.log"
  if ! timeout 15 /usr/bin/python3 -B -c 'import rospy; from nav_msgs.msg import Odometry; rospy.init_node("check_shadow"); print(rospy.wait_for_message("/delivery_sim/lio/odom",Odometry,timeout=10).header)' >shadow_check.log 2>&1; then
    kill -INT "$recorder"
    wait "$recorder"
    exit 1
  fi
  if [[ $D_EV == 1 ]]; then
    stage="disarmed fusion probe failed"
    status=0
    (
      set -e
      cd sitl
      "$build/bin/px4-param" set EKF2_EV_CTRL 3
      "$build/bin/px4-param" show EKF2_EV_CTRL
      if [[ $D_MOVE == 1 ]]; then
        "$build/bin/px4-param" show EKF2_HGT_REF | tee ../height.log
        grep -Eq 'EKF2_HGT_REF .*: 3$' ../height.log || exit 1
      fi
      sleep 9
      for i in 1 2 3; do
        for topic in estimator_selector_status estimator_status_flags estimator_aid_src_ev_pos estimator_aid_src_ev_hgt; do
          "$build/bin/px4-listener" "$topic" >"../$topic.$i"
        done
        sleep 1
      done
    ) >params.log 2>&1 || status=1
    /usr/bin/python3 -B -c 'import rosgraph,json; print(json.dumps(rosgraph.Master("/audit").getSystemState(),indent=2))' >fusion_graph.json
    kill -INT "$recorder"
    wait "$recorder"
    /usr/bin/python3 -B "$here/../adapters/fusion_check.py" || exit 1
    if [[ $D_MOVE != 1 || $status != 0 ]]; then exit "$status"; fi
    mv result.json stationary.json
    stage="moving check startup"
    export EV_LISTENER="$build/bin/px4-listener"
    sed -i 's/controller_truth/controller_fusion_probe/;s/--shadow-lio/--fusion-move/' manifest.json
    /opt/ros/noetic/lib/rosbag/record -O moving.bag /clock /evaluation/truth "${extra[@]}" \
      /delivery_sim/{lio/odom,lio/cloud,goal,planned,ego/planning/bspline,mavros/setpoint_raw/local,nav_mode} >moving_bag.log 2>&1 &
    recorder=$!
    rc=0
    ROS_NAMESPACE=/delivery_sim timeout -k 2 65 /usr/bin/python3 -B "$here/../adapters/observe.py" --script-start || rc=$?
    kill -INT "$recorder"
    wait "$recorder"
    test -s moving.bag
    exit "$rc"
  fi
  rosparam dump "$PWD/lio_mapping.yaml" /mapping
  rosparam dump "$PWD/lio_common.yaml" /common
  rosparam dump "$PWD/lio_preprocess.yaml" /preprocess
  stage="SITL simulation or mission failed"
fi
rc=0
ROS_NAMESPACE=/delivery_sim timeout -k 3 215 /usr/bin/python3 -B "$here/../adapters/observe.py" "$3" || rc=$?
if [[ $D_SHADOW == 1 ]]; then
  sleep .5
  kill -INT "$recorder" || exit 1
  wait "$recorder" || exit 1
  test -s shadow.bag || exit 1
fi
exit "$rc"
