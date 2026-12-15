#!/usr/bin/env bash
set -eo pipefail
self=$(realpath "$0")
here=$(dirname "$self")
repo=$(realpath "$here/../..")
if [[ ${1:-} != --inside ]]; then
  export D_SCENE=single D_SHADOW=0 D_EV=0 D_MOVE=0 D_DIAG=0 D_WIDE=0 D_NOGNSS=0 D_STATIC=0 D_MODE_ONLY=0 D_ZERO_FCU=0 D_FULL=0 D_VERIFY_STOP=0
  if [[ ${1:-} == --scene ]]; then
    [[ ${2:-} == indoor || ${2:-} == outdoor ]] || exit 2
    export D_SCENE=$2
    shift 2
  fi
  if [[ ${1:-} == --wide && ${2:-} == --no-gnss ]]; then
    [[ $D_SCENE == indoor ]] || exit 2
    export D_NOGNSS=1 D_WIDE=1
    shift 2
    if [[ ${1:-} == --zero-fcu-bias && ${2:-} == --full-mission ]]; then
      export D_ZERO_FCU=1
      shift
    fi
    if [[ ${1:-} == --full-mission && ${2:-} == --verify-stop ]]; then
      [[ $# == 3 && $3 == --script-start && ! -v STATIC_IRIS_ACCEL_SIGMA ]] || exit 2
      export D_VERIFY_STOP=1
      set -- --full-mission --script-start
    fi
    if [[ ${1:-} == --full-mission ]]; then
      [[ $# == 2 && $2 == --script-start && ! -v STATIC_IRIS_ACCEL_SIGMA ]] || exit 2
      export D_FULL=1
      set -- --fusion-diagnostic --script-start
    fi
    if [[ ${1:-} == --zero-fcu-bias ]]; then
      [[ $# == 3 && $2 == --fusion-diagnostic && $3 == --script-start && ! -v STATIC_IRIS_ACCEL_SIGMA ]] || exit 2
      export D_ZERO_FCU=1
      shift
    fi
    if [[ $# == 1 && $1 == --mode-only ]]; then
      export D_MODE_ONLY=1
      set -- --fusion-check
    fi
    if [[ $# == 1 && $1 == --fusion-check ]]; then
      export D_STATIC=1 D_MOVE=1
    elif [[ $# != 2 || $1 != --fusion-diagnostic || $2 != --script-start ]]; then
      exit 2
    fi
  elif [[ ${1:-} == --wide ]]; then
    [[ $# == 3 && $2 == --fusion-diagnostic && $3 == --script-start ]] || exit 2
    export D_WIDE=1
    shift
  fi
  if [[ ${1:-} == --fusion-move || ${1:-} == --fusion-diagnostic ]]; then
    if [[ $1 == --fusion-diagnostic ]]; then export D_DIAG=1; fi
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
  if [[ $D_ZERO_FCU == 1 && $D_VERIFY_STOP == 1 ]]; then
    [[ $base == "$HOME/.local/state/lidardrone" && $D_FULL == 1 && $D_NOGNSS == 1 && $D_WIDE == 1 ]]
    if pgrep -x 'px4|gzserver|gzclient' >/dev/null; then exit 3; fi
    # Atomically claim the single approved observation before any simulation startup.
    ln -sT "$run" "$base/iris-zero-stop-20261213-once"
  fi
  if [[ -z ${EGO_WS:-} ]]; then
    bash "$repo/build_ros1.sh" >"$run/build.log" 2>&1 || { tail -20 "$run/build.log"; exit 1; }
    EGO_WS=$(sed -n 's|^Built \(.*\)/devel/setup.bash$|\1|p' "$run/build.log")
  fi
  export EGO_WS=$(realpath "$EGO_WS")
  rc=0
  timeout -k 4 255 unshare --mount --propagation private --user --map-root-user --net --pid --fork --mount-proc --kill-child bash "$self" --inside "$run" "${1:-}" || rc=$?
  if [[ $D_VERIFY_STOP == 1 && -s $run/moving.bag && -s $run/terminal.csv ]]; then
    source /opt/ros/noetic/setup.bash
    /usr/bin/python3 -B "$here/../adapters/hold_replay.py" --require-pass "$run" >"$run/stop.json" || rc=1
  elif [[ $D_VERIFY_STOP == 1 ]]; then
    rc=1
  fi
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
  variant=()
  if [[ $D_WIDE == 1 ]]; then variant=(wide); fi
  /usr/bin/python3 -B "$here/../adapters/prepare_scene.py" "$D_SCENE" "$3" "${variant[@]}"
  if [[ $D_WIDE == 1 ]]; then
    /usr/bin/python3 -B "$here/../adapters/check_wide.py" >wide.log
    /usr/bin/python3 -B "$here/../check_scene_bounds.py" scene.json --map-size 50 20 7 --xy-padding .6 >wide_bounds.log
  fi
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
if [[ $D_MODE_ONLY == 1 ]]; then
  [[ $D_STATIC == 1 && $D_NOGNSS == 1 && -z $3 ]] || exit 2
  sed -i '/<node pkg="controller"/a \      <remap from="/delivery_sim/mavros/cmd/arming" to="/disabled/no_service"/>' controller.launch
  grep -q /disabled/no_service controller.launch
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
  if [[ $D_NOGNSS == 1 ]]; then
    sed -i '/^param set EKF2_HGT_REF 3$/a param set EKF2_GPS_CTRL 0' sitl/vision.rcS
    sed -i 's/--scene indoor /--scene indoor --wide --no-gnss /;s/--shadow-lio/--fusion-diagnostic/' manifest.json
  fi
  if [[ $D_ZERO_FCU == 1 ]]; then
    baseline="$HOME/.local/state/lidardrone/integration.9flVZIBw"
    if [[ $D_FULL == 1 ]]; then baseline="$HOME/.local/state/lidardrone/integration.aPpJswSe"; fi
    cmp stock.world "$baseline/assembled.world"
    for f in sitl/vision.rcS controller.launch planner.launch thresholds.json scene.json; do
      cmp "$f" "$baseline/$f"
    done
    sed -i 's/--no-gnss /--no-gnss --zero-fcu-bias /' manifest.json
  fi
  if [[ $D_FULL == 1 ]]; then
    [[ $D_NOGNSS == 1 && $D_WIDE == 1 && $D_DIAG == 1 && $3 == --script-start ]]
    if [[ $D_ZERO_FCU == 1 ]]; then
      echo '0e0b5e1edd9dad82c0e4814a085762d6015078b58257c9e396fe8998affc65c5  assembled.world' | sha256sum -c -
    else
      echo 'b0f152ffd8155f926018da0cba11e1b0b4251536fd4f538aa9944aae09e8ec03  assembled.world' | sha256sum -c -
    fi
    sed -i 's/--fusion-diagnostic/--full-mission/' manifest.json
    if [[ $D_VERIFY_STOP == 1 ]]; then
      if [[ $D_ZERO_FCU == 1 ]]; then
        [[ "$PWD" == "$(readlink "$HOME/.local/state/lidardrone/iris-zero-stop-20261213-once")" ]]
      fi
      sed -i 's/--full-mission /--full-mission --verify-stop /' manifest.json
    fi
  fi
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
      if [[ $D_NOGNSS == 1 ]]; then
        for p in GPS_CTRL EV_DELAY BARO_CTRL DELAY_MAX; do
          "$build/bin/px4-param" show "EKF2_$p"
        done
      fi
      sleep 9
      for i in 1 2 3; do
        for topic in estimator_selector_status estimator_status_flags estimator_aid_src_ev_pos estimator_aid_src_ev_hgt; do
          "$build/bin/px4-listener" "$topic" >"../$topic.$i"
        done
        if [[ $D_NOGNSS == 1 ]]; then
          for topic in vehicle_visual_odometry vehicle_status vehicle_local_position failsafe_flags estimator_aid_src_gnss_pos estimator_aid_src_gnss_vel estimator_aid_src_gnss_hgt; do
            "$build/bin/px4-listener" "$topic" >"../$topic.$i" 2>&1 || true
          done
        fi
        sleep 1
      done
    ) >params.log 2>&1 || status=1
    /usr/bin/python3 -B -c 'import rosgraph,json; print(json.dumps(rosgraph.Master("/audit").getSystemState(),indent=2))' >fusion_graph.json
    kill -INT "$recorder"
    wait "$recorder"
    /usr/bin/python3 -B "$here/../adapters/fusion_check.py" || exit 1
    if [[ $D_MODE_ONLY == 1 ]]; then
      [[ $D_STATIC == 1 && -z $3 && $status == 0 ]] || exit 1
      sed -i 's/--fusion-check/--mode-only/' manifest.json
      /usr/bin/python3 -B "$here/../adapters/no_gnss.py" || true
      mv result.json before_mode.json
      stage="mode-only audit failed"
      timeout -k 2 18 /usr/bin/python3 -B "$here/../adapters/mode_only.py" "$build/bin/px4-listener"
      exit 0
    fi
    if [[ $D_NOGNSS == 1 ]]; then
      if [[ $D_STATIC == 1 ]]; then
        /usr/bin/python3 -B "$here/../adapters/no_gnss.py" || exit 1
        exit "$status"
      fi
      [[ $D_WIDE == 1 && $D_DIAG == 1 && $3 == --script-start && $status == 0 ]] || exit 1
      /usr/bin/python3 -B "$here/../adapters/no_gnss.py" --before-offboard || exit 1
    fi
    if [[ $D_MOVE != 1 || $status != 0 ]]; then exit "$status"; fi
    mv result.json stationary.json
    stage="moving check startup"
    export EV_LISTENER="$build/bin/px4-listener"
    sed -i 's/controller_truth/controller_fusion_probe/;s/--shadow-lio/--fusion-move/' manifest.json
    if [[ $D_DIAG == 1 ]]; then
      sed -i 's/controller_fusion_probe/controller_fusion_diagnostic/;s/--fusion-move/--fusion-diagnostic/' manifest.json
    fi
    if [[ $D_WIDE == 1 && $D_NOGNSS == 0 ]]; then sed -i 's/--fusion-diagnostic/--wide --fusion-diagnostic/' manifest.json; fi
    /opt/ros/noetic/lib/rosbag/record -O moving.bag /clock /evaluation/truth "${extra[@]}" \
      /delivery_sim/{lio/odom,lio/cloud,goal,planned,ego/planning/bspline,mavros/setpoint_raw/local,nav_mode} >moving_bag.log 2>&1 &
    recorder=$!
    rc=0
    observer_timeout=65
    if [[ $D_FULL == 1 ]]; then observer_timeout=110; fi
    ROS_NAMESPACE=/delivery_sim timeout -k 2 "$observer_timeout" /usr/bin/python3 -B "$here/../adapters/observe.py" --script-start || rc=$?
    if [[ $D_WIDE == 1 && ! -s freeze.json ]]; then
      # A missing observer (including wall timeout) must not leave physics advancing.
      kill -STOP "$GZ_PID" || true
      echo "observer fallback $rc" >freeze_fallback.log
      rc=1
    fi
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
