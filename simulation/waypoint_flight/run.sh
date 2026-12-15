#!/usr/bin/env bash
# Local delivery_quad only. No arguments = disarmed readiness audit.
set -e -o pipefail
self=$(realpath "$0")
here=$(dirname "$self")
sim=$(dirname "$here")
repo=$(dirname "$sim")
umask 077
if [[ ${1-} != --inside ]]; then
    action=--check
    route_count=2
    route_arg=''
    height=ev
    park=''
    full_window=0
    view=0
    view_env=()
    if [[ ${1-} == --seven ]]; then
        route_count=7
        route_arg='--seven '
        shift
        case "${1-}" in
            --baro|--baro-ref|--baro-delayed|--baro-ref-delayed)
                height=${1#--}
                route_arg+="$1 "
                shift ;;
        esac
        if [[ ${1-} == --park || ${1-} == --park-native || ${1-} == --park-quick200 ]]; then
            park=$1
            route_arg+="$1 "
            shift
            if [[ ${1-} == --full-window ]]; then
                full_window=1
                route_arg+='--full-window '
                shift
            fi
        fi
    fi
    if [[ ${1-} == --gui ]]; then
        [[ $park == --park && $height == ev && $full_window == 1 ]] ||
            { echo 'The live view is for --seven --park --full-window only.' >&2; exit 2; }
        [[ ${DISPLAY-} =~ ^:([0-9]+)(\.0)?$ ]] || { echo 'A local X11 display is required.' >&2; exit 2; }
        number=${BASH_REMATCH[1]}
        auth=$(realpath "${XAUTHORITY:-$HOME/.Xauthority}")
        [[ -S /tmp/.X11-unix/X$number && -f $auth && -r $auth && -O $auth && $auth != /tmp/* ]]
        xdpyinfo >/dev/null
        view_env=("VIEW_DISPLAY=:$number" "VIEW_AUTH=$auth")
        view=1
        route_arg+='--gui '
        shift
    fi
    case "$#:$*" in
        0:|1:--check) ;;
        1:--script-start) action=--script-start ;;
        *) echo "Usage: bash simulation/waypoint_flight/run.sh [--seven [HEIGHT] [PARK [--full-window]]] [--check|--script-start]" >&2
           echo "HEIGHT: --baro, --baro-ref, --baro-delayed, --baro-ref-delayed. PARK: --park, --park-native, --park-quick200." >&2
           echo 'F05 live view: --seven --park --full-window --gui [--check|--script-start]' >&2
           exit 2 ;;
    esac
    [[ $UID != 0 ]] || { echo 'Start as a regular user.' >&2; exit 2; }
    exec 9>"/tmp/lidardrone-disarmed-$UID.lock"
    flock -n 9 || { echo 'Another project simulation holds the lock.' >&2; exit 3; }
    ws=${EGO_WS:-}
    if [[ -z $ws ]]; then
        for d in /tmp/lidardrone-catkin.*; do
            if [[ -x $d/devel/lib/controller/offb_NAV && -x $d/devel/lib/ego_planner/traj_server ]] &&
               cmp -s "$d/src/controller/src/offb_NAV.cpp" "$repo/src/controller/src/offb_NAV.cpp"; then
                ws=$d
            fi
        done
    fi
    [[ -n $ws && -d $ws && -O $ws ]] || { echo 'Set EGO_WS to the matching build_ros1.sh workspace.' >&2; exit 2; }
    ws=$(realpath "$ws")
    [[ $ws =~ ^/tmp/lidardrone-catkin\.[[:alnum:]]+$ && -f $ws/devel/setup.bash ]]
    px=$(realpath "${PX4_DIR:-$HOME/PX4-Autopilot}")
    overlay=$(realpath "${MAVROS_OVERLAY_ROOT:-$HOME/.local/share/lidardrone/noetic-mavros/root}")
    lib=${GZ_TRANSPORT_LIB:-}
    if [[ -z $lib ]]; then
        for file in /tmp/gz-local-rebuild.*/patched-lib/libgazebo_transport.so.11; do
            if [[ -f $file && -O $file ]]; then lib=$file; fi
        done
    fi
    [[ -f $lib && -O $lib ]] || { echo 'Set GZ_TRANSPORT_LIB to the grid transport build.' >&2; exit 2; }
    base=${RESULTS_DIR:-${XDG_STATE_HOME:-$HOME/.local/state}/lidardrone}
    mkdir -p "$base"
    base=$(realpath "$base")
    [[ $base != /tmp && $base != /tmp/* ]] || { echo 'RESULTS_DIR must survive the private /tmp mount.' >&2; exit 2; }
    run=$(mktemp -d "$base/waypoints.XXXXXXXX")
    echo "Results: $run"
    cd "$run"
    readlink /proc/self/ns/{net,pid,mnt,user} > parent.ns
    cp "$lib" libgazebo_transport.so.11
    printf '%s  %s\n' fa787712267fb605d57c6e014c6b768c6fa30b9b2a1b70b7ce8cf6577cc69c84 libgazebo_transport.so.11 | sha256sum -c -
    mkdir transport
    mv libgazebo_transport.so.11 transport/
    printf 'cd %q\nEGO_WS=%q GZ_TRANSPORT_LIB=%q PX4_DIR=%q MAVROS_OVERLAY_ROOT=%q bash simulation/waypoint_flight/run.sh %s%q\n' \
        "$repo" "$ws" "$lib" "$px" "$overlay" "$route_arg" "$action" >reproduce.sh
    echo "$route_count" >route-count.txt
    echo "$height" >height-profile.txt
    case "$park" in
        --park) echo 'industrial_park-1.1' >park-profile.txt ;;
        --park-native) echo 'industrial_park-1.1-native' >park-profile.txt ;;
        --park-quick200) echo 'industrial_park-1.1-quick200' >park-profile.txt ;;
    esac
    if (( full_window )); then echo 600 >park-wall-seconds.txt; fi
    git -C "$repo" rev-parse HEAD >revision
    sha256sum "$here"/*.{py,sh,launch} "$here"/19991* "$repo"/src/controller/{src/*.cpp,launch/wypts_ctrl.launch} \
        "$sim"/adapters/{prepare_scene,ray_grid,tty_input}.py "$sim"/models/{assemble,motion}.py \
        "$sim"/sensors/{timed.py,mid360.py,adapter.py,motion_world.py,sensors.xml,fastlio.launch} "$sim"/avoidance/ego.launch "$ws"/devel/lib/{controller/{offb_NAV,cxr_egoctrl_v1},ego_planner/{ego_planner_node,traj_server},fast_lio/fastlio_mapping,lidar_to_mavros/lidar_to_mavros} \
        "$px/build/px4_sitl_default/bin/px4" "$overlay/opt/ros/noetic/lib/mavros/mavros_node" > sources.sha256
    if [[ -n $park ]]; then
        sha256sum "$sim"/industrial_park/{SHA256SUMS,industrial_park.world,tools/check.py} >> sources.sha256
    fi
    if (( view )); then
        sha256sum "$here"/live_view/{build.sh,park_view.cc,window.cc,observe.py} >>sources.sha256
        bash "$here/live_view/build.sh" >view-build.log 2>&1
    fi
    rc=0
    run_timeout=345
    if [[ $route_count == 7 ]]; then run_timeout=555; fi
    if (( full_window )); then run_timeout=835; fi
    timeout -k 6 "$run_timeout" env -i PATH=/usr/local/bin:/usr/bin:/bin:/usr/sbin:/sbin LANG=C.UTF-8 \
        HOME="$run" EGO_WS="$ws" PX4_DIR="$px" OVERLAY="$overlay" PYTHONDONTWRITEBYTECODE=1 \
        "${view_env[@]}" unshare --user --map-root-user --net --pid --mount --propagation private --fork --mount-proc --kill-child \
        bash "$self" --inside "$run" "$action" </dev/null || rc=$?
    echo "namespace_exit=$rc" | tee exit.log
    sha256sum -c sources.sha256 >unchanged.log || rc=1
    if [[ -s flight.bag && -s online.json ]]; then
        ( source "$ws/devel/setup.bash"
          export PYTHONPATH="$overlay/opt/ros/noetic/lib/python3/dist-packages:$PYTHONPATH"
          /usr/bin/python3 -B "$here/review.py" "$run" ) || rc=1
    else
        rc=1
    fi
    exit "$rc"
fi

[[ $# == 3 && $$ == 1 && $PWD == "$2" && $HOME == "$2" && ( $3 == --check || $3 == --script-start ) ]]
action=$3
ws=$EGO_WS
stage=isolation
failure() {
    rc=$?
    if (( rc != 0 )); then echo "stage=$stage exit=$rc" | tee -a failure.log >&2; fi
}
trap failure EXIT
trap 'exit 130' INT TERM
readlink /proc/self/ns/{net,pid,mnt,user} > private.ns
[[ $(grep -Fxf parent.ns private.ns | wc -l) == 0 && $(ip -o link show | wc -l) == 1 ]]
ip link set lo up
ip -br address >links
# The PX4 command socket and lock are under /tmp. Never use the host's copy.
mkdir .pin
if [[ -f live/gui.enabled ]]; then
    [[ $VIEW_DISPLAY =~ ^:[0-9]+$ && -r $VIEW_AUTH && $(cat park-profile.txt) == industrial_park-1.1 &&
       $(cat height-profile.txt) == ev && $(cat park-wall-seconds.txt) == 600 ]]
    sha256sum -c live/view.sha256 >live/verified.log
    x_socket=/tmp/.X11-unix/X${VIEW_DISPLAY#:}
    touch .pin/socket
    mount -n --bind "$x_socket" .pin/socket
fi
mount -n --bind "$ws" .pin
mount -n -t tmpfs -o mode=1777 tmpfs /tmp
mkdir -p "$ws"
mount -n --bind .pin "$ws"
umount -n .pin
if [[ -f live/gui.enabled ]]; then
    mkdir -p /tmp/.X11-unix
    touch "$x_socket"
    mount -n --bind .pin/socket "$x_socket"
    umount -n .pin/socket
    rm .pin/socket
    [[ -S $x_socket ]]
    # Pass display access only to the client and the window observer.
    mkdir -m 700 /tmp/park-runtime /tmp/park-cache
    viewer=("DISPLAY=$VIEW_DISPLAY" "XAUTHORITY=$VIEW_AUTH" "QT_X11_NO_MITSHM=1"
            "XDG_RUNTIME_DIR=/tmp/park-runtime" "XDG_CACHE_HOME=/tmp/park-cache")
    unset VIEW_DISPLAY VIEW_AUTH
    env "${viewer[@]}" xdpyinfo >live/display.log
fi
# No host serial ports, USB devices or PTYs in the child namespace.
for i in null zero random urandom full tty; do touch ".pin/$i"; mount -n --bind "/dev/$i" ".pin/$i"; done
mount -n -t tmpfs -o mode=755 tmpfs /dev
for i in null zero random urandom full tty; do touch "/dev/$i"; mount -n --bind ".pin/$i" "/dev/$i"; umount -n ".pin/$i"; done
mkdir /dev/{pts,shm}
mount -n -t devpts devpts /dev/pts -o newinstance,ptmxmode=0666,mode=0620
mount -n -t tmpfs tmpfs /dev/shm -o mode=1777
ln -s pts/ptmx /dev/ptmx
ln -s /proc/self/fd /dev/fd
fd_names=(stdin stdout stderr)
for i in 0 1 2; do ln -s "/proc/self/fd/$i" "/dev/${fd_names[$i]}"; done
ls -la /dev >devices.log

stage=workspace
for sub in controller planner/planner msg odometry/src/FAST_LIO odometry/src/lidar_to_mavros; do
    diff -qr --exclude=Log --exclude=build --exclude=devel --exclude='*.pyc' --exclude=__pycache__ "$repo/src/$sub" "$ws/src/$sub"
done
export PX_BUILD="$PX4_DIR/build/px4_sitl_default"
[[ $(git -C "$PX4_DIR" rev-parse HEAD) == 4817c0618a1286846116e90c6eb8919efaa013cf ]]
[[ $(pkg-config --modversion gazebo) == 11.15.1 ]]
(cd "$sim/models"; sha256sum -c delivery_quad.meshes.sha256) >meshes.log
source "$ws/devel/setup.bash"
source /usr/share/gazebo/setup.sh
source "$PX4_DIR/Tools/simulation/gazebo-classic/setup_gazebo.bash" "$PX4_DIR" "$PX_BUILD" >paths.log
export GAZEBO_MODEL_PATH="$sim/models:$GAZEBO_MODEL_PATH"
if [[ -e park-profile.txt ]]; then
    [[ $(cat park-profile.txt) =~ ^industrial_park-1\.1(-native|-quick200)?$ && $(cat route-count.txt) == 7 ]]
    export GAZEBO_MODEL_PATH="$sim/industrial_park/models:$GAZEBO_MODEL_PATH"
fi
export GAZEBO_IP=127.0.0.1 GAZEBO_MASTER_URI=http://127.0.0.1:11345 GAZEBO_MODEL_DATABASE_URI=''
export ROS_IP=127.0.0.1 ROS_MASTER_URI=http://127.0.0.1:11311 ROS_HOME="$PWD/ros" ROS_LOG_DIR="$PWD/ros-log"
prefix=$OVERLAY/opt/ros/noetic
export ROS_PACKAGE_PATH="$prefix/share:$ROS_PACKAGE_PATH"
export LD_LIBRARY_PATH="$prefix/lib:$OVERLAY/usr/lib/x86_64-linux-gnu:$LD_LIBRARY_PATH"
export PYTHONPATH="$prefix/lib/python3/dist-packages:$PYTHONPATH"
export GEOGRAPHICLIB_GEOID_PATH="$OVERLAY/usr/share/GeographicLib/geoids"
export PX4_SYS_AUTOSTART=19991 PX4_SIM_HOST_ADDR=127.0.0.1 PX4_SIM_MODEL=gazebo-classic_delivery_quad PX4_SIM_WORLD=none
[[ $ROS_DISTRO == noetic && $(rospack find controller) == "$ws/src/controller" && $(rospack find fast_lio) == "$ws/src/odometry/src/FAST_LIO" ]]
strings "$ws/devel/lib/fast_lio/fastlio_mapping" | grep -Fx "$ws/src/odometry/src/FAST_LIO/" >lio-build.log
mkdir debug
mount -n --bind "$PWD/debug" "$ws/src/odometry/src/FAST_LIO/Log"

stage=launch-inventory
roslaunch --nodes controller wypts_ctrl.launch >native-nodes.txt
roslaunch --dump-params controller wypts_ctrl.launch >native-params.yaml
[[ $(cat native-nodes.txt) == /offb_NAV ]]
python3 -B "$here/prepare.py" --private
native="$ws/src/controller/launch/wypts_ctrl.launch"
mount -n --bind "$PWD/wypts_ctrl.launch" "$native"
mount -n -o remount,bind,ro "$native"
cp "$here/chain.launch" .
chain=("$PWD/chain.launch" "waypoints:=$(cat waypoints.json)")
gz sdf -k assembled.world >sdf.log 2>&1
roslaunch --nodes "$PWD/lio.launch" >nodes.txt
roslaunch --nodes "$PWD/planner.launch" >>nodes.txt
roslaunch --nodes "${chain[@]}" >>nodes.txt
roslaunch --dump-params "${chain[@]}" >effective-params.yaml
python3 -B - <<'PY'
from pathlib import Path
import yaml, json
expected=['/sensor_lio','/mount_lidar_link','/mount_imu_link','/delivery_sim/ego',
          '/delivery_sim/trajectory','/delivery_sim/offb_NAV','/delivery_sim/cxr_egoctrl_v1']
if sorted(Path('nodes.txt').read_text().split()) != sorted(expected):
    raise SystemExit('unexpected nodes, see nodes.txt')
if yaml.safe_load(Path('effective-params.yaml').read_text()) != {'/waypoints':json.loads(Path('waypoints.json').read_text())}:
    raise SystemExit('wrong parameter scope')
PY
sha256sum assembled.world lio.launch planner.launch chain.launch wypts_ctrl*.launch waypoints.json route-count.txt height-profile.txt \
    ray_grid.py sitl/etc/init.d-posix/{rcS,airframes/19991_*} transport/libgazebo_transport.so.11 > inputs.sha256
if [[ -e park-profile.txt ]]; then
    sha256sum park-profile.txt park-geometry.json clearance.json scene.json >>inputs.sha256
fi
if [[ -e park-wall-seconds.txt ]]; then
    [[ -f park-profile.txt && $(cat park-wall-seconds.txt) == 600 ]]
    sha256sum park-wall-seconds.txt >>inputs.sha256
fi

stage=ros-master
roscore >roscore.log 2>&1 &
for i in {1..30}; do
    if timeout 2 rosparam list >/dev/null 2>&1; then break; fi
    sleep .2
done
rosparam set /use_sim_time true
ns=/delivery_sim/mavros
rosparam load "$prefix/share/mavros/launch/px4_config.yaml" "$ns"
rosparam set "$ns/plugin_whitelist" '[sys_status, sys_time, local_position, vision_pose_estimate, imu, setpoint_raw, command]'
rosparam set "$ns/fcu_url" 'udp://127.0.0.1:14540@127.0.0.1:14580'
rosparam set "$ns/gcs_url" ''
export MAVROS_EXE="$prefix/lib/mavros/mavros_node" GZ_EXE=/usr/bin/gzserver SITL_EXE="$PX_BUILD/bin/px4"
"$MAVROS_EXE" __ns:=/delivery_sim __name:=mavros >mavros.log 2>&1 &
export MAVROS_PID=$!
"$ws/devel/lib/lidar_to_mavros/lidar_to_mavros" __ns:=/delivery_sim __name:=bridge /Odometry:=/delivery_sim/lio/odom >bridge.log 2>&1 &
/opt/ros/noetic/lib/rosbag/record -O flight.bag /clock /gazebo/model_states /rosout \
    /gazebo/link_states /delivery_sim/lio/tf_static /delivery_sim/sensors/{raw/cloud,ray_grid} \
    /delivery_sim/{mavros/state,mavros/extended_state,mavros/statustext/recv,mavros/vision_pose/pose,mavros/local_position/pose,mavros/local_position/odom,mavros/setpoint_raw/local,mavros/setpoint_raw/target_local,mavlink/from,goal,nav_mode,ego/planning/bspline,planned,lio/odom,lio/cloud,ego/grid_map/occupancy_inflate,sensors/imu,sensors/timed} >bag.log 2>&1 &
export BAG_PID=$!
stage=simulator
LD_LIBRARY_PATH="$PWD/transport:$LD_LIBRARY_PATH" "$GZ_EXE" --seed 42 --verbose -s libgazebo_ros_api_plugin.so "$PWD/assembled.world" >gazebo.log 2>&1 &
export GZ_PID=$!
(cd sitl && exec "$SITL_EXE" -d "$PWD/etc") >px4.log 2>&1 &
export SITL_PID=$!
for i in {1..60}; do
    if grep -F " $PWD/transport/libgazebo_transport.so.11" "/proc/$GZ_PID/maps" >transport.maps; then break; fi
    kill -0 "$GZ_PID"
    sleep .1
done
test -s transport.maps
# One instance of each original node. No operator input or keyboard injection.
roslaunch "$PWD/planner.launch" >ego.log 2>&1 &
python3 -B "$sim/adapters/tty_input.py" /opt/ros/noetic/bin/roslaunch "${chain[@]}" >controllers.log 2>&1 &
# Bring up consumers and continuous IMU before starting scan pairs.
# Record the source grid first. Give FAST-LIO a fixed pre-roll on the
# full route, with no gating on sensor values or estimated positions.
settle=2
first_cloud=0.0
if [[ $(cat route-count.txt) == 7 ]]; then
    settle=1
    first_cloud=5.82
fi
printf 'settle_s=%s\nfirst_cloud_at_sim_s=%s\n' "$settle" "$first_cloud" > pacing.log
timeout 25 python3 -B -c 'import rospy,sys; rospy.init_node("settle"); rospy.sleep(float(sys.argv[1]))' "$settle"
roslaunch "$PWD/lio.launch" >lio.log 2>&1 &
python3 -B "$sim/sensors/timed.py" _first_cloud_at:="$first_cloud" /delivery_sim/sensors/raw/cloud:=/delivery_sim/sensors/ray_grid >timed.log 2>&1 &
python3 -B ray_grid.py >ray.log 2>&1 &
rc=0
# Attach after the original /clock pre-roll, when the world is already live.
if [[ -f live/gui.enabled ]]; then
    stage=live-client
    env "${viewer[@]}" LIBGL_ALWAYS_SOFTWARE=1 LP_NUM_THREADS=3 \
        LD_LIBRARY_PATH="$PWD/transport:$LD_LIBRARY_PATH" \
        /usr/bin/gzclient --verbose --gui-client-plugin "$PWD/live/park_view.so" >live/client.log 2>&1 &
    client_pid=$!
    env "${viewer[@]}" CLIENT_PID="$client_pid" python3 -B "$here/live_view/observe.py" "$action" \
        >live/observer.log 2>&1 &
    observer_pid=$!
    stage=live-preview
    for i in {1..600}; do
        if [[ -s live/preview.json ]]; then break; fi
        kill -0 "$client_pid" 2>/dev/null && kill -0 "$observer_pid" 2>/dev/null || break
        sleep .1
    done
    if [[ ! -s live/preview.json ]] || ! kill -0 "$client_pid" 2>/dev/null; then
        echo 'Preview unavailable. No flight action requested.' | tee -a failure.log >&2
        rc=1
    fi
fi
if (( rc == 0 )); then
    stage=readiness-or-flight
    gate_timeout=260
    if [[ $(cat route-count.txt) == 7 ]]; then gate_timeout=470; fi
    if [[ -e park-wall-seconds.txt ]]; then gate_timeout=750; fi
    timeout -k 3 "$gate_timeout" python3 -u -B "$here/pilot_gate.py" "$action" 2>&1 | tee gate.log || rc=$?
    echo "gate_exit=$rc" >gate-exit.log
fi
stage=recorder-shutdown
# Only direct children in this PID namespace. Keep the recorder alive through PX4 exit.
stop_child() {
    local pid=$1 exe=$2
    [[ $pid -gt 1 && $(readlink -f "/proc/$pid/exe") == "$(realpath "$exe")" &&
       $(awk '/^PPid:/ {print $2}' "/proc/$pid/status") == 1 ]] || return 1
    kill -INT "$pid" || return 1
    for i in {1..100}; do
        if ! kill -0 "$pid" 2>/dev/null; then wait "$pid"; return $?; fi
        sleep .05
    done
    return 1
}
stop_child "$SITL_PID" "$SITL_EXE" || { echo 'PX4 close failed' | tee -a failure.log; rc=1; }
stop_child "$BAG_PID" /opt/ros/noetic/lib/rosbag/record || { echo 'bag close failed' | tee -a failure.log; rc=1; }
test -s flight.bag
if [[ -f live/gui.enabled ]]; then
    wait "$observer_pid" || echo 'Window observer exited without completing capture.' >>live/observer.log
    if kill -0 "$client_pid" 2>/dev/null; then
        stop_child "$client_pid" /usr/bin/gzclient >live/client-close.log 2>&1 ||
            echo 'Client left for private namespace shutdown.' >>live/client-close.log
    fi
    sha256sum -c live/view.sha256 >>live/verified.log
fi
sha256sum -c inputs.sha256 > verified.log
if [[ -e park-profile.txt ]]; then
    (cd "$sim/industrial_park" && sha256sum -c SHA256SUMS) >park-verified.log
fi
if (( rc == 0 )); then stage=completed; else stage=see-gate-and-online-json; fi
exit "$rc"
