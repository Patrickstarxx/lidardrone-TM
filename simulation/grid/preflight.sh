#!/bin/bash
set -eo pipefail
here=$(dirname "$(realpath "$0")")
if [[ ${1-} != --inside ]]; then
    [[ ( $# == 2 && ( $1 == --check-only || $1 == --disarmed-check || $1 == --stationary-45 ) ) ||
       ( $# == 3 && $1 == --stationary-45 && ( $3 == --perf || $3 == --waittrace || $3 == --imutrace || $3 == --imutrace-pair || $3 == --imutrace-native ) ) ||
       ( $# == 5 && $1 == --stationary-45 && $3 == --transport-compare && ( $5 == original || $5 == patched ) ) ]] || exit 2
    ws=$(realpath "$2")
    [[ $ws =~ ^/tmp/lidardrone-catkin\.[[:alnum:]]+$ ]]
    if [[ $1 != --check-only ]]; then
        if pgrep -ax 'gzserver|gzclient|px4|mavros_node|roscore|rosmaster'; then exit 3; fi
        exec 9>"/tmp/lidardrone-disarmed-$UID.lock"
        flock -n 9 || exit 3
    fi
    rebuild=
    if [[ ${3-} == --transport-compare ]]; then
        rebuild=$(realpath "$4")
        [[ $rebuild =~ ^/tmp/gz-local-rebuild\.[[:alnum:]]+$ ]]
    fi
    home=$HOME
    umask 077
    run=$(mktemp -d /tmp/delivery-check.XXXXXXXX)
    echo "$run"
    cd "$run"
    readlink /proc/self/ns/{net,pid} > parent.ns
    rc=0
    timeout -k 5 210 unshare -Urnmpf --mount-proc --kill-child \
        bash "$here/preflight.sh" --inside "$ws" "$home" "$1" "${3-}" "$rebuild" "${5-}" || rc=$?
    echo "namespace_exit=$rc" | tee exit.log
    exit "$rc"
fi
[[ $$ == 1 && $(ip -o link show | wc -l) == 1 && $PWD =~ ^/tmp/delivery-check\.[[:alnum:]]+$ ]]
ip link set lo up
readlink /proc/self/ns/{net,pid} > private.ns
[[ $(grep -Fxf parent.ns private.ns | wc -l) == 0 ]]
ip -o link show > links
grep -q '^1: lo:' links
ws=$2
px=$3/PX4-Autopilot
build=$px/build/px4_sitl_default
profile=$3/.local/state/lidardrone/model-acceptance-20261212-2322/ready-250hz.bilppVAc/sitl/etc/init.d-posix/airframes/19991_gazebo-classic_delivery_quad
export HOME="$PWD" ROS_HOME="$PWD/ros" ROS_LOG_DIR="$PWD/log" PYTHONDONTWRITEBYTECODE=1
unset DISPLAY ROS_HOSTNAME ROS_NAMESPACE ROS_PACKAGE_PATH PYTHONPATH CMAKE_PREFIX_PATH LD_LIBRARY_PATH ROS_MASTER_URI GAZEBO_PLUGIN_PATH GAZEBO_MODEL_PATH
source "$ws/devel/setup.bash"
source /usr/share/gazebo/setup.sh
source "$px/Tools/simulation/gazebo-classic/setup_gazebo.bash" "$px" "$build" > paths.log
export GAZEBO_IP=127.0.0.1 GAZEBO_MASTER_URI=http://127.0.0.1:11345 GAZEBO_MODEL_DATABASE_URI=''
if [[ ${5-} == --transport-compare ]]; then
    [[ $4 == --stationary-45 && $6 =~ ^/tmp/gz-local-rebuild\.[[:alnum:]]+$ && ( $7 == original || $7 == patched ) ]]
    libdir="$6/$7-lib"
    library="$libdir/libgazebo_transport.so.11"
    [[ -f $library && ! -L $library && $(pkg-config --modversion gazebo) == 11.15.1 ]]
    sha256sum "$library" /lib/x86_64-linux-gnu/libgazebo_transport.so.11 > transport.sha256
    printf '%s\n' "$7" > transport.arm
fi
export GAZEBO_MODEL_PATH="$here/../models:$GAZEBO_MODEL_PATH"
export ROS_IP=127.0.0.1 ROS_MASTER_URI=http://127.0.0.1:11311
python3 -B "$here/preflight.py" --check-only "$ws" "$px" "$profile"
gz sdf -k assembled.world > sdf.log 2>&1
roslaunch --nodes "$PWD/lio.launch" > nodes.log
sha256sum -c sources.sha256 > unchanged.log
[[ $4 == --disarmed-check || $4 == --stationary-45 ]] || exit 0
if [[ $4 == --stationary-45 ]]; then
    old=/tmp/delivery-check.7txfaGWc
    cp "$here/duration45.json" .
    cmp startup.diff "$old/startup.diff"
    grep -vE ' /(.*)/grid/(stationary.py|preflight.sh)$' "$old/sources.sha256" > baseline.sha256
    grep -q 'assembled.world$' baseline.sha256
    sha256sum -c baseline.sha256 > baseline.log
    sha256sum duration45.json "$here/duration45.py" >> sources.sha256
    if [[ ${5-} == --perf ]]; then
        compare=/tmp/delivery-check.JBcy6TM2
        grep -v '/grid/preflight.sh$' "$compare/sources.sha256" > compare.sha256
        cmp "$compare/duration45.json" duration45.json
        sha256sum -c compare.sha256 > compare.log
        sha256sum "$here/perf_watch.py" >> sources.sha256
    fi
    if [[ ${5-} == --transport-compare ]]; then
        sha256sum "$here/perf_watch.py" "$here/transport_stop.py" >> sources.sha256
    fi
fi
prefix=$3/.local/share/lidardrone/noetic-mavros/root/opt/ros/noetic
root=$3/.local/share/lidardrone/noetic-mavros/root
export ROS_PACKAGE_PATH="$prefix/share:$ROS_PACKAGE_PATH"
export LD_LIBRARY_PATH="$prefix/lib:$root/usr/lib/x86_64-linux-gnu:$LD_LIBRARY_PATH"
export PYTHONPATH="$prefix/lib/python3/dist-packages:$PYTHONPATH"
export GEOGRAPHICLIB_GEOID_PATH="$root/usr/share/GeographicLib/geoids"
export PX4_SYS_AUTOSTART=19991 PX4_SIM_HOST_ADDR=127.0.0.1 PX4_SIM_MODEL=gazebo-classic_delivery_quad PX4_SIM_WORLD=none
mkdir debug
mount --bind "$PWD/debug" "$ws/src/odometry/src/FAST_LIO/Log"
[[ $(rospack find fast_lio) == "$ws/src/odometry/src/FAST_LIO" ]]
sha256sum "$here"/{stationary.py,preflight.sh} "$prefix/lib/mavros/mavros_node" >> sources.sha256
roscore > core.log 2>&1 &
for i in {1..35}; do
    if timeout 2 rosparam list >/dev/null 2>&1; then break; fi
    sleep .2
done
rosparam set /use_sim_time true
rosparam load waypoints.yaml /waypoints
ns=/delivery_sim/mavros
rosparam load "$prefix/share/mavros/launch/px4_config.yaml" "$ns"
rosparam set "$ns/plugin_whitelist" '[sys_status, sys_time, local_position, vision_pose_estimate]'
rosparam set "$ns/fcu_url" 'udp://127.0.0.1:14540@127.0.0.1:14557'
rosparam set "$ns/gcs_url" ''
"$prefix/lib/mavros/mavros_node" __ns:=/delivery_sim __name:=mavros >mavros.log 2>&1 &
sleep 2
python3 -B "$here/stationary.py" graph_before
"$ws/devel/lib/lidar_to_mavros/lidar_to_mavros" __ns:=/delivery_sim __name:=bridge /Odometry:=/delivery_sim/lio/odom >bridge.log 2>&1 &
/opt/ros/noetic/lib/rosbag/record -O ground.bag /clock /gazebo/model_states /delivery_sim/{mavros/state,mavros/vision_pose/pose,mavros/local_position/odom,lio/odom} >bag.log 2>&1 &
rec=$!
world=assembled.world
if [[ ${5-} == --imutrace || ${5-} == --imutrace-pair || ${5-} == --imutrace-native ]]; then
    GRID_TRACE_PRODUCER=0
    if [[ ${5-} == --imutrace-pair || ${5-} == --imutrace-native ]]; then GRID_TRACE_PRODUCER=1; fi
    GRID_TRACE_PRODUCER="$GRID_TRACE_PRODUCER" python3 -B "$here/imu_timing.py" "$px" >imutrace_compile.log 2>&1
    export GAZEBO_PLUGIN_PATH="$PWD/trace_plugin:$GAZEBO_PLUGIN_PATH"
fi
if [[ ${5-} == --waittrace ]]; then
    g++ -std=c++17 -O0 -shared -fPIC "$here/empty_mark.cpp" -o libempty_mark.so $(pkg-config --cflags --libs gazebo) >waittrace_compile.log 2>&1
    world=waittrace.world
    python3 -B - <<'PYXML'
from pathlib import Path
a=Path('assembled.world').read_bytes()
end=b'</world>'
assert a.count(end)==1
mark=b'<plugin name="trace_only" filename="libempty_mark.so"/>'
Path('waittrace.world').write_bytes(a.replace(end,mark+end))
PYXML
    sha256sum "$here"/{empty_mark.cpp,wait_trace.py} libempty_mark.so "$world" > waittrace.sha256
    export GAZEBO_PLUGIN_PATH="$PWD:$GAZEBO_PLUGIN_PATH" EMPTY_TEST_ONLY=isolated
fi
if [[ ${5-} == --imutrace-native ]]; then
    sha256sum "$here/imu_native.gdb" /lib/x86_64-linux-gnu/libgazebo_transport.so.11 >> sources.sha256
    ulimit -c 0
    TOY_GZ_TRACE="$PWD/native.csv" gdb -q -nx -batch -return-child-result -x "$here/imu_native.gdb" --args \
        "$(command -v gzserver)" --seed 42 --verbose -s libgazebo_ros_api_plugin.so "$world" >gazebo.log 2>&1 &
    debugger=$!
    for j in {1..100}; do
        [[ -s native.inferior ]] && break
        kill -0 "$debugger" || exit 4
        sleep .1
    done
    read -r gzpid < native.inferior
    [[ $gzpid =~ ^[0-9]+$ && $(awk '/^PPid:/ {print $2}' "/proc/$gzpid/status") == "$debugger" ]]
    [[ $(basename "$(readlink -f "/proc/$gzpid/exe")") == gzserver* ]]
elif [[ ${5-} == --transport-compare ]]; then
    LD_LIBRARY_PATH="$libdir:$LD_LIBRARY_PATH" gzserver --seed 42 --verbose -s libgazebo_ros_api_plugin.so "$world" >gazebo.log 2>&1 &
    gzpid=$!
    for j in {1..60}; do
        if grep -Fq " $library" "/proc/$gzpid/maps" 2>/dev/null; then break; fi
        kill -0 "$gzpid" || exit 4
        sleep .1
    done
    grep -F " $library" "/proc/$gzpid/maps" > transport.maps
    ! grep -F ' /usr/lib/x86_64-linux-gnu/libgazebo_transport' "/proc/$gzpid/maps"
    ! grep -F ' /lib/x86_64-linux-gnu/libgazebo_transport' "/proc/$gzpid/maps"
else
    gzserver --seed 42 --verbose -s libgazebo_ros_api_plugin.so "$world" >gazebo.log 2>&1 &
    gzpid=$!
fi
if [[ ${5-} == --imutrace || ${5-} == --imutrace-pair || ${5-} == --imutrace-native ]]; then
    for j in {1..50}; do
        if grep -Fq "$PWD/trace_plugin/libgazebo_mavlink_interface.so" "/proc/$gzpid/maps"; then break; fi
        sleep .1
    done
    grep -F "$PWD/trace_plugin/libgazebo_mavlink_interface.so" "/proc/$gzpid/maps" > imutrace_maps.log
    if [[ ${5-} == --imutrace-pair || ${5-} == --imutrace-native ]]; then
        grep -F "$PWD/trace_plugin/libgazebo_imu_plugin.so" "/proc/$gzpid/maps" >> imutrace_maps.log
    fi
fi
(cd sitl && exec "$build/bin/px4" -d "$PWD/etc") >px4.log 2>&1 &
pid=$!
timeout 20 python3 -B -c 'import rospy; rospy.init_node("settle"); rospy.sleep(2.)'
if [[ ${5-} == --transport-compare ]]; then
    timeout 5 python3 -B "$here/transport_stop.py" start "$ws" "$pid" "$rec" >shutdown.log 2>&1
fi
python3 -B ray_grid.py >ray.log 2>&1 &
python3 -B "$here/../sensors/timed.py" /delivery_sim/sensors/raw/cloud:=/delivery_sim/sensors/ray_grid >timed.log 2>&1 &
roslaunch "$PWD/lio.launch" >lio.log 2>&1 &
rc=0
if [[ $4 == --stationary-45 ]]; then
    if [[ ${5-} == --perf || ${5-} == --transport-compare ]]; then
        timeout -k 2 150 python3 -B "$here/perf_watch.py" --observe "$ws" --wall-s 145 >perf.log 2>&1 &
        sampler=$!
    fi
    if [[ ${5-} == --waittrace ]]; then
        python3 -B "$here/wait_trace.py" "$gzpid" "$pid" >waittrace.log 2>&1 &
        tracer=$!
        # Entire measurement period bounded; no flight requests or timing parameter change.
        timeout 40 python3 -B "$here/duration45.py" >duration.log 2>&1 || rc=1
        trace_rc=0
        wait "$tracer" || trace_rc=$?
        echo "waittrace_exit=$trace_rc" > waittrace_exit.log
        [[ $trace_rc == 0 ]] || rc=1
    elif [[ ${5-} == --imutrace || ${5-} == --imutrace-pair || ${5-} == --imutrace-native ]]; then
        timeout 40 python3 -B "$here/duration45.py" >duration.log 2>&1 || rc=1
    else
        timeout 150 python3 -B "$here/duration45.py" >duration.log 2>&1 || rc=1
    fi
    if [[ ${5-} == --perf || ${5-} == --transport-compare ]]; then
        touch sample_end
    fi
else
    sleep 15
fi
python3 -B "$here/stationary.py" graph_after || rc=1
(cd sitl; for topic in vehicle_status estimator_status_flags estimator_aid_src_ev_hgt estimator_aid_src_ev_pos vehicle_visual_odometry; do
    timeout 3 "$build/bin/px4-listener" "$topic" >"../$topic.log" 2>&1 || true
done)
if [[ ${5-} == --transport-compare ]]; then
    # The PX4 shutdown client cannot receive a reply after the daemon exits.
    # Keep recording through PX4 exit. Only reap a child after pidfd reports exit.
    for role in px4 rosbag; do
        child=$pid
        if [[ $role == rosbag ]]; then child=$rec; fi
        stop_rc=0 wait_rc=0
        timeout 5 python3 -B "$here/transport_stop.py" "$role" "$ws" "$pid" "$rec" >>shutdown.log 2>&1 || stop_rc=$?
        printf '%s_stop_exit=%s\n' "$role" "$stop_rc" >> recorder_exit.log
        if (( stop_rc != 0 )); then exit "$stop_rc"; fi
        wait "$child" || wait_rc=$?
        printf '%s_exit=%s\n' "$role" "$wait_rc" >> recorder_exit.log
        python3 -B -c 'import sys,time; print(sys.argv[1]+"_wait_observed_ns="+str(time.monotonic_ns()))' "$role" >> recorder_exit.log
        [[ $wait_rc == 0 ]] || rc=1
    done
    grep -Fxq 'PX4 Exiting...' px4.log || rc=1
    grep -Fxq 'Exiting NOW.' px4.log || rc=1
else
    kill -INT "$rec"
    wait "$rec" || rc=1
    (cd sitl; timeout 5 "$build/bin/px4-shutdown") >shutdown.log 2>&1 || rc=1
    wait "$pid" || rc=1
fi
if [[ ${5-} == --imutrace-native ]]; then
    kill -TERM "$gzpid" 2>/dev/null || :
    for j in {1..30}; do
        kill -0 "$debugger" 2>/dev/null || break
        sleep .1
    done
    if kill -0 "$debugger" 2>/dev/null; then kill -TERM "$debugger" 2>/dev/null || :; fi
fi
if [[ ${5-} == --perf || ${5-} == --transport-compare ]]; then
    sample_rc=0
    wait "$sampler" || sample_rc=$?
    echo "sampler_exit=$sample_rc" > perf_exit.log
    [[ $sample_rc == 0 ]] || rc=1
fi
sha256sum -c sources.sha256 > unchanged.log
if [[ ${5-} == --transport-compare ]]; then
    sha256sum -c transport.sha256 > transport.verified
fi
PYTHONPATH="$3/.local/lib/python3.8/site-packages:$PYTHONPATH" python3 -B "$here/stationary.py" offline || rc=1
if [[ ${5-} == --transport-compare ]]; then
    PYTHONPATH="$3/.local/lib/python3.8/site-packages:$PYTHONPATH" python3 -B "$here/transport_stop.py" endpoints || rc=1
fi
exit "$rc"
