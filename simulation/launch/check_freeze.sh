#!/usr/bin/env bash
set -eo pipefail
self=$(realpath "$0")
here=$(dirname "$self")
if [[ $# == 0 ]]; then
  base=${XDG_STATE_HOME:-$HOME/.local/state}/lidardrone
  mkdir -p "$base"
  run=$(mktemp -d "$base/freeze.XXXXXXXX")
  echo "$run"
  exec timeout -k 2 25 unshare --mount --propagation private --user --map-root-user --net --pid --fork --mount-proc --kill-child bash "$self" --inside "$run"
fi
[[ $1 == --inside && $$ == 1 && $(ip -o link show | wc -l) == 1 ]]
ip link set lo up
cd "$2"
unset DISPLAY ROS_HOSTNAME ROS_NAMESPACE ROS_PACKAGE_PATH PYTHONPATH LD_LIBRARY_PATH CMAKE_PREFIX_PATH GAZEBO_MODEL_PATH GAZEBO_PLUGIN_PATH
source /opt/ros/noetic/setup.bash
source /usr/share/gazebo/setup.sh
export ROS_IP=127.0.0.1 ROS_MASTER_URI=http://127.0.0.1:11311 ROS_HOME="$PWD/ros"
export GAZEBO_IP=127.0.0.1 GAZEBO_MASTER_URI=http://127.0.0.1:11345 GAZEBO_MODEL_DATABASE_URI=''
cat >probe.world <<'WORLD'
<sdf version="1.6"><world name="probe"><physics type="ode" name="test"><max_step_size>0.004</max_step_size><real_time_update_rate>250</real_time_update_rate></physics>
<model name="probe"><pose>0 0 100 0 0 0</pose><link name="sphere"><collision name="ball"><geometry><sphere><radius>0.1</radius></sphere></geometry></collision></link></model></world></sdf>
WORLD
roscore >ros.log 2>&1 &
for i in {1..20}; do if rosparam list >/dev/null 2>&1; then break; fi; sleep .2; done
rosparam set /use_sim_time true
/opt/ros/noetic/lib/rosbag/record -O freeze.bag /clock /gazebo/model_states >bag.log 2>&1 &
recorder=$!
sleep .5
gzserver -s libgazebo_ros_api_plugin.so probe.world >gz.log 2>&1 &
export GZ_PID=$! GZ_EXE="$(command -v gzserver)"
python3 -B "$here/../adapters/freeze.py"
[[ $(awk '{print $3}' /proc/$GZ_PID/stat) == T ]]
kill -INT "$recorder"
wait "$recorder"
python3 -B - <<'CHECK'
import json
import rosbag
with rosbag.Bag('freeze.bag') as b:
    clocks=[m.clock.to_sec() for _,m,_ in b.read_messages(topics=['/clock'])]
    states=[m.pose[m.name.index('probe')].position.z for _,m,_ in b.read_messages(topics=['/gazebo/model_states']) if 'probe' in m.name]
trigger=json.load(open('freeze.json'))['trigger_sim_s']
print('bag',len(clocks),len(states),clocks[-1]-trigger)
if not states or abs(clocks[-1]-trigger)>.05:
    raise SystemExit(1)
CHECK
kill -KILL "$GZ_PID"
wait "$GZ_PID" || [[ $? == 137 ]]
echo 'private gzserver terminated' >termination.log
