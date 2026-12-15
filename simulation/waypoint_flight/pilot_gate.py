"""Check by default. The sole optional actions are one mode request and one normal arm."""
import json
import math
import os
from pathlib import Path
import sys
import threading
import time
import traceback

import rospy
from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import PositionTarget, State
from mavros_msgs.srv import SetMode, CommandBool
from msg.msg import NAV_WYPT_MODE
from nav_msgs.msg import Odometry
from quadrotor_msgs.msg import PositionCommand
from rosgraph_msgs.msg import Log
from sensor_msgs.msg import PointCloud2
from traj_utils.msg import Bspline

from guard import NS, MAV, NAV, TRACK, EGO, TRAJ, RAW, TRUTH
from guard import dump, graph, isolate, listener, native, require

STATE = MAV+'state'
GOAL = NS+'goal'
MODE = NS+'nav_mode'
PLAN = NS+'planned'
SPLINE = NS+'ego/planning/bspline'
MAP = NS+'ego/grid_map/occupancy_inflate'
ODOM = MAV+'local_position/odom'
POSE = MAV+'local_position/pose'
STREAMS = {STATE:(State, NS+'mavros'), RAW:(PositionTarget, TRACK),
           GOAL:(PoseStamped, NAV), MODE:(NAV_WYPT_MODE, NAV),
           SPLINE:(Bspline, EGO), PLAN:(PositionCommand, TRAJ),
           TRUTH:(ModelStates, '/gazebo'), ODOM:(Odometry, NS+'mavros'),
           POSE:(PoseStamped, NS+'mavros'), NS+'lio/odom':(Odometry, '/sensor_lio'),
           NS+'lio/cloud':(PointCloud2, '/sensor_lio'),
           MAP:(PointCloud2, EGO),
           MAV+'vision_pose/pose':(PoseStamped, NS+'bridge'), '/rosout':(Log, None)}


def xyz(v):
    return [v.x, v.y, v.z]


def standby_window(samples, now):
    times = [t for t, ok in samples if t >= now-2.0 and ok]
    if not times:
        return None
    gap = max([b-a for a, b in zip(times, times[1:])] + [now-times[-1]])
    if times[-1]-times[0] <= 1 or gap >= .5:
        return None
    return dict(count=len(times), first_s=times[0], last_s=times[-1], max_gap_s=gap)


class Monitor:
    def __init__(self, action):
        self.action = action
        self.route = json.loads(Path('waypoints.json').read_text())[:-1]
        self.result = dict(action=action, events=[], online_ok=False, stage='readiness')
        self.lock = threading.RLock()
        self.latest = {}
        self.standby = []
        self.error = ''
        self.armed_requested = False
        self.entered = False
        self.armed = False
        self.sent = []
        self.hits = []
        self.takeoff_done = False
        self.nplans = 0
        self.subs = [rospy.Subscriber(k, typ, self.receive, callback_args=k,
                     queue_size=500 if k == '/rosout' else 20, buff_size=2097152)
                     for k, (typ, _) in STREAMS.items()]

    def log(self, name, **fields):
        with self.lock:
            event = dict(event=name, sim_s=rospy.get_time(), **fields)
            self.result['events'].append(event)
            print(json.dumps(event, ensure_ascii=False, allow_nan=False), flush=True)
            with open('events.jsonl', 'a') as f:
                print(json.dumps(event, ensure_ascii=False, allow_nan=False), file=f)

    def receive(self, msg, topic):
        caller = msg._connection_header['callerid']
        with self.lock:
            try:
                owner = STREAMS[topic][1]
                if owner:
                    require(caller == owner, 'unexpected publisher ' + topic + ': ' + caller)
                now = rospy.get_time()
                if topic == '/rosout':
                    if caller != NAV or msg.name != NAV:
                        return
                    m = msg.msg.strip()
                    if m in ('TAKEOFF DONE!', 'wypt_reached', 'frame_id:invalid', 'No more valid waypoints',
                             'LANDING', 'RVIZ') or m.startswith('sent_num='):
                        self.log('controller', text=m, stamp_s=msg.header.stamp.to_sec())
                    if m == 'TAKEOFF DONE!':
                        self.takeoff_done = True
                    if m == 'wypt_reached':
                        self.hits.append(msg.header.stamp.to_sec())
                    require(m not in ('LANDING', 'RVIZ', 'No more valid waypoints'), 'unexpected ' + m)
                    return
                if topic == STATE:
                    prev = self.latest.get(topic)
                    if not prev or (prev[1].connected, prev[1].mode, prev[1].armed) != (msg.connected, msg.mode, msg.armed):
                        self.log('state', connected=msg.connected, armed=msg.armed, mode=msg.mode)
                    if msg.connected and msg.mode == 'OFFBOARD':
                        self.entered = True
                    if self.entered:
                        require(msg.connected and msg.mode == 'OFFBOARD', 'left OFFBOARD or disconnected')
                    require(not msg.armed or self.armed_requested, 'unrequested arm')
                    require(not self.armed or msg.armed, 'unexpected disarm')
                    self.armed |= msg.armed
                elif topic == RAW and not self.armed_requested:
                    ok = (msg.coordinate_frame == PositionTarget.FRAME_LOCAL_NED
                          and msg.type_mask == 0b101111000111 and xyz(msg.velocity) == [0., 0., 0.]
                          and msg.yaw == 0.)
                    require(ok, 'not the original zero-velocity standby signal')
                    self.standby.append((now, ok))
                elif topic == TRUTH:
                    require(msg.name.count('delivery_quad') == 1, 'wrong Gazebo vehicle')
                    require(all(map(math.isfinite, xyz(msg.pose[msg.name.index('delivery_quad')].position))),
                            'invalid Gazebo data')
                elif topic in (MAP, NS+'lio/cloud') and msg.width * msg.height == 0:
                    return
                elif topic == MODE:
                    if topic not in self.latest or self.latest[topic][1].nav_mode != msg.nav_mode:
                        self.log('nav_mode', value=msg.nav_mode)
                    require(self.armed_requested and msg.nav_mode in (msg.TAKEOFF, msg.TRAJ_TRACK),
                            'unexpected dispatch mode')
                elif topic == GOAL:
                    i = len(self.sent)
                    require(self.armed_requested and i < len(self.route), 'extra or premature goal')
                    pos = self.route[i]['pose']['position']
                    require(xyz(msg.pose.position) == [pos[k] for k in 'xyz'] and msg.header.frame_id == 'map',
                            'goal order or content changed')
                    self.sent.append(msg.header.stamp.to_sec())
                    self.log('goal', index=i+1, xyz=xyz(msg.pose.position), stamp_s=self.sent[-1])
                elif topic == SPLINE:
                    self.log('bspline', traj_id=msg.traj_id, start_s=msg.start_time.to_sec())
                elif topic == PLAN:
                    self.nplans += 1
                self.latest[topic] = now, msg
            except Exception as e:
                self.error = self.error or str(e)

    def guard(self):
        require(not self.error, self.error)
        require(not rospy.is_shutdown(), 'ROS is shutting down')

    def inputs_ready(self, offboard=False):
        with self.lock:
            self.guard()
            now = rospy.get_time()
            for name in (STATE, RAW, POSE, ODOM, TRUTH, NS+'lio/odom', NS+'lio/cloud',
                         MAP, MAV+'vision_pose/pose'):
                if name not in self.latest or now-self.latest[name][0] > (2.5 if name == STATE else 1.5):
                    return 'waiting for ' + name
            state = self.latest[STATE][1]
            if not state.connected or state.armed or (state.mode == 'OFFBOARD') != offboard:
                return 'unexpected FCU state'
            if not standby_window(self.standby, now):
                return 'waiting for continuous standby setpoints'
            return ''

    def wait_standby_heartbeat(self, deadline):
        # Avoid requesting the mode just as the previous mode's heartbeat is
        # recorded. Keep the full graph, FCU and standby checks after this wait.
        with self.lock:
            previous = self.latest[STATE][1]
        while time.monotonic() < deadline:
            with self.lock:
                self.guard()
                received, state = self.latest[STATE]
                if state is not previous:
                    require(state.connected and not state.armed and not self.entered,
                            'unexpected state before OFFBOARD request')
                    self.log('standby_heartbeat', received_s=received, mode=state.mode, armed=state.armed)
                    return
            time.sleep(.01)
        raise RuntimeError('timeout waiting for MAVROS standby heartbeat')

    def wait_ready(self):
        deadline = time.monotonic()+104
        last = None
        while time.monotonic() < deadline:
            why = self.inputs_ready()
            if not why:
                problems, status = native('waiting')
                why = ', '.join(problems)
                if not problems:
                    if self.action == '--script-start' and Path('live/gui.enabled').is_file():
                        self.wait_standby_heartbeat(deadline)
                    graph('ready', self.action)
                    problems, status = native('ready')
                    why = ', '.join(problems) or self.inputs_ready()
                    if not why:
                        self.log('ready', stream=standby_window(self.standby, rospy.get_time()),
                                 nav_state=status['nav_state'], arming_state=status['arming_state'],
                                 initial_preflight=status['pre_flight_checks_pass'])
                        return
            if why != last:
                self.log('waiting', reason=why)
                last = why
            time.sleep(.55)
        raise RuntimeError('readiness timeout: ' + str(last))

    def start(self):
        require(self.action == '--script-start', 'start not requested')
        self.result['stage'] = 'mode'
        isolate(self.action, True)
        require(not self.inputs_ready() and not self.entered, 'not ready for mode')
        self.log('mode_request', mode='OFFBOARD')
        sent = rospy.ServiceProxy(MAV+'set_mode', SetMode)(0, 'OFFBOARD').mode_sent
        self.log('mode_response', mode_sent=sent)
        require(sent, 'mode request not sent')
        deadline = time.monotonic()+9
        problems = ['MAVROS has not observed OFFBOARD']
        while time.monotonic() < deadline:
            self.guard()
            if self.entered and not self.inputs_ready(True):
                problems, status = native('offboard', True)
                if not problems:
                    break
            time.sleep(.12)
        require(not problems, 'OFFBOARD not admitted: ' + ', '.join(problems))
        self.result['stage'] = 'arm'
        graph('prearm', self.action)
        problems, status = native('prearm', True)
        require(not problems, 'prearm: ' + ', '.join(problems))
        self.nav_since = status['nav_state_timestamp']
        self.log('offboard_confirmed', px4_us=int(status['timestamp']), entry_us=int(self.nav_since),
                 preflight=status['pre_flight_checks_pass'], armed=False)
        isolate(self.action, True)
        with self.lock:
            require(not self.inputs_ready(True) and not self.armed, 'input changed before normal arm')
            self.armed_requested = True
            self.log('arm_request', value=True)
        response = rospy.ServiceProxy(MAV+'cmd/arming', CommandBool)(True)
        self.log('arm_response', success=response.success, result=response.result)
        require(response.success and response.result == 0, 'normal arm rejected: ' + str(response.result))
        deadline = time.monotonic()+6
        while time.monotonic() < deadline and not self.armed:
            self.guard()
            time.sleep(.03)
        self.guard()
        require(self.armed, 'no arm confirmation')
        self.check_airborne_mode('armed')
        self.log('armed_confirmed')

    def check_airborne_mode(self, label):
        status = listener('vehicle_status', label)
        require(status.get('nav_state') == '14' and status.get('nav_state_user_intention') == '14'
                and status.get('nav_state_timestamp') == self.nav_since and status.get('failsafe') == 'False'
                and status.get('arming_state') == '2', 'PX4 lost continuous armed OFFBOARD')
        return int(status['timestamp'])

    def observe(self):
        self.result['stage'] = 'takeoff'
        start = rospy.get_time()
        # Allow the full mission to finish its last native spline. This only
        # bounds observation and does not change the vehicle's failsafes.
        full = len(self.route) == 7
        sim_limit = 180 if full else 80
        wall_limit = 320 if full else 138
        # Large park bags can exhaust wall time before the same 180 s of /clock.
        window = Path('park-wall-seconds.txt')
        if window.exists():
            require(full and Path('park-profile.txt').is_file() and
                    window.read_text().strip() == '600', 'unexpected park observation window')
            wall_limit = 600
        deadline = time.monotonic() + wall_limit
        self.log('observation_window', waypoints=len(self.route), sim_limit_s=sim_limit,
                 wall_limit_s=wall_limit)
        next_status = 0.
        while time.monotonic() < deadline and rospy.get_time()-start < sim_limit:
            self.guard()
            now = rospy.get_time()
            if now >= next_status:
                self.check_airborne_mode('flying')
                next_status = now + .7
            if self.takeoff_done:
                self.result['stage'] = 'dispatch'
            if self.sent:
                self.result['stage'] = 'planning' if SPLINE not in self.latest else 'tracking'
                if self.nplans:
                    self.result['stage'] = 'arrival'
            if len(self.hits) == len(self.route) and len(self.sent) == len(self.route):
                # The event ends the task. Allow a native status sample to cover it
                # in the ULog. There is no dwell or speed requirement.
                endpoint = self.hits[-1]
                self.log('controller_endpoint', stamp_s=endpoint)
                until = time.monotonic()+4.
                while time.monotonic() < until:
                    self.guard()
                    if self.check_airborne_mode('endpoint') >= endpoint*1e6:
                        break
                    time.sleep(.09)
                graph('end', self.action)
                self.guard()
                require(self.takeoff_done and self.nplans and len(self.hits) == len(self.route),
                        'missing original takeoff, plans or arrivals')
                return
            time.sleep(.02)
        raise RuntimeError('timeout at ' + self.result['stage'] + ', dispatched=' + str(len(self.sent))
                           + ', reached=' + str(len(self.hits)) + ', position commands=' + str(self.nplans))

    def run(self):
        try:
            self.wait_ready()
            if self.action == '--script-start':
                self.start()
                self.observe()
            self.guard()
            self.result['online_ok'] = True
            self.result['stage'] = 'endpoint' if self.armed else 'disarmed_check'
        except Exception as exc:
            self.result['reason'] = str(exc)
            traceback.print_exc()
            for topic in ('vehicle_status', 'vehicle_command_ack', 'failsafe_flags', 'health_report'):
                try:
                    listener(topic, 'failure')
                except Exception:
                    pass
        finally:
            with self.lock:
                self.result.update(sent_s=self.sent, reached_s=self.hits, commands=self.nplans)
                dump('online.json', self.result)
                print('Online:', self.result['stage'], self.result.get('reason', 'ok'))
        return 0 if self.result['online_ok'] else 1


if __name__ == '__main__':
    require(sys.argv[1:] in (['--check'], ['--script-start']), 'use run.sh')
    isolate(sys.argv[1])
    rospy.init_node('waypoint_audit')
    sys.exit(Monitor(sys.argv[1]).run())
