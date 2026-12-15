"""Read-only identity, ROS graph and PX4 checks for the isolated waypoint run."""
import json
import os
from pathlib import Path
import re
import socket
import subprocess
from urllib.parse import urlparse
import xmlrpc.client

import rosgraph
import rospy
from height_profile import read_profile

NS = '/delivery_sim/'
MAV = NS + 'mavros/'
NAV = NS + 'offb_NAV'
TRACK = NS + 'cxr_egoctrl_v1'
EGO = NS + 'ego'
TRAJ = NS + 'trajectory'
RAW = MAV + 'setpoint_raw/local'
TRUTH = '/gazebo/model_states'
LO = '127.0.0.1'


def require(ok, why):
    if not ok:
        raise RuntimeError(why)


def dump(filename, data):
    Path(filename).write_text(json.dumps(data, indent=2, allow_nan=False, ensure_ascii=False) + '\n')


def owns(pid, table, port, remote=False):
    """Correlate a kernel socket with the designated process, also for unconnected UDP."""
    fds = Path('/proc', str(pid), 'fd')
    inodes = set()
    for fd in fds.iterdir():
        try:
            inodes.add(os.readlink(fd))
        except FileNotFoundError:
            pass
    for row in Path('/proc/net', table).read_text().splitlines()[1:]:
        fields = row.split()
        addr, num = fields[2 if remote else 1].split(':')
        if (int(num, 16) == port and addr in ('0100007F', '00000000')
                and 'socket:[' + fields[9] + ']' in inodes):
            return True
    return False


def isolate(action, connected=False):
    here = Path(__file__).resolve().parent
    argv = Path('/proc/1/cmdline').read_bytes().rstrip(b'\0').decode().split('\0')
    require(action in ('--check', '--script-start') and
            argv[1:] == [str(here/'run.sh'), '--inside', str(Path.cwd()), action],
            'private run.sh action mismatch')
    require(os.getuid() == 0 and Path('/proc/self/uid_map').read_text().split()[-1] == '1'
            and socket.if_nameindex() == [(1, 'lo')], 'private user and loopback required')
    private = [os.readlink('/proc/self/ns/' + k) for k in ('net', 'pid', 'mnt', 'user')]
    require(private == Path('private.ns').read_text().splitlines()
            and set(private).isdisjoint(Path('parent.ns').read_text().splitlines()), 'namespace mismatch')
    require(not any(Path('/dev').glob('tty?*')) and not Path('/dev/serial').exists()
            and not Path('/dev/bus').exists(), 'physical device visible')
    require(os.environ.get('ROS_MASTER_URI') == 'http://127.0.0.1:11311'
            and os.environ.get('ROS_IP') == LO and os.environ.get('PX4_SIM_HOST_ADDR') == LO
            and os.environ.get('GAZEBO_MASTER_URI') == 'http://127.0.0.1:11345'
            and os.environ.get('PX4_SIM_MODEL') == 'gazebo-classic_delivery_quad'
            and os.environ.get('PX4_SYS_AUTOSTART') == '19991', 'transport or model')
    pids = {}
    for key, expected in [('SITL', Path(os.environ['PX_BUILD'])/'bin/px4'),
                          ('MAVROS', Path(os.environ['OVERLAY'])/'opt/ros/noetic/lib/mavros/mavros_node'),
                          ('GZ', Path('/usr/bin/gzserver')),
                          ('BAG', Path('/opt/ros/noetic/lib/rosbag/record'))]:
        pid = int(os.environ[key + '_PID'])
        proc = Path('/proc', str(pid))
        require(pid > 1 and (proc/'exe').resolve() == expected.resolve() and
                (proc/'stat').read_text().split()[3] == '1' and
                (proc/'cwd').resolve() == (Path.cwd()/'sitl' if key == 'SITL' else Path.cwd()),
                key + ' process is not this run’s direct child')
        pids[key] = pid
    if connected:
        require(owns(pids['MAVROS'], 'udp', 14540) and owns(pids['SITL'], 'udp', 14580)
                and owns(pids['GZ'], 'tcp', 4560) and owns(pids['SITL'], 'tcp', 4560, True),
                'SITL/MAVROS/Gazebo socket ownership')
        require(rospy.get_param('/use_sim_time') and
                rospy.get_param(MAV + 'fcu_url') == 'udp://127.0.0.1:14540@127.0.0.1:14580'
                and not rospy.get_param(MAV + 'gcs_url'), 'FCU endpoint')
        require(rospy.get_param('/waypoints') == json.loads(Path('waypoints.json').read_text()),
                'waypoint parameter changed')
    return pids


def graph(label, action):
    pids = isolate(action, True)
    master = rosgraph.Master('/waypoint_audit')
    pubs, subs, services = map(dict, master.getSystemState())
    snapshot = dict(pids=pids, sim_s=rospy.get_time(), publishers=pubs, subscribers=subs, services=services)
    dump('graph-' + label + '.json', snapshot)
    links = {
        TRUTH: ('/gazebo', []), '/clock': ('/gazebo', []),
        NS+'sensors/timed': ('/timed_sensors', ['/sensor_lio']),
        NS+'sensors/imu': ('/timed_sensors', ['/sensor_lio']),
        NS+'lio/odom': ('/sensor_lio', [EGO, NS+'bridge']),
        NS+'lio/cloud': ('/sensor_lio', [EGO]),
        NS+'ego/grid_map/occupancy_inflate': (EGO, ['/waypoint_audit']),
        MAV+'vision_pose/pose': (NS+'bridge', [NS+'mavros']),
        MAV+'local_position/pose': (NS+'mavros', [NAV]),
        MAV+'local_position/odom': (NS+'mavros', [TRACK]),
        MAV+'state': (NS+'mavros', [NAV, TRACK]),
        NS+'goal': (NAV, [EGO]), NS+'nav_mode': (NAV, [TRACK]),
        NS+'ego/planning/bspline': (EGO, [TRAJ]),
        NS+'planned': (TRAJ, [TRACK]), RAW: (TRACK, [NS+'mavros'])
    }
    for topic, (owner, consumers) in links.items():
        require(pubs.get(topic) == [owner] and set(consumers).issubset(subs.get(topic, [])),
                'ROS link ' + topic)
    if Path('park-profile.txt').exists() and label in ('ready', 'prearm'):
        from gazebo_msgs.msg import ModelStates
        scene = json.loads(Path('scene.json').read_text())
        models = rospy.wait_for_message(TRUTH, ModelStates, timeout=4)
        dump('park-' + label + '.json', dict(sim_s=rospy.get_time(), names=models.name))
        require(scene['name'] == 'industrial_park' and
                sorted(models.name) == sorted(scene['static_instances'] + ['delivery_quad']),
                'loaded Gazebo model inventory differs from industrial park')
    require(not pubs.get(NS+'planner/cloud') and not subs.get(NS+'planner/cloud') and
            all('/planner_self_filter' not in nodes for table in (pubs, subs, services)
                for nodes in table.values()), 'EGO requires direct FAST-LIO point clouds')
    for topic in (TRUTH, '/gazebo/link_states'):
        require(not set(subs.get(topic, [])) & {EGO, NAV, TRACK, TRAJ, '/sensor_lio',
                NS+'bridge', NS+'mavros', '/planner_self_filter'}, 'truth entered control chain')
    for topic in ('/move_base_simple/goal', NS+'move_base_simple/goal', '/aruco_relative_position',
                  '/aruco_detection/markers', '/delivery/robot_arrived', NS+'mavlink/to',
                  '/gazebo/set_model_state', '/gazebo/set_link_state', MAV+'setpoint_raw/attitude',
                  MAV+'setpoint_raw/global'):
        require(not pubs.get(topic), 'unexpected input ' + topic)
    require(rospy.get_param(NS+'ego/fsm/flight_type') == 4
            and rospy.get_param(NS+'ego/fsm/waypoint_num') == 0, 'EGO target source')
    snapshot['ego_speed'] = {k: rospy.get_param(NS+'ego/'+k)
                             for k in ('manager/max_vel', 'optimization/max_vel', 'bspline/limit_vel')}
    expected_speed = 0.25 if int(Path('route-count.txt').read_text()) == 7 else 0.85
    require(set(snapshot['ego_speed'].values()) == {expected_speed}, 'EGO launch speed mismatch')
    for srv in (MAV+'set_mode', MAV+'cmd/arming'):
        require(services.get(srv) == [NS+'mavros'] and urlparse(master.lookupService(srv)).hostname == LO,
                'service ownership ' + srv)
    lib = Path(os.environ['EGO_WS'])/'devel/lib'
    executables = {NAV: lib/'controller/offb_NAV', TRACK: lib/'controller/cxr_egoctrl_v1',
                   EGO: lib/'ego_planner/ego_planner_node', TRAJ: lib/'ego_planner/traj_server',
                   '/sensor_lio': lib/'fast_lio/fastlio_mapping',
                   NS+'bridge': lib/'lidar_to_mavros/lidar_to_mavros',
                   NS+'mavros': Path(os.environ['MAVROS_EXE']), '/gazebo': Path(os.environ['GZ_EXE'])}
    for node, exe in executables.items():
        uri = master.lookupNode(node)
        require(urlparse(uri).hostname == LO, 'remote node ' + node)
        code, _, pid = xmlrpc.client.ServerProxy(uri).getPid('/waypoint_audit')
        require(code == 1 and Path('/proc', str(pid), 'exe').resolve() == exe.resolve(),
                'node binary ' + node)
        if node in (NS+'mavros', '/gazebo'):
            require(pid == pids['GZ' if node == '/gazebo' else 'MAVROS'], 'PID changed')
        pids[node] = pid
    dump('graph-' + label + '.json', snapshot)
    Path('sockets-' + label + '.log').write_text(subprocess.check_output(
        ['ss', '-auntp'], text=True, timeout=3))


def listener(topic, label):
    command = str(Path(os.environ['PX_BUILD'])/'bin/px4-listener')
    result = subprocess.run([command, topic], cwd='sitl', text=True, stdout=subprocess.PIPE,
                            stderr=subprocess.STDOUT, timeout=2)
    folder = Path('uorb')/label
    folder.mkdir(parents=True, exist_ok=True)
    (folder/(topic + '.txt')).write_text(result.stdout)
    primary = result.stdout.split('Instance 1:')[0]
    return dict(re.findall(r'^\s*(\w+):\s*(\S+)', primary, re.M))


def native(label, before_arm=False):
    profile = read_profile(Path.cwd())
    if profile.baro and label in ('ready', 'prearm'):
        # Query the private PX4 instance, without the MAVROS parameter plugin.
        cmd = str(Path(os.environ['PX_BUILD'])/'bin/px4-param')
        observed = {}
        for key in profile.parameters:
            value = subprocess.check_output([cmd, 'show', '-q', key], cwd='sitl',
                                            timeout=2, text=True)
            observed[key] = int(value.strip())
        dump('height-' + label + '.json', observed)
        require(observed == profile.parameters, 'unexpected PX4 height configuration')
    topics = ('estimator_selector_status', 'estimator_status_flags', 'estimator_aid_src_ev_pos',
              *profile.required_height_aids, 'vehicle_local_position', 'vehicle_land_detected',
              'offboard_control_mode', 'failsafe_flags', 'vehicle_control_mode', 'vehicle_status')
    data = {topic: listener(topic, label) for topic in topics}
    def test(topic, **values):
        return [topic + '.' + key for key, value in values.items()
                if data[topic].get(key) != str(value)]
    problems = (test('estimator_selector_status', primary_instance=0)
                + test('estimator_status_flags', cs_ev_pos=True, cs_ev_hgt=profile.ev_height, cs_yaw_align=True,
                       cs_gps=False, cs_gps_hgt=False, cs_gps_yaw=False)
                + test('estimator_aid_src_ev_pos', fused=True)
                + test('vehicle_local_position', xy_valid=True, z_valid=True, v_xy_valid=True, v_z_valid=True)
                + test('vehicle_land_detected', landed=True)
                + test('offboard_control_mode', velocity=True, position=False)
                + test('failsafe_flags', offboard_control_signal_lost=False, local_velocity_invalid=False,
                       attitude_invalid=False, angular_velocity_invalid=False)
                + test('vehicle_status', system_id=1, component_id=1, arming_state=1, failsafe=False))
    if profile.baro:
        problems += test('estimator_status_flags', cs_baro_hgt=True)
    for aid in profile.required_height_aids:
        problems += test(aid, fused=True)
    now = rospy.get_time()
    for topic in ('offboard_control_mode', 'vehicle_status', 'vehicle_local_position',
                  'estimator_aid_src_ev_pos', *profile.required_height_aids):
        if not -.1 < now - int(data[topic].get('timestamp', '0'))/1e6 < 1.:
            problems.append('stale ' + topic)
    if before_arm:
        problems += test('vehicle_status', nav_state=14, nav_state_user_intention=14, pre_flight_checks_pass=True)
        problems += test('vehicle_control_mode', flag_control_offboard_enabled=True, flag_armed=False)
    return problems, data['vehicle_status']
