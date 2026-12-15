"""Assemble the existing wide delivery_quad fixture and a private ROS 1 launch input."""
from copy import deepcopy
from pathlib import Path
import difflib
import hashlib
import json
import os
import shutil
import subprocess
import sys
import tempfile
from xml.etree import ElementTree as ET

import yaml
from height_profile import read_profile

HERE = Path(__file__).resolve().parent
SIM = HERE.parent
REPO = SIM.parent
PROFILE = '19991_gazebo-classic_delivery_quad'
sys.path.insert(0, str(SIM / 'models'))
from assemble import assemble, one
from motion import build as sensor_template


def require(ok, label):
    if not ok:
        raise RuntimeError(label)


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def checked_file(path, expected):
    require(digest(path) == expected, 'baseline changed: ' + str(path))


def private_scene(build):
    # Keep the no-GNSS fixture with the moving MID-360 scan profile. Do not build
    # its modified controller, install its grid route or use the passive rig.
    profile = HERE / PROFILE
    checked_file(profile, '303b2605f43214bdcb68b47751bd622c933a907b630e2f536d5d437db2c1e0a2')
    checked_file(SIM/'models/delivery_quad/model.sdf',
                 '550cf27599d514a91647103966b90311a380c906faa0681c6d6765123eb5c50c')
    with tempfile.TemporaryDirectory(dir='.') as tmp:
        subprocess.run([sys.executable, '-B', str(SIM/'adapters/prepare_scene.py'),
                        'indoor', 'offline', 'wide'], cwd=tmp, check=True)
        tree = ET.parse(Path(tmp)/'source.world')
        scene = json.loads((Path(tmp)/'scene.json').read_text())
        # This field describes the old delivery task and must not feed the flight.
        scene.pop('goal_xyz_m')
        Path('scene.json').write_text(json.dumps(scene, indent=2))
        planner = ET.parse(Path(tmp)/'planner.launch')
        for remap in planner.iter('remap'):
            to = remap.get('to')
            remap.set('to', {'truth': 'lio/odom', 'obstacle': 'lio/cloud'}.get(to, to))
        require([n.get('type') for n in planner.iter('node')] ==
                ['ego_planner_node', 'traj_server'], 'planner launch node inventory')
        if int(Path('route-count.txt').read_text()) == 7:
            # Match the single max_vel launch argument in advanced_param_exp.xml.
            # A rapid height change at the third corner needs more tracking time.
            params = one(planner.getroot(), ".//node[@type='ego_planner_node']/rosparam")
            cfg = yaml.safe_load(params.text)
            for section, key in [('manager', 'max_vel'), ('optimization', 'max_vel'),
                                 ('bspline', 'limit_vel')]:
                require(cfg[section][key] == 0.85, 'unexpected original EGO speed')
                cfg[section][key] = 0.25
            params.text = yaml.safe_dump(cfg)
        planner.write('planner.launch', encoding='utf-8')
        cwd = Path.cwd()
        try:
            os.chdir(tmp)
            sensor_template()
            sensors = ET.parse('motion.world')
        finally:
            os.chdir(cwd)

    world = one(tree.getroot(), 'world')
    require(not world.findall('.//include') and not world.findall('.//plugin'), 'scene plugins')
    model = one(assemble(), 'model')
    mav = one(model, "plugin[@filename='libgazebo_mavlink_interface.so']")
    for key, expected in dict(serialEnabled='false', hil_mode='false',
                              send_vision_estimation='0', send_odometry='1',
                              qgc_addr='127.0.0.1', sdk_addr='127.0.0.1').items():
        require(one(mav, key).text == expected, 'MAVLink ' + key)
    one(mav, 'send_odometry').text = '0'
    require(len(model.findall("plugin[@filename='libgazebo_motor_model.so']")) == 4, 'motors')
    ET.SubElement(model, 'pose').text = '0 0 0.2 0 0 0'
    mount = one(model, "link[@name='lidar_mount']")
    for kind in ('ray', 'imu'):
        sensor = one(sensors.getroot(), "world/model/link/sensor[@type='%s']" % kind)
        require(sensor.findtext('pose') == mount.findtext('pose'), 'sensor mount')
        sensor.remove(one(sensor, 'pose'))
        mount.remove(one(mount, "sensor[@type='%s']" % kind))
        mount.append(sensor)
    world.append(model)
    tree.write('assembled.world')
    checked_file(Path('assembled.world'),
                 'a7dce2bf38fc0183605e391599875e836e1aaf78a960ad30187db567756a033f')
    if int(Path('route-count.txt').read_text()) == 7:
        # 5 physics updates per 250 Hz SITL step. An odd ratio avoids
        # always sampling the same phase of the resting contact oscillation.
        # Recheck the assembled world after just the two clock changes.
        one(world, 'physics/max_step_size').text = '0.0008'
        one(world, 'physics/real_time_update_rate').text = '1250.0'
        tree.write('assembled.world')
        checked_file(Path('assembled.world'),
                     '3877ec0dd024a8d0799675847280e087a6af083b2956c5ee0337187ecea3e3ac')
    ray = (SIM/'adapters/ray_grid.py').read_text()
    Path('ray_grid.py').write_text(ray.replace("model[@name='iris']/link[@name='base_link']",
                                             "model[@name='delivery_quad']/link[@name='lidar_mount']"))
    checked_file(Path('ray_grid.py'),
                 '7715369236230d1ea79a8bc7362c6b86806c0844e1c7474e965e2bc81feccef0')
    launch = ET.parse(SIM/'sensors/fastlio.launch')
    group = ET.Element('group')
    for tf in ('tf', 'tf_static'):
        ET.SubElement(group, 'remap', {'from': '/' + tf, 'to': '/delivery_sim/lio/' + tf})
    for node in list(launch.getroot()):
        launch.getroot().remove(node)
        group.append(node)
    for frame in ('lidar_link', 'imu_link'):
        ET.SubElement(group, 'node', pkg='tf2_ros', type='static_transform_publisher',
                      name='mount_' + frame, args='0 0 0.101 0 0 0 1 base_link ' + frame)
    launch.getroot().append(group)
    launch.write('lio.launch')
    checked_file(Path('lio.launch'),
                 'ddef97f70fb2f02956269c15d37c151a461a9299fb47f88dfb6caa50cc0eefa8')

    etc = Path('sitl/etc')
    shutil.copytree(build/'etc', etc)
    shutil.copyfile(profile, etc/'init.d-posix/airframes'/PROFILE)
    rc = etc/'init.d-posix/rcS'
    before = rc.read_text()
    height = read_profile(Path.cwd())
    rc.write_text(height.private_rc(before))
    checked_file(rc, height.rc_sha256)
    diff('startup.diff', before, rc.read_text())


def diff(path, before, after):
    Path(path).write_text(''.join(difflib.unified_diff(before.splitlines(True),
                          after.splitlines(True), 'original', 'private')))


def route(ws):
    # The original has one hard-coded /waypoints block and no <arg>.
    # Expose only that block, leaving the original offb_NAV element intact.
    src = REPO/'src/controller/launch/wypts_ctrl.launch'
    native = src.read_text()
    require(native == (ws/'src/controller/launch/wypts_ctrl.launch').read_text(), 'launch drift')
    root = ET.fromstring(native)
    require([n.get('type') for n in root.iter('node')] == ['offb_NAV'], 'dispatcher inventory')
    original = yaml.safe_load(one(root, "rosparam[@param='/waypoints']").text)
    require(original == yaml.safe_load(Path('native-params.yaml').read_text())['/waypoints'],
            'unexpected native roslaunch parameters')
    count = int(Path('route-count.txt').read_text())
    require(count in (2, 7) and len(original) == 7, 'unexpected native route length')
    goals = deepcopy(original[:count])
    if count == 7:
        # XML-RPC distinguishes int from double. The original C++ getter
        # casts to double and the final Y in the native YAML is integer 0.
        y = goals[-1]['pose']['position']['y']
        require(type(y) in (float, int) and y == 0, 'unexpected final Y')
        goals[-1]['pose']['position']['y'] = float(y)
    require(goals == original[:count] and all(g['header']['frame_id'] == 'map' and
            all(type(v) is float for part in g['pose'].values() for v in part.values())
            for g in goals), 'native waypoint content or types changed')
    # Reuse the existing non-navigable end marker. The original getter lacks
    # a return on exhaustion. The marker must never be a navigation goal.
    stop = yaml.safe_load(ET.parse(SIM/'launch/original.launch').find('rosparam').text)[-1]
    require(stop['header']['frame_id'] == 'invalid', 'missing existing end marker')
    if count == 7:
        # offb_NAV also calls goalReached() on the unpublished marker.
        # Its original XYZ equals waypoint 7, so leave its pose at ground level.
        stop['pose']['position'] = dict(x=0.0, y=0.0, z=0.0)
    Path('waypoints.json').write_text(json.dumps(goals + [stop], separators=(',', ':')) + '\n')
    Path('wypts_ctrl.original.launch').write_text(native)
    start = native.index('<rosparam param="/waypoints">')
    end = native.index('</rosparam>', start) + len('</rosparam>')
    arg = ('<arg name="waypoints"/>\n  <rosparam param="/waypoints" '
           'subst_value="true">$(arg waypoints)</rosparam>')
    adapted = native[:start] + arg + native[end:]
    Path('wypts_ctrl.launch').write_text(adapted)
    diff('waypoints.diff', native, adapted)


if __name__ == '__main__':
    require(os.getppid() == 1 and sys.argv[1:] == ['--private'], 'run via run.sh')
    private_scene(Path(os.environ['PX_BUILD']))
    route(Path(os.environ['EGO_WS']))
    if Path('park-profile.txt').exists():
        import park_scene
        park_scene.install()
