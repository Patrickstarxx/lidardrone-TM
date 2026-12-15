"""Prepare only: passive delivery geometry on C's unit inertial bench."""
import json
from pathlib import Path
import subprocess
import sys
from xml.etree import ElementTree as ET

from assemble import HERE, assemble, one

C = HERE.parent / 'sensors'


def build():
    source = one(assemble(), "model[@name='delivery_quad']")
    mount = one(source, "link[@name='lidar_mount']")
    base = one(source, "link[@name='base_link']")
    if ([float(x) for x in base.findtext('pose').split()] != [0]*6
            or [float(x) for x in mount.findtext('pose').split()] != [0, 0, .101, 0, 0, 0]
            or len(source.findall('.//collision')) != len(base.findall('collision'))
            or len(base.findall('collision')) != 15):
        raise ValueError('delivery geometry changed')
    root = ET.fromstring(subprocess.check_output([sys.executable, '-B', str(C/'motion_world.py')]))
    model = one(root, "world/model[@name='sled']")
    model.set('name', 'delivery_quad')
    model.find('pose').text = '0 0 1 0 0 0'
    link = one(model, "link[@name='base_link']")
    # Explicit isotropic bench inertia. No airframe dynamics or actuator loads.
    link.find('inertial').append(ET.fromstring(
        '<inertia><ixx>1</ixx><iyy>1</iyy><izz>1</izz></inertia>'))
    for shape in base.findall('collision'):
        link.append(shape)
    for sensor in link.findall('sensor'):
        template = one(mount, "sensor[@type='%s']" % sensor.get('type'))
        if template.find('pose') is not None or ET.tostring(one(sensor, 'plugin')) != ET.tostring(one(template, 'plugin')):
            raise ValueError('sensor pose or plugin mismatch')
        ET.SubElement(sensor, 'pose').text = mount.findtext('pose')
    if (sorted(p.get('filename') for p in root.iter('plugin')) != [
            'libgazebo_ros_block_laser.so', 'libgazebo_ros_imu_sensor.so', 'libgazebo_ros_p3d.so']
            or len(root.findall('.//sensor')) != 2 or root.find('.//include') is not None):
        raise ValueError('unexpected plugins or sensors')
    ET.ElementTree(root).write('motion.world')


def derive(filename, changes):
    """Use C unchanged on disk; fail if any patched anchor is stale or ambiguous."""
    text = (C/filename).read_text()
    for before, after, count in changes:
        if text.count(before) != count:
            raise ValueError((filename, before, text.count(before)))
        text = text.replace(before, after)
    if filename.endswith('.py'):
        compile(text, filename, 'exec')
    Path(filename).write_text(text)


def prepare():
    if list(Path.cwd().iterdir()):
        raise ValueError('use only an empty evidence directory')
    build()
    # Same motion windows and thresholds as C. Scale fixture loads to unit inertia.
    derive('record.py', [('iris::base_link', 'delivery_quad::base_link', 1),
                         ('from iris_fixture import pulses', 'from bench import pulses', 1),
                         ("['iris']", "['delivery']", 1)])
    Path('bench.py').write_text('''from iris_fixture import pulses as stock

def pulses():
    for ms, linear, angular in stock():
        yield ms, [x / 1.5 for x in linear], [0., angular[1] / .03, angular[2] / .055]
''')
    derive('iris_score.py', [('1.02', '1.101', 1), ("@name='iris'", "@name='delivery_quad'", 1),
                             ('[0, 0, .02]', '[0, 0, .101]', 1),
                             ('[.05, 0, .30]', '[0, 0, .101]', 1)])
    derive('score.py', [
        ("require(stamps[ODOM] == stamps[CLOUD]", """for key, nominal in [(RAW, 20), (IMU, 200), (RAW_IMU, 200), (SCAN, 10), (ODOM, 10)]:
        times = stamps[key]
        hz = (len(times)-1)*1e9/(times[-1]-times[0])
        require(.97*nominal <= hz <= 1.03*nominal, ('rate', key, hz))
    require(stamps[ODOM] == stamps[CLOUD]""", 1)])
    for filename in ('adapter.py', 'timed.py', 'mid360.py', 'fastlio.launch', 'iris_fixture.py', 'iris_limits.json'):
        derive(filename, [])
    launch = ET.parse(C/'fastlio.launch')
    for name in ('imu_link', 'lidar_link'):
        ET.SubElement(launch.getroot(), 'node', pkg='tf2_ros', type='static_transform_publisher',
                      name='bench_'+name, args='0 0 0.101 0 0 0 1 base_link '+name, required='true')
    launch.write('delivery.launch')
    Path('result.json').write_text(json.dumps({'pass': False, 'error': 'incomplete'}))


if __name__ == '__main__':
    prepare()
