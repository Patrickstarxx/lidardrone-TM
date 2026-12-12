"""Build a passive stock-geometry Iris rig. No PX4 plugins or model includes."""
import math
from pathlib import Path
import subprocess
import sys
from xml.etree import ElementTree as ET


def numbers(node):
    return tuple(map(float, node.text.split()))


def build(iris):
    original = ET.parse(iris).find("model[@name='iris']")
    base = original.find("link[@name='base_link']")
    imu = original.find("link[@name='/imu_link']")
    if (numbers(base.find('pose')) != (0,)*6 or numbers(base.find('inertial/pose')) != (0,)*6
            or numbers(imu.find('pose')) != (0, 0, .02, 0, 0, 0)
            or numbers(base.find('collision/geometry/box/size')) != (.47, .47, .11)):
        raise ValueError('unexpected stock Iris geometry')
    root = ET.fromstring(subprocess.check_output(
        [sys.executable, '-B', str(Path(__file__).with_name('motion_world.py'))]))
    model = root.find("world/model[@name='sled']")
    model.set('name', 'iris')
    model.find('pose').text = '0 0 1 0 0 0'
    link = model.find('link')
    link.remove(link.find('inertial'))
    link.append(base.find('inertial'))
    # Fold rotor shapes into the base at their stock zero-angle poses.
    for part in [base] + [original.find(f"link[@name='rotor_{i}']") for i in range(4)]:
        pose = numbers(part.find('pose'))
        if any(pose[3:]):
            raise ValueError('unexpected stock link rotation')
        for shape in part.findall('collision') + part.findall('visual'):
            local = shape.find('pose')
            if local is None:
                local = ET.SubElement(shape, 'pose')
                local.text = '0 0 0 0 0 0'
            local.text = ' '.join(str(a+b) for a, b in zip(pose, numbers(local)))
            for uri in shape.findall('.//mesh/uri'):
                if not uri.text.startswith('model://iris/meshes/'):
                    raise ValueError(uri.text)
                mesh = (iris.parent/'meshes'/Path(uri.text).name).resolve(strict=True)
                uri.text = mesh.as_uri()
            link.append(shape)
    ET.SubElement(link.find("sensor[@type='imu']"), 'pose').text = imu.find('pose').text
    ET.SubElement(link.find("sensor[@type='ray']"), 'pose').text = '.05 0 .30 0 0 0'
    plugins = sorted(p.get('filename') for p in root.iter('plugin'))
    if (plugins != ['libgazebo_ros_block_laser.so', 'libgazebo_ros_imu_sensor.so',
                    'libgazebo_ros_p3d.so'] or root.find('.//include') is not None
            or len(link.findall('collision')) != 5):
        raise ValueError('unexpected fixture contents')
    return ET.tostring(root, encoding='unicode')


def pulses():
    # Half-sine positive and negative lobes. Midpoint quadrature, one ODE
    # step between scheduled intervals to avoid overlap at inclusive ends.
    for start, span, force, torque in [
            (3, 1, (1.85, .65, 1.30), (0, .006, 0)),
            (4, 1, (1.85, .65, 1.30), (0, -.006, 0)),
            (5, 3.5, (0, 0, 0), (0, 0, .017))]:
        for i in range(round(span*20)):
            gain = math.sin(2*math.pi*(i+.5)*.05/span)
            translation = math.sin(math.pi*(start-3+(i+.5)*.05))
            yield (start*1000 + i*50, [translation*x for x in force], [gain*x for x in torque])


if __name__ == '__main__':
    print(build(Path(sys.argv[1])))
