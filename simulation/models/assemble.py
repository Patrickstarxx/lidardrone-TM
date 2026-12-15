#!/usr/bin/env python3
"""Emit an opt-in sensor-equipped delivery_quad SDF; never launch Gazebo."""
import argparse
from pathlib import Path
import xml.etree.ElementTree as ET


HERE = Path(__file__).resolve().parent
SOURCE = HERE / 'delivery_quad' / 'model.sdf'
TEMPLATE = HERE.parent / 'sensors' / 'sensors.xml'
KINDS = {
    'ray': ('lidar_mount', 'libgazebo_ros_block_laser.so', 'lidar_link'),
    'imu': ('lidar_mount', 'libgazebo_ros_imu_sensor.so', 'imu_link'),
    'camera': ('camera_mount', 'libgazebo_ros_camera.so', 'camera_optical_frame'),
}


def one(element, path):
    matches = element.findall(path)
    if len(matches) != 1:
        raise ValueError('expected one ' + path)
    return matches[0]


def assemble(camera=False):
    root = ET.parse(SOURCE).getroot()
    model = one(root, "model[@name='delivery_quad']")
    fcu = one(model, "plugin[@filename='libgazebo_imu_plugin.so']")
    if fcu.findtext('linkName') != 'imu_link':
        raise ValueError('unexpected FCU IMU link')
    if one(model, "plugin[@filename='libgazebo_mavlink_interface.so']").findtext(
            'serialEnabled') not in ('0', 'false'):
        raise ValueError('expected a simulation-only source model')
    for name in ('lidar_mount', 'camera_mount'):
        joint = one(model, f"joint[@name='{name}_joint']")
        if (joint.get('type') != 'fixed' or joint.findtext('parent') != 'base_link'
                or joint.findtext('child') != name
                or one(model, f"link[@name='{name}']").findall('sensor')):
            raise ValueError('unexpected mount: ' + name)
    template = ET.parse(TEMPLATE).getroot()
    for kind, (link_name, library, frame) in KINDS.items():
        if kind == 'camera' and not camera:
            continue
        sensor = one(template, f"sensor[@type='{kind}']")
        plugin = one(sensor, 'plugin')
        if plugin.get('filename') != library or plugin.findtext('frameName') != frame:
            raise ValueError('C sensor interface changed: ' + kind)
        one(model, f"link[@name='{link_name}']").append(sensor)
    return root


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--emit-sdf', action='store_true', required=True)
    p.add_argument('--camera', action='store_true', help='include C downward camera')
    a = p.parse_args()
    print(ET.tostring(assemble(a.camera), encoding='unicode'))


if __name__ == '__main__':
    main()
