"""Compare sensor geometry on stationary replicas of the actual flight SDF."""
from copy import deepcopy
import csv
import hashlib
import json
import math
from pathlib import Path
import sys
import time
from xml.etree import ElementTree as ET

import numpy as np

LEGACY_CASES = ('baseline', 'without_bracket_box', 'mid360_limits', 'bracket_mesh',
         'tilt_05urad', 'tilt_20urad', 'tilt_05urad_no_bracket')
LEGACY_HASH = 'fc2fe07793f316e8ffcd0159ae3b3e39e3a981fc08c915945a70f2aaec27c382'


MID360_HASH = 'a7dce2bf38fc0183605e391599875e836e1aaf78a960ad30187db567756a033f'


MID360_SUBSTEP_HASH = '3877ec0dd024a8d0799675847280e087a6af083b2956c5ee0337187ecea3e3ac'


def cases():
    digest = hashlib.sha256(Path('flight.world').read_bytes()).hexdigest()
    if digest in (MID360_HASH, MID360_SUBSTEP_HASH):
        # Both copies retain the recorded mount and all collision primitives.
        return ('mid360_limits', 'legacy_limits')
    if digest == LEGACY_HASH:
        return LEGACY_CASES
    raise ValueError('expected the recorded delivery_quad indoor fixture')


def build():
    variants = cases()
    source = ET.parse('flight.world').find('world')
    model = source.find("model[@name='delivery_quad']")
    root = ET.fromstring('<sdf version="1.6"><world name="bracket_probe"/></sdf>')
    w = root.find('world')
    w.append(deepcopy(source.find('physics')))
    for i, name in enumerate(variants):
        # 50 m separation exceeds twice the nominal ray range. Flight poses never change.
        x = 50*i
        copy = ET.SubElement(w, 'model', name=name)
        ET.SubElement(copy, 'static').text = 'true'
        ET.SubElement(copy, 'pose').text = f'{x} 0 2 0 0 0'
        for kind, key in [('link','base_link'),('link','lidar_mount'),('link','camera_mount'),
                          ('joint','lidar_mount_joint'),('joint','camera_mount_joint')]:
            copy.append(deepcopy(model.find(f"{kind}[@name='{key}']")))
        base = copy.find("link[@name='base_link']")
        mount = copy.find("link[@name='lidar_mount']")
        mount.remove(mount.find("sensor[@type='imu']"))
        ray = mount.find("sensor[@type='ray']")
        plugin = ray.find('plugin')
        plugin.set('name', 'probe_'+name)
        plugin.find('robotNamespace').text = '/probe/' + name
        box = base.find("collision[@name='d435_mount']")
        if name.startswith('tilt_'):
            # Independent numerical control: tilt the complete stationary fixture
            # and give the fixed sensor a known sub-microradian pitch difference.
            copy.find('pose').text = f'{x} 0 2 0 0.025 0'
            pitch = 2e-6 if name == 'tilt_20urad' else 5e-7
            mount.find('pose').text = f'0 0 0.101 0 {pitch} 0'
        if name in ('without_bracket_box', 'tilt_05urad_no_bracket'):
            # Retain the visual apparatus exactly as in the flight world.
            base.remove(box)
        elif name == 'legacy_limits' or (name == 'mid360_limits' and variants == LEGACY_CASES):
            limits = (-25, 25) if name == 'legacy_limits' else (-7, 52)
            for tag, deg in zip(('min', 'max'), limits):
                ray.find(f'ray/scan/vertical/{tag}_angle').text = str(math.radians(deg))
        elif name == 'bracket_mesh':
            visual = base.find("visual[@name='D435_mount']")
            box.find('pose').text = visual.findtext('pose')
            box.remove(box.find('geometry'))
            box.append(deepcopy(visual.find('geometry')))
        if variants != LEGACY_CASES:
            actual = [ET.tostring(x) for x in base.findall('collision')]
            original = model.find("link[@name='base_link']")
            if (actual != [ET.tostring(x) for x in original.findall('collision')]
                    or mount.findtext('pose') != model.findtext("link[@name='lidar_mount']/pose")):
                raise ValueError('static comparison changed the mount or collision geometry')
        # Separate floors give all sensors known distant returns.
        w.append(ET.fromstring(f"""<model name="floor_{i}"><static>true</static>
            <pose>{x} 0 -0.1 0 0 0</pose><link name="plate">
            <collision name="surface"><geometry><box><size>42 42 0.2</size></box>
            </geometry></collision></link></model>"""))
    plugins = [p.get('filename') for p in root.iter('plugin')]
    if plugins != ['libgazebo_ros_block_laser.so']*len(variants) or root.find('.//include') is not None:
        raise ValueError('unexpected plugin in static probe')
    ET.ElementTree(root).write('probe.world')


def observe():
    import rospy
    import rosbag
    from sensor_msgs.msg import PointCloud
    rospy.init_node('static_lidar_probe')
    variants = cases()
    streams = {key: [] for key in variants}
    frames = 20
    def store(cloud, key):
        if len(streams[key]) < frames:
            streams[key].append(cloud)
    def topic(key):
        return f'/probe/{key}/raw/cloud'
    subscribers = [rospy.Subscriber(topic(key), PointCloud, store, callback_args=key,
                                   queue_size=20, buff_size=1048576) for key in variants]
    deadline = time.monotonic()+35
    while min(map(len, streams.values())) < frames:
        if time.monotonic() > deadline:
            raise RuntimeError({key: len(msgs) for key, msgs in streams.items()})
        time.sleep(.1)
    for s in subscribers:
        s.unregister()
    summary = {}
    with rosbag.Bag('probe.bag','w') as bag, open('series.csv','w') as f:
        out = csv.writer(f)
        out.writerow(['case','stamp_s','rays','nearest_m','rays_under_0.25m','indices'])
        for key, msgs in streams.items():
            indices, minima = [], []
            for msg in msgs:
                bag.write(topic(key), msg, t=msg.header.stamp)
                xyz = np.array([(p.x,p.y,p.z) for p in msg.points])
                ranges = np.linalg.norm(xyz, axis=1)
                if len(ranges) != 5940 or not np.isfinite(ranges).all():
                    raise ValueError('invalid raw scan')
                near = np.flatnonzero(ranges < .25).tolist()
                indices.append(near)
                minima.append(float(ranges.min()))
                out.writerow([key, msg.header.stamp.to_sec(), len(ranges), ranges.min(),
                              len(near), ' '.join(map(str, near))])
            summary[key] = dict(frames=len(msgs), rays_per_frame=5940, min_range_m=min(minima),
                                near_counts=sorted(set(map(len, indices))),
                                indices_first_frame=indices[0], same_indices=all(v==indices[0] for v in indices))
    Path('probe.json').write_text(json.dumps(summary, indent=2)+'\n')
    print(json.dumps(summary))


if __name__ == '__main__':
    {'build':build, 'observe':observe}[sys.argv[1]]()
