"""Generate or observe a static, transport-isolated delivery model sensor bench."""
import argparse
import json
import math
from pathlib import Path
import statistics
import time
import xml.etree.ElementTree as ET

from assemble import assemble


NS = '/delivery_model_smoke/'


def world(camera):
    model = assemble(camera).find('model')
    original_gps = []
    for parent in model.iter():
        for child in list(parent):
            if child.tag == 'plugin' and parent.tag != 'sensor':
                parent.remove(child)
            if child.tag == 'sensor' and child.get('type') == 'gps':
                original_gps.append((parent, child))
    for parent, sensor in original_gps:
        parent.remove(sensor)
    plugins = list(model.iter('plugin'))
    libs = {'libgazebo_ros_block_laser.so', 'libgazebo_ros_imu_sensor.so'}
    if camera:
        libs.add('libgazebo_ros_camera.so')
    if {p.get('filename') for p in plugins} != libs or len(plugins) != len(libs):
        raise ValueError('refusing unexpected plugin on static bench')
    for p in plugins:
        p.find('robotNamespace').text = NS.rstrip('/')
    for tag in ('static', 'pose'):
        element = model.find(tag)
        if element is not None:
            model.remove(element)
    model.insert(0, ET.Element('static'))
    model[0].text = 'true'
    model.insert(1, ET.Element('pose'))
    model[1].text = '0 0 1 0 0 0'
    root = ET.fromstring('''<sdf version="1.6"><world name="delivery_model_smoke">
      <gravity>0 0 -9.81</gravity>
      <scene><ambient>1 1 1 1</ambient></scene>
      <physics name="smoke" type="ode"><max_step_size>0.001</max_step_size>
      <real_time_update_rate>1000</real_time_update_rate></physics>
    </world></sdf>''')
    w = root.find('world')
    w.append(model)
    for name, pose, size, rgba in [
        ('floor', '0 0 -0.1', '12 12 0.2', '.3 .3 .3 1'),
        ('wall', '3.1 0 1', '0.2 4 2', '.8 .8 .8 1'),
        ('red_tile', '0.2 0.2 0.01', '0.2 0.2 0.02', '1 0 0 1'),
    ]:
        w.append(ET.fromstring(f'''<model name="{name}"><static>true</static>
          <pose>{pose} 0 0 0</pose><link name="link">
          <collision name="collision"><geometry><box><size>{size}</size></box></geometry></collision>
          <visual name="visual"><geometry><box><size>{size}</size></box></geometry>
          <material><ambient>{rgba}</ambient></material></visual></link></model>'''))
    print(ET.tostring(root, encoding='unicode'))


def check(camera):
    import rospy
    from sensor_msgs.msg import CameraInfo, Image, Imu, PointCloud, PointCloud2
    from sensor_msgs.point_cloud2 import read_points
    rospy.init_node('delivery_model_smoke_check')
    specs = {'raw/cloud': (PointCloud, 'lidar_link', 10),
             'raw/imu': (Imu, 'imu_link', 200),
             'points': (PointCloud2, 'lidar_link', 10),
             'imu': (Imu, 'imu_link', 200)}
    if camera:
        specs.update({'camera/image_raw': (Image, 'camera_optical_frame', 10),
                      'camera/camera_info': (CameraInfo, 'camera_optical_frame', 10)})
    messages = {key: [] for key in specs}
    subs = [rospy.Subscriber(NS+key, cls, messages[key].append, queue_size=200)
            for key, (cls, _, _) in specs.items()]
    end = time.monotonic() + 28
    def stamp(msg):
        return msg.header.stamp.to_nsec()
    while time.monotonic() < end:
        time.sleep(.08)
        if all(len(ms) >= 8 and stamp(ms[-1])-stamp(ms[0]) >= 2500000000
               for ms in messages.values()):
            break
    for sub in subs:
        sub.unregister()
    summary = {}
    errors = []
    stamp_sets = {}
    for k, (cls, frame, hz) in specs.items():
        ms = list(messages[k])
        stamps = [stamp(m) for m in ms if stamp(m) > 0]
        stamp_sets[k] = set(stamps)
        intervals = [t-s for s,t in zip(stamps, stamps[1:])]
        good = bool(intervals) and all(i > 0 for i in intervals)
        rate = 1e9*(len(stamps)-1)/(stamps[-1]-stamps[0]) if len(stamps) > 1 else 0
        summary[k] = dict(type=cls._type, frames=sorted({m.header.frame_id for m in ms}),
                          positive_samples=len(stamps), observed_hz=rate,
                          strict_monotonic=good, duplicates=intervals.count(0),
                          min_dt_ms=min(intervals)*1e-6 if intervals else None,
                          median_dt_ms=statistics.median(intervals)*1e-6 if intervals else None)
        if not ms or not all(m.header.frame_id == frame for m in ms):
            errors.append(k+': no messages or wrong frame')
        elif (not intervals or stamps[-1]-stamps[0] < 2e9 or
              (not good and (not k.startswith('raw/') or min(intervals)<0)) or
              not .80*hz <= rate <= 1.20*hz):
            errors.append(k+': rate, time span or monotonicity')
    for k, src in [('points','raw/cloud'), ('imu','raw/imu')]:
        available = stamp_sets[src]
        n = len(available & stamp_sets[k])
        summary[k]['provenance_matches'] = n
        if n < 8:
            errors.append(k+': source stamp match')
    if messages['imu']:
        im = messages['imu'][-1]
        a, w = im.linear_acceleration, im.angular_velocity
        summary['imu']['last_acceleration'] = [a.x,a.y,a.z]
        summary['imu']['last_angular_velocity'] = [w.x,w.y,w.z]
        if (im.orientation_covariance[0] != -1 or
                math.hypot(a.x,a.y,a.z-9.81) > .12 or math.hypot(w.x,w.y,w.z) > .01):
            errors.append('imu: wrong stationary acceleration, rate or orientation masking')
    if messages['points']:
        pc = messages['points'][-1]
        pts = list(read_points(pc))
        summary['points']['last_points'] = len(pts)
        wall = sum(abs(x-3) < .10 and abs(y)<2.1 and abs(z+0.101)<1.1 for x,y,z in pts)
        floor = sum(abs(z+1.101)<.07 and max(abs(x),abs(y))<6.05 for x,y,z in pts)
        summary['points'].update(wall_returns=wall,floor_returns=floor)
        if wall<8 or floor<8 or not all(.1<math.hypot(*p)<19.99 for p in pts):
            errors.append('points: invalid ranges or missing known surfaces')
    if camera:
        im = {stamp(x):x for x in messages['camera/image_raw']}
        ci = {stamp(x):x for x in messages['camera/camera_info']}
        common = im.keys() & ci.keys()
        summary['camera_synced_count'] = len(common)
        if not common or len(common)<8:
            errors.append('camera: missing same-stamp pairs')
        for t in common:
            a,b=im[t],ci[t]
            if ((a.width,a.height,b.width,b.height)!=(320,240,320,240)
                or a.encoding!='rgb8' or len(a.data)!=a.step*a.height
                or abs(b.K[0]-160/math.tan(.6))>1 or abs(b.K[4]-b.K[0])>.01):
                errors.append('camera: invalid image/calibration')
                break
    summary['ros_sim_time_s'] = rospy.get_time()
    summary['errors'] = errors
    Path('sensor_result.json').write_text(json.dumps(summary,indent=2,allow_nan=False)+'\n')
    print(json.dumps(summary,indent=2,allow_nan=False))
    if errors:
        raise SystemExit(1)


if __name__ == '__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('action',choices=('world','check'))
    p.add_argument('--camera',action='store_true')
    args=p.parse_args()
    globals()[args.action](args.camera)
