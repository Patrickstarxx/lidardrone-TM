"""Wall-bounded smoke test for fixture.py, including source stamp provenance."""
import math
import sys
import time
from collections import deque

import rospy
from sensor_msgs.msg import CameraInfo, Image, Imu, PointCloud, PointCloud2, PointField
from sensor_msgs.point_cloud2 import read_points

from adapter import NS

camera = '--camera' in sys.argv
types = {'raw/cloud': PointCloud, 'raw/imu': Imu, 'points': PointCloud2, 'imu': Imu}
if camera:
    types.update({'camera/image_raw': Image, 'camera/camera_info': CameraInfo})
rospy.init_node('delivery_sensor_check')
samples = {k: deque(maxlen=100 if 'imu' in k else 8) for k in types}
subs = [rospy.Subscriber(NS + k, t, samples[k].append) for k, t in types.items()]


def stamps(key):
    return [m.header.stamp.to_nsec() for m in data[key]]


deadline = time.monotonic() + 25
while time.monotonic() < deadline:
    time.sleep(.1)
    data = {k: list(q) for k, q in samples.items()}
    now = rospy.Time.now().to_sec()
    if now > 0 and all(len(q) >= 4 for q in data.values()):
        if all(abs(now - q[-1].header.stamp.to_sec()) < .4 for q in data.values()):
            if all(set(stamps(k)[-3:-1]) <= set(stamps('raw/' + source))
                   for k, source in [('points', 'cloud'), ('imu', 'imu')]):
                break
else:
    sys.exit(f'Timeout clock={now}, counts={[(k, len(q)) for k, q in data.items()]}, '
             f'publishers={rospy.get_published_topics(NS)}')

for key, messages in data.items():
    times = stamps(key)
    if not key.startswith('raw/'):
        assert times[0] > 0 and all(b > a for a, b in zip(times, times[1:])), (key, times)
    frame = ('camera_optical_frame' if key.startswith('camera/') else
             'imu_link' if 'imu' in key else 'lidar_link')
    assert all(m.header.frame_id == frame for m in messages), (key, messages[-1].header)
    print(key, frame, len(times), 'samples', (times[-1]-times[0])*1e-9, 's')

for m in data['imu']:
    assert m.orientation_covariance[0] == -1
    a, w = m.linear_acceleration, m.angular_velocity
    assert math.hypot(a.x, a.y, a.z - 9.81) < .1 and math.hypot(w.x, w.y, w.z) < .01, m

for m in data['points']:
    assert [(f.name, f.offset, f.datatype, f.count) for f in m.fields] == [
        (name, i*4, PointField.FLOAT32, 1) for i, name in enumerate('xyz')]
    assert m.height == 1 and m.width > 20 and len(m.data) == m.row_step == m.width*12
    points = list(read_points(m))
    assert all(.1 < math.hypot(*p) < 19.99 for p in points)
    assert any(math.hypot(x-3, y, z) < .08 for x, y, z in points), min(points, key=lambda p: math.hypot(p[0]-3, *p[1:]))
    assert any(abs(z+1) < .1 for x, y, z in points), min(p[2] for p in points)
    hits = sum((abs(x - 3) < .1 and abs(y) < 2.1 and abs(z) < 1.1)
               or (abs(z + 1) < .1 and max(abs(x), abs(y)) < 6.1)
               for x, y, z in points)
    assert hits > .95 * len(points), (hits, len(points))
print('wall and floor returns, points:', len(points), 'stationary acceleration:', a.z)

if camera:
    images = {m.header.stamp.to_nsec(): m for m in data['camera/image_raw']}
    infos = {m.header.stamp.to_nsec(): m for m in data['camera/camera_info']}
    common = images.keys() & infos.keys()
    assert len(common) >= 2
    for stamp in common:
        img, info = images[stamp], infos[stamp]
        assert (img.width, img.height) == (info.width, info.height) == (320, 240)
        assert img.encoding == 'rgb8' and len(img.data) == img.step * 240
        assert abs(info.K[0] - 160 / math.tan(.6)) < 1 and info.K[4] == info.K[0]
        offset = 72 * img.step + 112 * 3
        r, g, b = img.data[offset:offset+3]
        assert r > max(g, b) + 50, (r, g, b)
print('PASS at simulation time', now)
