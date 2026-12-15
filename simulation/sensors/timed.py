"""Two exposures per scan. Each sector uses its own native sensor stamp."""
import math
import rospy
from sensor_msgs.msg import Imu, PointCloud, PointCloud2, PointField
from sensor_msgs.point_cloud2 import create_cloud
from adapter import NS, bridge, inertial, valid
from mid360 import MIN_ANGLE, ROWS, ROW_STEP

FIELDS = [PointField(name, 4*i, PointField.FLOAT32, 1)
          for i, name in enumerate(('x', 'y', 'z', 'intensity', 'time'))]
FIELDS.append(PointField('ring', 20, PointField.UINT16, 1))


def sector(raw, second, offset):
    # The block plugin emits calibrated directions, not a hardware channel ID.
    # "ring" is the nearest nominal vertical angular bin in this fixture.
    intensity = next((c.values for c in raw.channels
                      if c.name in ('intensity', 'intensities') and len(c.values) == len(raw.points)), None)
    result = []
    for i, p in enumerate(raw.points):
        if (p.y >= 0) != second or not .101 < math.hypot(p.x, p.y, p.z) < 19.99:
            continue
        elev = math.atan2(p.z, math.hypot(p.x, p.y))
        ring = round((elev - MIN_ANGLE) / ROW_STEP)
        if not 0 <= ring < ROWS:
            raise ValueError('Unexpected vertical field of view')
        value = intensity[i] if intensity is not None else 0.
        if math.isfinite(value):
            result.append((p.x, p.y, p.z, value, offset, ring))
    return result


class Pair:
    def __init__(self, start_at=0.):
        self.start_at = rospy.Time.from_sec(start_at)
        self.first = None

    def __call__(self, raw):
        if not valid(raw, 'lidar_link') or raw.header.stamp < self.start_at:
            return
        if self.first is None:
            self.first = raw
            return
        dt = (raw.header.stamp - self.first.header.stamp).to_sec()
        if dt <= 0:
            return
        if not .045 <= dt <= .055:
            self.first = raw
            return
        first, self.first = self.first, None
        a, b = sector(first, False, 0.), sector(raw, True, dt)
        if a and b:
            return create_cloud(first.header, FIELDS, a + b)


if __name__ == '__main__':
    rospy.init_node('timed_sensors')
    if not rospy.get_param('/use_sim_time', False):
        raise SystemExit('Simulation time required')
    # Optional startup order for the isolated SITL launcher. Allow the recorder
    # and FAST-LIO to subscribe before the first complete pair. Leave IMU,
    # all source timestamps, and both exposures in each pair untouched.
    pair = Pair(rospy.get_param('~first_cloud_at', 0.))
    subscriptions = [bridge('raw/cloud', PointCloud, 'timed', PointCloud2, pair),
                     bridge('raw/imu', Imu, 'imu', Imu, inertial)]
    rospy.spin()
