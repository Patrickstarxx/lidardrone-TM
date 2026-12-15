"""Simulation-only self filtering on EGO's input branch, downstream of FAST-LIO."""
from copy import copy
import csv
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np


def hull_radius(world):
    """Sphere about the shared lidar/IMU origin enclosing every SDF collision primitive."""
    model = ET.parse(world).find("world/model[@name='delivery_quad']")
    base = model.find("link[@name='base_link']")
    mount = model.find("link[@name='lidar_mount']")
    if list(map(float, base.findtext('pose').split())) != [0.0] * 6:
        raise ValueError('nonidentity base')
    origin = np.fromstring(mount.findtext('pose'), sep=' ')[:3]
    radii = []
    for c in base.findall('collision'):
        center = np.fromstring(c.findtext('pose'), sep=' ')[:3]
        g = c.find('geometry')
        if g.find('box') is not None:
            half_diagonal = np.linalg.norm(np.fromstring(g.findtext('box/size'), sep=' ')) / 2
        elif g.find('cylinder') is not None:
            half_diagonal = np.hypot(float(g.findtext('cylinder/radius')),
                                     float(g.findtext('cylinder/length'))/2)
        else:
            raise ValueError('unknown shape')
        radii.append(np.linalg.norm(center-origin) + half_diagonal)
    if len(radii) != 15 or len(model.findall('.//collision')) != len(radii):
        raise ValueError('unexpected delivery_quad collisions')
    return float(max(radii))


def exclude_body(cloud, odom, radius):
    if (cloud.header.stamp != odom.header.stamp or cloud.header.frame_id != odom.header.frame_id
            or cloud.height != 1 or cloud.is_bigendian or cloud.row_step != cloud.width * cloud.point_step
            or [(f.name, f.offset, f.datatype) for f in cloud.fields[:3]] !=
               [('x', 0, 7), ('y', 4, 7), ('z', 8, 7)]):
        raise ValueError('unexpected FAST-LIO cloud layout, frame or time')
    pos = odom.pose.pose.position
    xyz = np.ndarray((cloud.width, 3), dtype='<f4', buffer=cloud.data, strides=(cloud.point_step, 4))
    delta = xyz - [pos.x, pos.y, pos.z]
    d2 = np.einsum('ij,ij->i', delta, delta)
    if not np.isfinite(d2).all():
        raise ValueError('nonfinite cloud')
    outside = d2 > radius * radius
    # Keep the original order, bytes, frame and source stamp, including all non-XYZ fields.
    result = copy(cloud)
    result.width = int(outside.sum())
    result.row_step = result.width * cloud.point_step
    result.data = np.frombuffer(cloud.data, dtype=np.uint8).reshape(cloud.width, -1)[outside].tobytes()
    return result


def run():
    import message_filters
    import rospy
    from sensor_msgs.msg import PointCloud2
    from nav_msgs.msg import Odometry
    from guard import isolate, require
    import sys
    isolate(sys.argv[1])
    rospy.init_node('planner_self_filter')
    require(rospy.get_param('/use_sim_time'), 'simulation time required')
    radius = hull_radius(Path('assembled.world'))
    output = rospy.Publisher('/delivery_sim/planner/cloud', PointCloud2, queue_size=3)
    odom = message_filters.Subscriber('/delivery_sim/lio/odom', Odometry, queue_size=10)
    cloud = message_filters.Subscriber('/delivery_sim/lio/cloud', PointCloud2, queue_size=5,
                                       buff_size=2097152)
    sync = message_filters.TimeSynchronizer([cloud, odom], 15)
    with open('body-cloud.csv', 'w', buffering=1) as f:
        writer = csv.writer(f)
        writer.writerow(['stamp_ns', 'input', 'kept', 'self', 'sdf_radius_m'])

        def forward(frame, pose):
            result = exclude_body(frame, pose, radius)
            writer.writerow([frame.header.stamp.to_nsec(), frame.width, result.width,
                             frame.width-result.width, radius])
            output.publish(result)

        sync.registerCallback(forward)
        rospy.spin()


if __name__ == '__main__':
    run()
