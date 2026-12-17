"""Ground-side observers. Only the legacy --detour fixture publishes a known map."""
from math import dist
from pathlib import Path

import rospy
from gazebo_msgs.msg import ModelStates
from sensor_msgs import point_cloud2
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Header
import yaml

from . import channels as ch
from .control import FRAME, PLANE, require, xyz
from .obstacle import Box, MODEL


def read_box(task):
    prefix = ch.EGO+"/grid_map/"
    params = yaml.safe_load(Path("params.yaml").read_text())
    grid = {key[len(prefix):]: value for key, value in params.items() if key.startswith(prefix)}
    box = Box.read(grid)
    expected = Box(**task["obstacle"])
    require(box.center == tuple(expected.center) and box.size == tuple(expected.size) and
            box.resolution == expected.resolution and box.inflation == expected.inflation,
            "world, task and native grid configuration disagree")
    return box


def check_model(msg, box):
    require(sorted(msg.name) == ["floor", "lite3", MODEL], "unexpected detour world")
    pose = msg.pose[msg.name.index(MODEL)]
    require(dist(xyz(pose.position), box.center) < 1e-7 and abs(abs(pose.orientation.w)-1) < 1e-7,
            "Gazebo obstacle transform differs from map")


def inflated_slice(msg, box):
    require(msg.header.frame_id == FRAME, "unexpected occupancy frame")
    return {box.cell(x, y) for x, y, z in point_cloud2.read_points(msg, field_names=("x", "y", "z"))
            if abs(z-PLANE) < box.resolution/2}


class MapObserver:
    def __init__(self, task):
        self.box = read_box(task)
        self.seen = None
        self.error = None
        self.sub = rospy.Subscriber(ch.INFLATED, PointCloud2, self.observe, queue_size=1,
                                    buff_size=1024*1024)

    def observe(self, msg):
        try:
            require(msg._connection_header["callerid"] == ch.EGO, "unexpected map publisher")
            if msg.width or self.seen is not None:
                cells = inflated_slice(msg, self.box)
                self.validate(cells)
                # Original PCL map has no clock stamp. Use ROS receipt time.
                self.seen = rospy.get_time()
        except Exception as exc:
            self.error = str(exc)

    def ready(self):
        require(self.error is None, self.error)
        return self.seen is not None and 0 <= rospy.get_time()-self.seen < 1.

    def confirm(self, origin, goal):
        states = rospy.wait_for_message(ch.TRUTH, ModelStates, timeout=3.)
        require(states._connection_header["callerid"] == "/gazebo", "wrong model publisher")
        check_model(states, self.box)
        require(self.ready(), "lost native occupancy map")
        cells = self.cells
        return dict(points=self.width, occupied_cells=len(cells), map_receipt_s=self.seen,
                    direct_y_m=self.box.check_direct((origin.x, origin.y), goal, cells))


class LiveMap(MapObserver):
    """Read-only checks. Only live ray returns go to EGO. Never fill occluded cells."""
    def __init__(self, task):
        self.scan_s = None
        self.width = 0
        self.cells = set()
        super().__init__(task)
        self.scan = rospy.Subscriber(ch.LIVE, PointCloud2, self.returns, queue_size=1)

    def returns(self, msg):
        try:
            require(msg._connection_header["callerid"] == ch.LIDAR and msg.header.frame_id == FRAME,
                    "wrong scan source or frame")
            if msg.width:
                self.width = msg.width
                self.scan_s = msg.header.stamp.to_sec()
        except Exception as exc:
            self.error = str(exc)

    def validate(self, cells):
        self.cells = cells

    def ready(self):
        return (super().ready() and bool(self.cells) and self.scan_s is not None and
                abs(rospy.get_time()-self.scan_s) < 1.)


class ObstacleMap(MapObserver):
    """Publish physical volume, wait for the original GridMap's own occupied cells."""
    def __init__(self, task):
        require("lidar" not in task, "known map disabled with live lidar")
        self.cells = None
        super().__init__(task)
        self.cells = self.box.inflated_cells()
        self.cloud = point_cloud2.create_cloud_xyz32(Header(frame_id=FRAME), self.box.points())
        self.width = self.cloud.width
        self.pub = rospy.Publisher(ch.CLOUD, PointCloud2, queue_size=1)
        self.timer = rospy.Timer(rospy.Duration(.25), self.publish)

    def publish(self, _):
        self.cloud.header.stamp = rospy.Time.now()
        self.pub.publish(self.cloud)

    def validate(self, cells):
        require(cells == self.cells, f"wrong occupied slice ({len(cells)} cells)")
