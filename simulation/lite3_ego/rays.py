"""MID-360 fixture calibration. Input is only the ray element and measured returns."""
from math import radians
from xml.etree import ElementTree as ET

import numpy as np

from .control import FRAME, require, xyz

SENSOR = "lidar_link"
FLOOR_CUT_M = .10   # discard ground returns in world z, never filter by known obstacle XY


def directions(horizontal, vertical):
    az, el = np.meshgrid(horizontal, vertical)
    return np.stack((np.cos(el)*np.cos(az), np.cos(el)*np.sin(az),
                     np.sin(el)), axis=-1).reshape(-1, 3)


class Rays:
    def __init__(self, path="lidar.xml"):
        sensor = ET.parse(path).getroot()
        mount = list(map(float, sensor.findtext("pose").split()))
        require(mount[3:] == [0., 0., 0.] and sensor.findtext("plugin/frameName") == SENSOR,
                "expected aligned Lite3 lidar")
        self.offset = np.array(mount[:3])
        axes = []
        for name in ("horizontal", "vertical"):
            axis = sensor.find("ray/scan/"+name)
            require(float(axis.findtext("resolution")) == 1., "one sample per ray required")
            axes.append(np.linspace(float(axis.findtext("min_angle")),
                                    float(axis.findtext("max_angle")), int(axis.findtext("samples"))))
        horizontal, vertical = axes
        require(len(vertical) == 33 and len(horizontal) == 180 and
                np.allclose(vertical[[0, -1]], [radians(-7), radians(52)]) and
                np.isclose((horizontal[1]-horizontal[0])*len(horizontal), 2*np.pi) and
                float(sensor.findtext("update_rate")) == 20., "unexpected moving MID-360 grid")
        self.columns = len(horizontal)
        self.unit = directions(*axes)
        # Same midpoint convention as simulation/adapters/ray_grid.py. Classic's
        # block_laser reports range along midpoint angles, except on the last row/column.
        self.midpoint = directions(*[(a+np.r_[a[1:], a[-1]])*.5 for a in axes])
        self.near = float(sensor.findtext("ray/range/min"))+.001
        self.far = float(sensor.findtext("ray/range/max"))-.01

    def decode(self, measured):
        require(measured.shape == self.unit.shape and np.isfinite(measured).all(), "bad raw scan")
        ranges = np.linalg.norm(measured, axis=1)
        require(np.min(ranges) > 0 and np.max(abs(measured/ranges[:, None]-self.midpoint)) < 1e-5,
                "unexpected block_laser projection")
        mask = (ranges > self.near) & (ranges < self.far)
        local = (ranges[mask, None]*self.unit[mask]).astype("<f4")
        return local, np.flatnonzero(mask).astype("<u2")

    def raw(self, msg):
        require(msg.header.stamp.to_nsec() > 0 and msg.header.frame_id == SENSOR, "raw stamp/frame")
        return self.decode(np.array([(p.x, p.y, p.z) for p in msg.points]))

    def register(self, local, before, after, stamp_ns):
        """Linearly interpolate translation and normalized short-arc quaternion at scan time."""
        t0, p0, q0 = before
        t1, p1, q1 = after
        require(t0 <= stamp_ns <= t1 and t1-t0 <= 100_000_000, "unbracketed or stale pose")
        a = (stamp_ns-t0)/(t1-t0) if t1 != t0 else 0.
        if q0.dot(q1) < 0:
            q1 = -q1
        q = q0+a*(q1-q0)
        x, y, z, w = q/np.linalg.norm(q)
        rot = np.array([[1-2*(y*y+z*z), 2*(x*y-w*z), 2*(x*z+w*y)],
                        [2*(x*y+w*z), 1-2*(x*x+z*z), 2*(y*z-w*x)],
                        [2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)]])
        world = (local+self.offset).dot(rot.T)+p0+a*(p1-p0)
        return world.astype("<f4")


def scan_times(msg):
    raw_ns = msg.time_ref.to_nsec()
    actual_ns = msg.header.stamp.to_nsec()
    require(msg.source == "block_laser/LastUpdateTime" and raw_ns > 0 and
            0 < actual_ns-raw_ns <= 100_000_000, "invalid ray clock pair")
    return raw_ns, actual_ns


def pose_sample(msg):
    require(msg.header.frame_id == FRAME and msg.child_frame_id == "TORSO", "wrong odometry frame")
    p = msg.pose.pose
    q = np.array((*xyz(p.orientation), p.orientation.w))
    pos = np.array(xyz(p.position))
    require(abs(q.dot(q)-1) < 1e-3 and np.isfinite(pos).all(), "invalid sensor pose")
    return msg.header.stamp.to_nsec(), pos, q


def obstacle_returns(world):
    # Preserve real XYZ. GridMap will select and inflate its own planning layer.
    return world[world[:, 2] > FLOOR_CUT_M]
