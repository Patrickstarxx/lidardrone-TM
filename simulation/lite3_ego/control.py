"""Planar trajectory following. Pure math, no knowledge of the delivery goal or Gazebo."""
from dataclasses import dataclass
from math import atan2, cos, isfinite, sin

FRAME = "world"
PLANE = .35
FRESH_S = .10
END_GAP_S = .035   # traj_server publishes at 100 Hz up to, but excluding, its endpoint


def require(ok, message):
    if not ok:
        raise ValueError(message)


def xyz(v):
    return (v.x, v.y, v.z)


def yaw_of(q):
    require(abs(sum(v*v for v in (q.x, q.y, q.z, q.w))-1) < 1e-3, "invalid quaternion")
    return atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


@dataclass(frozen=True)
class Pose:
    stamp: float
    x: float
    y: float
    z: float
    yaw: float

    @classmethod
    def read(cls, msg):
        require(msg.header.frame_id == FRAME and msg.child_frame_id == "TORSO", "odometry frame")
        p = msg.pose.pose
        values = (msg.header.stamp.to_sec(), *xyz(p.position), yaw_of(p.orientation))
        require(all(map(isfinite, values)), "invalid odometry")
        return cls(*values)


@dataclass(frozen=True)
class Plan:
    traj_id: int
    start: float
    degree: int
    knots: tuple
    points: tuple

    def __post_init__(self):
        require(self.traj_id > 0 and self.start > 0 and isfinite(self.start), "invalid plan ID/time")
        require(self.degree == 3 and len(self.points) >= 4 and
                len(self.knots) == len(self.points)+4, "expected EGO cubic")
        require(all(map(isfinite, self.knots)) and
                all(b > a for a, b in zip(self.knots, self.knots[1:])), "invalid EGO knots")
        for p in self.points:
            require(len(p) == 3 and all(map(isfinite, p)) and abs(p[2]-PLANE) < 1e-5,
                    "non-planar EGO control point")

    @classmethod
    def read(cls, msg):
        return cls(msg.traj_id, msg.start_time.to_sec(), msg.order, tuple(msg.knots),
                   tuple(xyz(p) for p in msg.pos_pts))

    @property
    def end(self):
        return self.start + self.knots[-self.degree-1] - self.knots[self.degree]


@dataclass(frozen=True)
class Reference:
    traj_id: int
    stamp: float
    x: float
    y: float
    vx: float
    vy: float
    yaw: float

    @classmethod
    def read(cls, msg):
        require(msg.header.frame_id == FRAME and msg.trajectory_flag == msg.TRAJECTORY_STATUS_READY,
                "wrong frame or non-ready trajectory sample")
        p, v = msg.position, msg.velocity
        require(abs(p.z-PLANE) < 1e-5 and abs(v.z) < 1e-5, "non-planar trajectory sample")
        values = (msg.trajectory_id, msg.header.stamp.to_sec(), p.x, p.y, v.x, v.y, msg.yaw)
        require(all(map(isfinite, values)), "invalid trajectory sample")
        return cls(*values)


def complete(plan, ref, now):
    """Only a fresh, matching sample near the scheduled end permits normal braking."""
    require(ref.traj_id == plan.traj_id, "unmatched trajectory")
    require(plan.start-1e-8 <= ref.stamp <= plan.end+1e-8, "sample outside spline time")
    require(-.01 <= now-ref.stamp <= FRESH_S, "stale or future position command")
    if now < plan.end:
        return False
    require(plan.end-ref.stamp <= END_GAP_S, "trajectory stopped before its endpoint")
    return True


def body_command(ref, odom):
    """World velocity feed-forward + position feedback, rotated to yaw-aligned base_link."""
    require(abs(odom.stamp-ref.stamp) <= FRESH_S, "unsynchronised reference and odometry")
    ux = ref.vx + 1.4*(ref.x-odom.x)
    uy = ref.vy + 1.4*(ref.y-odom.y)
    c, s = cos(odom.yaw), sin(odom.yaw)
    error = ref.yaw-odom.yaw
    wz = max(-.40, min(.40, 1.5*atan2(sin(error), cos(error))))
    raw = (c*ux+s*uy, -s*ux+c*uy, wz)
    require(all(map(isfinite, raw)), "invalid body command")
    # Lite3Motion applies a joint velocity budget and a ramp to the entire request.
    return raw
