"""Static Gazebo geometry and the independent geometric test for the detour fixture."""
from dataclasses import dataclass
from itertools import product
from math import ceil, floor, hypot, isfinite
from xml.etree import ElementTree as ET

from .control import PLANE, require

GOAL_XY = (4., 0.)
MODEL = "parcel_block"


def add_block(scene):
    """Place the same physical solid in both detour scenarios. No intermediate goal."""
    block = ET.fromstring("""
    <model name="parcel_block">
      <static>true</static>
      <pose>1.9 0.10 1.0 0 0 0</pose>
      <link name="block">
        <collision name="solid">
          <geometry><box><size>0.40 0.60 2.00</size></box></geometry>
        </collision>
        <visual name="orange">
          <geometry><box><size>0.40 0.60 2.00</size></box></geometry>
          <material><ambient>0.85 0.32 0.03 1</ambient><diffuse>0.98 0.40 0.05 1</diffuse></material>
        </visual>
      </link>
    </model>""")
    world = scene.find("world")
    robot = world.find("model[@name='lite3']")
    world.insert(list(world).index(robot), block)
    driver = robot.find("plugin[@name='lite3_motion']")
    ET.SubElement(driver, "watch_obstacle").text = MODEL


@dataclass(frozen=True)
class Box:
    center: tuple
    size: tuple
    resolution: float
    inflation: float

    @classmethod
    def read(cls, grid, path="ground.world"):
        world = ET.parse(path).find("world")
        block = world.find(f"model[@name='{MODEL}']")
        link = block.find("link")
        collision = link.find("collision")
        pose = tuple(map(float, block.findtext("pose").split()))
        size = tuple(map(float, collision.findtext("geometry/box/size").split()))
        require(block.findtext("static") == "true" and pose[3:] == (0., 0., 0.) and
                link.find("pose") is None and collision.find("pose") is None and
                link.findtext("visual/geometry/box/size") == collision.findtext("geometry/box/size"),
                "expected one aligned, visible, static collision box")
        require(world.findtext("model[@name='lite3']/plugin[@name='lite3_motion']/watch_obstacle")
                == MODEL, "collision observer missing")
        return cls(pose[:3], size, grid["resolution"], grid["obstacles_inflation"])

    def bounds(self, axis):
        return tuple(self.center[axis]+sign*self.size[axis]/2 for sign in (-1, 1))

    def points(self):
        """Voxel centres inside the solid, in world coordinates, as in avoidance/scene.py."""
        axes = []
        for axis, length in enumerate(self.size):
            count = round(length/self.resolution)
            require(count > 0 and abs(count*self.resolution-length) < 1e-8, "box/grid mismatch")
            lo, _ = self.bounds(axis)
            axes.append([lo+(i+.5)*self.resolution for i in range(count)])
        return list(product(*axes))

    def cell(self, x, y):
        return floor(x/self.resolution), floor(y/self.resolution)

    def inflated_cells(self):
        # GridMap::cloudCallback dilates by a square stencil in XY. The fixture's
        # XY origin and the physical box faces are aligned to the map resolution.
        step = ceil(self.inflation/self.resolution)
        raw = {self.cell(x, y) for x, y, z in self.points() if abs(z-PLANE) < self.resolution/2}
        return {(i+di, j+dj) for i, j in raw for di in range(-step, step+1)
                for dj in range(-step, step+1)}

    def check_direct(self, start, goal, cells=None):
        """The straight route intersects both the physical box and the planner map."""
        x0, x1 = self.bounds(0)
        y0, y1 = self.bounds(1)
        z0, z1 = self.bounds(2)
        require(start[0] < x0 < x1 < goal[0] and z0 < PLANE < z1, "obstacle not between endpoints")
        u = (self.center[0]-start[0])/(goal[0]-start[0])
        cross = start[1]+u*(goal[1]-start[1])
        if cells is None:
            cells = self.inflated_cells()
        require(y0 < cross < y1 and self.cell(*start[:2]) not in cells and
                self.cell(*goal[:2]) not in cells, "direct route unblocked or endpoint occupied")
        steps = ceil((goal[0]-start[0])*4/self.resolution)
        require(any(self.cell(*(a+(b-a)*i/steps for a, b in zip(start[:2], goal[:2]))) in cells
                    for i in range(1, steps)), "native occupancy does not block direct route")
        return cross

    def span_counts(self, plan):
        """A cubic span lies in the convex hull of its four local control points.

        Disjoint XY bounding boxes certify the whole span, including between samples.
        An overlapping bound is inconclusive and is not itself evidence of contact.
        """
        x0, x1 = self.bounds(0)
        y0, y1 = self.bounds(1)
        count = len(plan.points)-plan.degree
        clear = 0
        for i in range(count):
            x, y, _ = zip(*plan.points[i:i+plan.degree+1])
            if max(x) < x0 or min(x) > x1 or max(y) < y0 or min(y) > y1:
                clear += 1
        return count, clear

    def passage(self, rows):
        """Check every segment of a time-ordered (t,x,y,z) polyline against the XY slab.

        A valid ground pass spans the obstacle's entire width on one side. Checking
        the clipped chords also rejects a straight jump between two free samples.
        """
        x0, x1 = self.bounds(0)
        y0, y1 = self.bounds(1)
        low, high = self.bounds(2)
        previous = None
        sides = set()
        crossing = None
        minimum = float("inf")
        for t, x, y, z in rows:
            require(all(map(isfinite, (t, x, y, z))) and low < z < high,
                    "non-ground path or non-finite sample")
            minimum = min(minimum, hypot(max(x0-x, x-x1, 0.), max(y0-y, y-y1, 0.)))
            if previous is None:
                require(x < x0, "path does not start before obstacle")
            else:
                pt, px, py = previous
                require(t >= pt, "non-monotone path time")
                if min(x, px) <= x1 and max(x, px) >= x0:
                    if x == px:
                        a, b = 0., 1.
                    else:
                        a, b = sorted(((x0-px)/(x-px), (x1-px)/(x-px)))
                    ya = py+max(0., a)*(y-py)
                    yb = py+min(1., b)*(y-py)
                    require(max(ya, yb) < y0 or min(ya, yb) > y1, "path intersects the solid")
                    sides.add("-y" if ya < y0 else "+y")
                    if px < self.center[0] <= x and crossing is None:
                        u = (self.center[0]-px)/(x-px)
                        crossing = (pt+u*(t-pt), py+u*(y-py))
            previous = (t, x, y)
        require(previous and previous[1] > x1 and len(sides) == 1 and crossing, "no full side passage")
        return dict(side=sides.pop(), center_cross_s=crossing[0], center_cross_y_m=crossing[1],
                    min_sampled_center_to_box_xy_m=minimum)
