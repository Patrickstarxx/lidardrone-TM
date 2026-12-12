"""Geometry in Gazebo world coordinates (metres)."""
import math
from pathlib import Path
import xml.etree.ElementTree as ET

world = ET.parse(Path(__file__).with_name('delivery.world')).find('world')
block = world.find("model[@name='parcel_block']")

def values(node, key):
    return tuple(map(float, node.findtext(key).split()))

CENTER = values(block, 'pose')[:3]
SIZE = values(block, 'link/collision/geometry/box/size')
START = (0., 0., 1.5)
GOAL = (*values(world.find("model[@name='delivery_pad']"), 'pose')[:2], START[2])
RADIUS = 0.35
MARGIN = 0.20
TOL = 0.35
LIMIT = 45.

def clearance(p):
    # Signed AABB distance, reduced by the vehicle bounding sphere.
    q = [abs(a-b)-s/2 for a,b,s in zip(p,CENTER,SIZE)]
    return math.sqrt(sum(max(x,0.)**2 for x in q)) + min(max(q),0.) - RADIUS

def cloud_points():
    for i in range(round(SIZE[0]*10)):
        for j in range(round(SIZE[1]*10)):
            for k in range(round(SIZE[2]*10)):
                yield tuple(c-s/2+(n+.5)*.1 for c,s,n in zip(CENTER,SIZE,(i,j,k)))

def finished(now, command_time, end_time, last_point):
    # The repository traj_server stops publishing when t >= duration.
    return (now >= end_time and 0 <= end_time-command_time <= .15
            and math.dist(last_point,GOAL) <= TOL/2)
