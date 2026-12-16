"""Assemble a private r3 scene and adapt the project's two-node EGO launch."""
import json
import math
from dataclasses import asdict
from pathlib import Path
import sys
from xml.etree import ElementTree as ET

import yaml

from lite3_motion.scene import assemble
from lite3_motion.motion import LIMITS
from .control import FRAME, PLANE, require
from .obstacle import Box, GOAL_XY, add_block


def prepare_world(r3, detour):
    assemble(r3)
    scene = ET.parse("motion.world")
    robot = scene.find("world/model[@name='lite3']")
    require(robot.find("link[@name='TORSO']") is not None, "r3 torso missing")
    # Sensor only. P3D observes the simulated link with local twist and a physics stamp.
    plugin = ET.SubElement(robot, "plugin", name="lite3_odom", filename="libgazebo_ros_p3d.so")
    for key, value in dict(robotNamespace="/", bodyName="TORSO", topicName="/lite3_ego/odom",
                           frameName=FRAME, localTwist="true", gaussianNoise="0.0",
                           xyzOffset="0 0 0", rpyOffset="0 0 0", updateRate="100").items():
        ET.SubElement(plugin, key).text = value
    if detour:
        add_block(scene)
    scene.write("ground.world", encoding="utf-8", xml_declaration=True)


def prepare_launch():
    tree = ET.parse("ego.launch")
    group = tree.find("group")
    nodes = group.findall("node")
    require([(n.get("pkg"), n.get("type"), n.get("name")) for n in nodes] == [
        ("ego_planner", "ego_planner_node", "ego"), ("ego_planner", "traj_server", "trajectory")
    ], "unexpected planner launch")
    group.set("ns", "lite3_ego")
    for r in nodes[0].findall("remap"):
        if r.get("to") == "truth":
            r.set("to", "planner_odom")
    # The original offbCallback preserves goal.z. No flight or MAVROS process is involved.
    elem = nodes[0].find("rosparam")
    cfg = yaml.safe_load(elem.text)
    require(cfg["fsm"]["flight_type"] == 4 and cfg["fsm"]["waypoint_num"] == 0 and
            cfg["grid_map"]["frame_id"] == FRAME, "unexpected goal or frame configuration")
    for key in ("manager", "optimization"):
        cfg[key].update(max_vel=.14, max_acc=.30)
    cfg["manager"]["control_points_distance"] = .16
    cfg["bspline"].update(limit_vel=.14, limit_acc=.30)
    elem.text = "\n"+yaml.safe_dump(cfg, sort_keys=False)
    tree.write("planner.launch", encoding="utf-8", xml_declaration=True)
    return cfg["grid_map"]


def main(r3, args):
    detour = args == ["--detour"]
    x, y = GOAL_XY if detour else map(float, args)
    # Single goal within this fixture's local map and one planning horizon.
    require(detour or (all(map(math.isfinite, (x, y))) and 1. <= math.hypot(x, y) <= 3.),
            "expected one finite ground goal, 1 to 3 m from origin")
    metrics = json.loads(Path("proposed.json").read_text())
    require(metrics["hold_s"] == LIMITS.hold_s, "motion and ground hold times differ")
    task = dict(frame=FRAME, goal=[x, y, PLANE], odometry="Gazebo P3D TORSO, localTwist=true",
                min_travel_m=metrics["ground_motion_m"], arrival_m=metrics["ground_arrival_m"],
                hold_s=metrics["hold_s"])
    prepare_world(r3, detour)
    grid = prepare_launch()
    if detour:
        box = Box.read(grid)
        box.check_direct((0., 0.), task["goal"])
        task["obstacle"] = asdict(box)
    Path("task.json").write_text(json.dumps(task, indent=2, allow_nan=False)+"\n")


if __name__ == "__main__":
    main(Path(sys.argv[1]), sys.argv[2:])
