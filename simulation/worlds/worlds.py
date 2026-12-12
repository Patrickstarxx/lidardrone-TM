"""Render deterministic Classic SDF and verify the checked-in files and routes."""
import argparse
import json
from pathlib import Path
import xml.etree.ElementTree as ET
from xml.dom import minidom

ROOT = Path(__file__).resolve().parent


def value(parent, tag, numbers):
    ET.SubElement(parent, tag).text = " ".join(map(str, numbers))


def add_box(world, box, color, solid=True):
    model = ET.SubElement(world, "model", name=box["name"])
    ET.SubElement(model, "static").text = "true"
    value(model, "pose", box["center_m"] + [0, 0, 0])
    link = ET.SubElement(model, "link", name="body")
    for tag in (["collision", "visual"] if solid else ["visual"]):
        part = ET.SubElement(link, tag, name=tag)
        geometry = ET.SubElement(part, "geometry")
        value(ET.SubElement(geometry, "box"), "size", box["size_m"])
    material = ET.SubElement(part, "material")
    for tag in ("ambient", "diffuse"):
        value(material, tag, color + [1])


def render(scene):
    sdf = ET.Element("sdf", version="1.6")
    world = ET.SubElement(sdf, "world", name="default")
    value(world, "gravity", scene["gravity_m_s2"])
    physics = ET.SubElement(world, "physics", name="default_physics", type="ode")
    value(physics, "max_step_size", [scene["step_s"]])
    value(physics, "real_time_update_rate", [1 / scene["step_s"]])
    sun = ET.SubElement(world, "light", name="sun", type="directional")
    value(sun, "direction", [0.3, -0.4, -1])
    value(sun, "diffuse", [0.85, 0.85, 0.85, 1])
    add_box(world, scene["floor"], [0.53, 0.58, 0.60])
    for box in scene["obstacles"]:
        color = [0.25, 0.38, 0.48] if box["name"].endswith("_wall") else [0.91, 0.35, 0.08]
        add_box(world, box, color)
    for name, key, color in (("spawn_pad", "spawn_xyz_m", [0.05, 0.35, 1]),
                             ("delivery_pad", "goal_xyz_m", [0.05, 0.85, 0.32])):
        add_box(world, dict(name=name, center_m=scene[key][:2] + [0.005],
                            size_m=[1, 1, 0.01]), color, solid=False)
    return minidom.parseString(ET.tostring(sdf)).documentElement.toprettyxml(indent="  ")


def intersects(a, b, box, margin):
    """Clip the entire segment against the box expanded along each axis."""
    low, high = 0, 1
    for p, q, c, size in zip(a, b, box["center_m"], box["size_m"]):
        half = size / 2 + margin
        if p == q:
            if abs(p - c) > half:
                return False
        else:
            enter, leave = sorted(((c - half - p) / (q - p), (c + half - p) / (q - p)))
            low, high = max(low, enter), min(high, leave)
            if low > high:
                return False
    return True


def verify(scene):
    start, goal = scene["start_xyz_m"], scene["goal_xyz_m"]
    path = [start] + scene["geometry_probe_bends_m"] + [goal]
    radius = scene["clearance_probe_radius_m"]
    if not any(intersects(start, goal, box, 0) for box in scene["obstacles"]):
        raise ValueError("unobstructed straight line")
    for box in [scene["floor"]] + scene["obstacles"]:
        if min(box["size_m"]) <= 0 or intersects(scene["spawn_xyz_m"], start, box, 0):
            raise ValueError(box["name"])
        for a, b in zip(path, path[1:]):
            if intersects(a, b, box, radius):
                raise ValueError((box["name"], a, b))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--write", action="store_true", help="regenerate both .world files")
    args = parser.parse_args()
    for name in ("indoor", "outdoor"):
        scene = json.loads((ROOT / (name + ".json")).read_text())
        file = ROOT / (name + ".world")
        if scene["world_file"] != file.name or scene["wind_m_s"] != [0, 0, 0]:
            raise ValueError(name)
        verify(scene)
        sdf = render(scene)
        if args.write:
            file.write_text(sdf)
        if file.read_text() != sdf:
            raise ValueError("SDF differs from manifest: " + file.name)
        print(file.name, "OK: SDF matches, direct path blocked, probe clear")
