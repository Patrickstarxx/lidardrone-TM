"""Assemble the local SDF world and its independently reusable static models."""

import argparse
import csv
from pathlib import Path
from xml.etree import ElementTree as ET

import buildings
import grounds
import props
from atlas import make_atlas
from mesh import VERSION, child, numbers, save_xml

HERE = Path(__file__).resolve().parents[1]


def header():
    sdf = ET.Element("sdf", version="1.6")
    world = child(sdf, "world", name="industrial_park")
    child(world, "gravity", "0 0 -9.81")
    phy = child(world, "physics", type="ode", name="park_ode")
    child(phy, "max_step_size", "0.001")
    child(phy, "real_time_update_rate", "1000")
    child(phy, "real_time_factor", "1")
    scene = child(world, "scene")
    child(scene, "ambient", "0.60 0.61 0.65 1")
    child(scene, "background", "0.78 0.84 0.91 1")
    child(scene, "shadows", "true")
    child(scene, "grid", "false")
    child(scene, "origin_visual", "false")
    sun = child(world, "light", name="park_sun", type="directional")
    child(sun, "cast_shadows", "true")
    child(sun, "pose", "15 -100 85 0 0 0")
    child(sun, "diffuse", "0.68 0.66 0.62 1")
    child(sun, "specular", "0.18 0.17 0.16 1")
    att = child(sun, "attenuation")
    for tag, v in [("range", 1200), ("constant", 1), ("linear", 0), ("quadratic", 0)]:
        child(att, tag, str(v))
    child(sun, "direction", "-0.49 0.61 -0.86")
    gui = child(world, "gui", fullscreen="false")
    cam = child(gui, "camera", name="park_overview")
    child(cam, "pose", "22 -55 39 0 0.492 1.523")
    child(cam, "view_controller", "orbit")
    child(cam, "projection_type", "perspective")
    return sdf, world


class Park:
    def __init__(self, root):
        self.root = root
        self.models = root / "models"
        self.sdf, self.world = header()
        self.entries = {}
        self.names = set()

    def add(self, key, mesh, title, x=0, y=0, z=0, yaw=0, instance=None):
        if key not in self.entries:
            tri, coll = mesh.save(self.models, key, title)
            self.entries[key] = [title, tri, coll, 0]
        self.entries[key][-1] += 1
        name = instance or key
        assert name not in self.names
        self.names.add(name)
        incl = child(self.world, "include")
        child(incl, "uri", "model://tm_ip_" + key)
        child(incl, "name", name)
        child(incl, "pose", numbers((x, y, z, 0, 0, yaw)))

    def finish(self):
        make_atlas(self.models / "tm_ip_site/meshes/atlas.png")
        save_xml(self.sdf, self.root / "industrial_park.world")
        with open(self.root / "assets.csv", "w", encoding="utf-8", newline="") as out:
            rows = csv.writer(out, lineterminator="\n")
            rows.writerow(
                [
                    "asset",
                    "title",
                    "version",
                    "origin",
                    "license",
                    "triangles",
                    "collisions",
                    "instances",
                ]
            )
            for key, (title, t, c, n) in self.entries.items():
                rows.writerow([key, title, VERSION, "original procedural mesh", "CC0-1.0", t, c, n])
            rows.writerow(
                [
                    "atlas.png",
                    "2048x2048 RGB atlas shared by all models",
                    VERSION,
                    "tools/atlas.py",
                    "CC0-1.0",
                    0,
                    0,
                    1,
                ]
            )
        print(
            f"{len(self.entries)} unique meshes, {len(self.names)} instances, "
            f"{sum(t * n for _, t, c, n in self.entries.values())} triangles, "
            f"{sum(c * n for _, t, c, n in self.entries.values())} collisions"
        )


def build(out):
    park = Park(out)
    add = park.add
    add("site", grounds.paving(), "Concrete apron, roads and start zones")
    add("warehouse_a", buildings.warehouse("A1"), "Warehouse A1", -6.5, 30.5)
    add("warehouse_b", buildings.warehouse("A2"), "Warehouse A2", 11.5, 30.5)
    add("dispatch", buildings.depot(), "Dispatch hall D3 and loading dock", 35.8, 44)
    add("office", buildings.office(), "Office with roof plant", 59.3, 29)
    add("gatehouse", buildings.gatehouse(), "Guardhouse", 42, -3)
    add("entry", buildings.gate(), "Open barriers", 34, -5)
    grounds.populate(park)
    props.populate(park)
    park.finish()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--out", type=Path, required=True, help="new or empty destination directory"
    )
    root = parser.parse_args().out
    if root.exists() and any(root.iterdir()):
        parser.error("Use a new or empty output folder, existing assets are never overwritten")
    root.mkdir(parents=True, exist_ok=True)
    build(root)
