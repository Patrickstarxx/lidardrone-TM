#!/usr/bin/env python3
"""Offline, standard-library-only resource, swept-rectangle and ray checks."""

import argparse
import csv
import json
import math
import re
import struct
import zlib
from collections import Counter
from pathlib import Path
from xml.etree import ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
WORLD = ROOT / "industrial_park.world"
MODELS = ROOT / "models"
# Every rectangular prism is empty above z=0 up to the specified height.
# Tests use the actual SDF collision envelopes and the visual triangles.
# name: (min x, max x, min y, max y, clearance height)
ZONES = {
    "pad": (-3.70, 3.70, -3.70, 3.70, 10.0),
    "robot": (3.92, 6.48, -1.66, 1.66, 3.0),
    "robot_exit": (3.92, 6.48, 1.66, 6.6, 3.0),
    "side_exit": (6.48, 11, -1.1, 1.1, 2.0),
    "aisle": (1.75, 5.10, 6.5, 54.75, 3.5),
    "main": (18.60, 25.45, 6.5, 54.75, 3.8),
    "south_link": (-7.50, 52, 5.1, 8.1, 4.1),
    "north_link": (2.5, 49.5, 51.2, 58.2, 4.2),
    "truck_lane": (45.45, 49.00, 5.2, 54.75, 4.2),
    "gate": (30.15, 37.85, -13.0, 7.9, 4.5),
    "yard_front": (25.3, 45.6, 9.0, 13.4, 3.6),
}
# name, origin, direction, first expected model. The same manifest drives Gazebo CPU probes.
PROBES = [
    ("aisle_w", (2.5, 30, 1), "-x", "warehouse_a"),
    ("aisle_e", (2.5, 30, 1), "+x", "warehouse_b"),
    ("bollard", (2.5, 27.77, 0.65), "-x", "warehouse_a"),
    ("box_blue", (33.52, 12, 1.30), "+y", "blue_container"),
    ("box_red", (28.99, 20.92, 1.31), "+x", "red_container"),
    ("box_white", (33.52, 28.9, 1.31), "-y", "white_container"),
    ("truck", (47, 12.2, 1.55), "+x", "truck"),
    ("cab", (50.83, 7.3, 1.34), "+y", "truck"),
    ("cab_glass", (50.83, 7.3, 2.09), "+y", "truck"),
    ("forklift", (39.97, 21.7, 0.80), "+y", "forklift"),
    ("fork_tine", (36.88, 23.502, 0.075), "+x", "forklift"),
    ("cartons", (40.0, 19.57, 0.71), "+x", "freight_00"),
    ("pallets", (40.01, 15.58, 0.613), "+x", "pallets_00"),
    ("jack", (38.15, 14.3, 0.19), "+y", "jack_yard"),
    ("office", (59.5, 14.2, 2.36), "+y", "office"),
    ("loading_dock", (35.8, 29, 0.6), "+y", "dispatch"),
    ("gatehouse", (37, -3, 1.18), "+x", "gatehouse"),
    ("rail", (5.2, 2.59, 0.51), "+x", "guardrails"),
    ("fence", (18, 0, 0.39), "-y", "fence"),
    ("gate_open", (34, -13, 1.3), "+y", "blue_container"),
    ("aisle_clear", (2.9, 6, 0.45), "+y", "fence"),
    ("main_clear", (22, 5, 0.45), "+y", "fence"),
    ("truck_clear", (47.15, 6, 0.45), "+y", "fence"),
    ("front_clear", (2.9, 6.6, 0.45), "+x", "fence"),
    ("rear_clear", (2.9, 54.75, 0.45), "+x", "fence"),
]
# Metric tolerances, set independently of measured results.
MESH_LIMIT_M = 0.15
SIM_LIMIT_M = 0.025
DIRECTIONS = {"+x": (1, 0, 0), "-x": (-1, 0, 0), "+y": (0, 1, 0), "-y": (0, -1, 0)}


def require(ok, message):
    if not ok:
        raise ValueError(message)


def vec(text, n):
    vals = tuple(map(float, text.split()))
    require(len(vals) == n and all(math.isfinite(v) for v in vals), "Invalid vector " + text[:70])
    return vals


def dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def transform(pose, p):
    x, y, z, roll, pitch, angle = pose
    require(roll == pitch == 0, "Only upright instances supported")
    u, v, w = p
    return (
        x + math.cos(angle) * u - math.sin(angle) * v,
        y + math.sin(angle) * u + math.cos(angle) * v,
        z + w,
    )


def model_file(uri):
    require(uri.startswith("model://tm_ip_"), f"Non-local model URI {uri}")
    path = (MODELS / uri[8:]).resolve()
    require(MODELS.resolve() in path.parents and path.exists(), f"Unresolved URI {uri}")
    return path


def verify_texture(path):
    data = path.read_bytes()
    require(data[:8] == b"\x89PNG\r\n\x1a\n", "Not PNG")
    pos = 8
    compressed = bytearray()
    end = False
    while pos < len(data):
        size, kind = struct.unpack(">I4s", data[pos : pos + 8])
        payload = data[pos + 8 : pos + 8 + size]
        crc = struct.unpack(">I", data[pos + 8 + size : pos + 12 + size])[0]
        require(zlib.crc32(kind + payload) == crc, "Bad PNG checksum")
        if kind == b"IHDR":
            require(
                struct.unpack(">IIBBBBB", payload) == (2048, 2048, 8, 2, 0, 0, 0),
                "Unexpected atlas format",
            )
        if kind == b"IDAT":
            compressed.extend(payload)
        if kind == b"IEND":
            end = True
        pos += 12 + size
    require(end and len(zlib.decompress(compressed)) == (2048 * 3 + 1) * 2048, "Incomplete atlas")


def load_dae(path):
    root = ET.parse(path).getroot()
    for e in root.iter():
        e.tag = e.tag.rsplit("}", 1)[-1]
    require(root.tag == "COLLADA" and root.findtext("./asset/up_axis") == "Z_UP", str(path))
    require(float(root.find("./asset/unit").attrib["meter"]) == 1, "Mesh unit mismatch")
    require(
        [e.text for e in root.findall(".//image/init_from")] == ["atlas.png"],
        "Atlas reference " + str(path),
    )
    require(root.find(".//instance_geometry").get("url") == "#mesh", "Bad instance reference")
    mesh = root.find(".//geometry/mesh")
    arrays = {}
    for src in mesh.findall("source"):
        arr = src.find("float_array")
        accessor = src.find("technique_common/accessor")
        stride = int(accessor.get("stride"))
        values = vec(arr.text, int(arr.get("count")))
        require(
            len(values) == int(accessor.get("count")) * stride
            and accessor.get("source") == "#" + arr.get("id"),
            "Bad accessor",
        )
        arrays[src.get("id")] = [values[i : i + stride] for i in range(0, len(values), stride)]
    require(all(0 <= x <= 1 for uv in arrays["uv"] for x in uv), "UV outside atlas")
    require(all(abs(dot(n, n) - 1) < 0.00001 for n in arrays["norm"]), "Invalid normals")
    require(len(mesh.findall("triangles")) == 1, "Expected one material group per asset")
    tris = mesh.find("triangles")
    idx = list(map(int, tris.findtext("p").split()))
    require(len(idx) == 9 * int(tris.get("count")) and min(idx) >= 0, "Invalid index count")
    for i, name in enumerate(("pos", "norm", "uv")):
        require(max(idx[i::3]) < len(arrays[name]), "Out-of-range index in " + str(path))
    return arrays["pos"], [(idx[j], idx[j + 3], idx[j + 6]) for j in range(0, len(idx), 9)]


def load_asset(folder):
    config = ET.parse(folder / "model.config").getroot()
    require(
        config.findtext("sdf") == "model.sdf" and config.find("sdf").get("version") == "1.6",
        str(folder),
    )
    root = ET.parse(folder / "model.sdf").getroot()
    model = root.find("model")
    require(
        model.get("name") == folder.name and model.findtext("static") == "true",
        str(folder) + " must be static",
    )
    require(
        not any(e.tag in ("plugin", "joint", "sensor", "include", "actor") for e in root.iter()),
        "Unexpected active content",
    )
    require(
        len(model.findall("link")) == 1 and len(model.findall(".//visual")) == 1,
        "Unexpected topology",
    )
    require(
        not model.findall("./pose")
        and not model.findall("./link/pose")
        and not model.findall(".//visual/pose"),
        "Unexpected nested offsets",
    )
    require(not model.findall(".//mesh/scale"), "Mesh scale must be 1")
    uri = model.findtext("link/visual/geometry/mesh/uri")
    path = model_file(uri)
    require(path == MODELS / "tm_ip_site" / "meshes" / (folder.name[6:] + ".dae"), str(path))
    verts, faces = load_dae(path)
    coll = []
    for c in model.findall("link/collision"):
        pose = vec(c.findtext("pose"), 6)
        g = c.find("geometry")[0]
        if g.tag == "mesh":
            require(
                len(g) == 1
                and g.findtext("uri") == uri
                and not any(pose)
                and len(model.findall("link/collision")) == 1,
                "Static collision mesh must exactly match its unscaled visual",
            )
            coll.append(("mesh", pose, ()))
            continue
        require(pose[3] == 0 and g.tag in ("box", "cylinder"), "Unexpected collision geometry")
        if g.tag == "box":
            half = tuple(v / 2 for v in vec(g.findtext("size"), 3))
        else:
            radius = float(g.findtext("radius"))
            half = (radius, radius, float(g.findtext("length")) / 2)
        require(all(v > 0 and math.isfinite(v) for v in half), str(c.attrib))
        coll.append((g.tag, pose, half))
    require(coll, "Missing collision " + str(folder))
    return verts, faces, coll


def place_shape(name, instance, desc):
    kind, p, h = desc
    center = transform(instance, p[:3])
    a, b = instance[5] + p[5], p[4]
    c, s, u, v = math.cos(a), math.sin(a), math.cos(b), math.sin(b)
    axes = ((c * u, s * u, -v), (-s, c, 0), (c * v, s * v, u))
    extent = tuple(sum(abs(axis[k]) * half for axis, half in zip(axes, h)) for k in range(3))
    if kind == "cylinder":
        # Project a finite cylinder onto the three world axes. Its circular
        # section has support r*sqrt(1-a_i^2) along direction i.
        extent = tuple(abs(v) * h[2] + h[0] * math.sqrt(max(0.0, 1 - v * v)) for v in axes[2])
    return name, kind, center, h, axes, extent


def collider_range(shape, org, d):
    _, kind, c, h, axes, _ = shape
    delta = tuple(a - b for a, b in zip(org, c))
    if kind == "cylinder":
        # Intersect the infinite tube and the slab bounded by its two end caps.
        px, py, pz = (dot(delta, axis) for axis in axes)
        qx, qy, qz = (dot(d, axis) for axis in axes)
        lo, hi = 0.0, math.inf
        if abs(qz) < 1e-12:
            if abs(pz) > h[2]:
                return math.inf
        else:
            a, b = (-h[2] - pz) / qz, (h[2] - pz) / qz
            lo, hi = max(lo, min(a, b)), min(hi, max(a, b))
        A, B, C = qx * qx + qy * qy, px * qx + py * qy, px * px + py * py - h[0] * h[0]
        if A < 1e-22:
            if C > 0:
                return math.inf
        else:
            disc = B * B - A * C
            if disc < 0:
                return math.inf
            root = math.sqrt(disc)
            lo, hi = max(lo, (-B - root) / A), min(hi, (-B + root) / A)
        return lo if lo <= hi else math.inf
    lo, hi = 0.0, math.inf
    for axis, half in zip(axes, h):
        p, q = dot(delta, axis), dot(d, axis)
        if abs(q) < 1e-9:
            if abs(p) > half:
                return math.inf
            continue
        a, b = (-half - p) / q, (half - p) / q
        lo, hi = max(lo, min(a, b)), min(hi, max(a, b))
        if lo > hi:
            return math.inf
    return lo


def mesh_range(triangles, org, d):
    # Cardinal horizontal rays. Use barycentric inclusion on the other two axes.
    i = 0 if d[0] else 1
    j = 1 - i
    result = (math.inf, "none")
    for name, a, b, c in triangles:
        if org[2] < min(a[2], b[2], c[2]) or org[2] > max(a[2], b[2], c[2]):
            continue
        if org[j] < min(a[j], b[j], c[j]) or org[j] > max(a[j], b[j], c[j]):
            continue
        u, v = b[j] - a[j], b[2] - a[2]
        s, t = c[j] - a[j], c[2] - a[2]
        det = u * t - v * s
        if abs(det) < 1e-12:
            continue
        p, q = org[j] - a[j], org[2] - a[2]
        f, g = (p * t - q * s) / det, (q * u - p * v) / det
        if min(f, g, 1 - f - g) < -1e-7:
            continue
        dist = (a[i] + f * (b[i] - a[i]) + g * (c[i] - a[i]) - org[i]) * d[i]
        if dist > 0:
            result = min(result, (dist, name))
    return result


def verify_zones(shapes, triangles, mesh_colliders=()):
    # Empty bounding envelopes guarantee an empty prism even for rotated parts.
    # Ignore only millimetre-thick pavement paint and the floor in the visual pass.
    boxes = []
    for name, a, b, c in triangles:
        top = max(a[2], b[2], c[2])
        if top <= 0 or (top <= 0.026 and name not in mesh_colliders):
            continue
        boxes.append(
            (
                name,
                min(a[0], b[0], c[0]),
                max(a[0], b[0], c[0]),
                min(a[1], b[1], c[1]),
                max(a[1], b[1], c[1]),
                min(a[2], b[2], c[2]),
                top,
            )
        )
    for key, (left, right, bottom, top, height) in ZONES.items():
        for name, kind, (x, y, z), h, axes, (dx, dy, dz) in shapes:
            if z + dz <= 0 or z - dz >= height:
                continue
            if x + dx > left and x - dx < right and y + dy > bottom and y - dy < top:
                raise ValueError(f"Zone {key} blocked by collision {name} at {(x, y, z)}")
        for name, x0, x1, y0, y1, z0, z1 in boxes:
            if x1 > left and x0 < right and y1 > bottom and y0 < top and z0 < height:
                raise ValueError(
                    f"Zone {key} intersects visual envelope {name} {(x0, x1, y0, y1, z0, z1)}"
                )


def validate():
    root = ET.parse(WORLD).getroot()
    world = root.find("world")
    require(
        root.get("version") == "1.6" and world.get("name") == "industrial_park", "World format/name"
    )
    require(
        not any(e.tag in ("model", "actor", "plugin", "sensor", "joint") for e in world.iter()),
        "Unexpected world elements",
    )
    require(
        world.find("physics").get("type") == "ode"
        and float(world.findtext("physics/max_step_size")) == 0.001
        and float(world.findtext("physics/real_time_update_rate")) == 1000,
        "Unexpected step or rate",
    )
    verify_texture(MODELS / "tm_ip_site" / "meshes" / "atlas.png")
    assets, poses, shapes, triangles = {}, {}, [], []
    uses = Counter()
    mesh_colliders = set()
    for item in world.findall("include"):
        name = item.findtext("name")
        require(name not in poses and re.fullmatch("[a-z0-9_]+", name), "Invalid or duplicate name")
        pose = vec(item.findtext("pose"), 6)
        poses[name] = pose
        folder = model_file(item.findtext("uri"))
        if folder not in assets:
            assets[folder] = load_asset(folder)
        uses[folder.name[6:]] += 1
        verts, faces, coll = assets[folder]
        if coll[0][0] == "mesh":
            mesh_colliders.add(name)
        else:
            shapes.extend(place_shape(name, pose, c) for c in coll)
        v = [transform(pose, p) for p in verts]
        triangles.extend((name, v[a], v[b], v[c]) for a, b, c in faces)
    require(
        {
            "site",
            "warehouse_a",
            "warehouse_b",
            "dispatch",
            "office",
            "entry",
            "gatehouse",
            "truck",
            "forklift",
            "blue_container",
            "white_container",
            "red_container",
            "pallets",
            "freight",
            "jack",
            "guardrails",
            "fence",
        }.issubset(uses),
        "Missing asset family",
    )
    with open(ROOT / "assets.csv", encoding="utf-8") as f:
        records = {r["asset"]: r for r in csv.DictReader(f)}
    require(set(records) == set(uses) | {"atlas.png"}, "Asset inventory mismatch")
    for folder, (v, f, c) in assets.items():
        key = folder.name[6:]
        record = records[key]
        require(
            record["license"] == "CC0-1.0"
            and record["version"] == "1.1"
            and [int(record[n]) for n in ["triangles", "collisions", "instances"]]
            == [len(f), len(c), uses[key]],
            "Asset metadata mismatch for " + key,
        )
    mesh_faces = [t for t in triangles if t[0] in mesh_colliders]
    count = len(shapes) + len(mesh_colliders)
    # Bound both the unique DAE geometry and cost across repeated static instances.
    mesh_budget = sum(len(f) for _, f, c in assets.values() if c[0][0] == "mesh")
    require(
        len(triangles) <= 110000
        and count <= 800
        and mesh_budget <= 20000
        and len(mesh_faces) <= 52000,
        "Scene budget exceeded",
    )
    floors = [s for s in shapes if s[0] == "site"]
    require(
        len(floors) == 1 and abs(floors[0][2][2] + floors[0][3][2]) < 1e-6, "Floor must be at z=0"
    )
    _, _, (fx, fy, _), (hx, hy, _), _, _ = floors[0]
    for zone, (x0, x1, y0, y1, h) in ZONES.items():
        require(
            fx - hx <= x0 < x1 <= fx + hx and fy - hy <= y0 < y1 <= fy + hy,
            "No floor under " + zone,
        )
    verify_zones(shapes, triangles, mesh_colliders)
    rays = {}
    for label, org, angle, expected in PROBES:
        d = DIRECTIONS[angle]
        dist, collider = min((collider_range(shape, org, d), shape[0]) for shape in shapes)
        dist, collider = min((dist, collider), mesh_range(mesh_faces, org, d))
        visual, model = mesh_range(triangles, org, d)
        require(
            collider == model == expected
            and 0.02 < dist < 80
            and abs(dist - visual) <= MESH_LIMIT_M,
            f"{label}: expected {expected}, collision {collider} {dist}, visual {model} {visual}",
        )
        rays[label] = {
            "origin": org,
            "direction": angle,
            "target": expected,
            "collision_m": round(dist, 6),
            "mesh_m": round(visual, 6),
            "mesh_error_m": round(abs(dist - visual), 6),
        }
    return {
        "status": "PASS",
        "world": world.get("name"),
        "meshes": len(assets),
        "instances": len(poses),
        "triangles": len(triangles),
        "colliders": count,
        "primitives": len(shapes),
        "static_mesh_colliders": sorted(mesh_colliders),
        "collision_mesh_triangles": len(mesh_faces),
        "unique_collision_mesh_triangles": mesh_budget,
        "atlas": "2048x2048 RGB, PNG CRC/size checked",
        "zones": ZONES,
        "rays": rays,
        "max_mesh_error_m": max(v["mesh_error_m"] for v in rays.values()),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--json", action="store_true")
    args = parser.parse_args()
    data = validate()
    if args.json:
        print(json.dumps(data, indent=2, allow_nan=False))
        return
    print(
        "PASS | {meshes} meshes | {instances} static instances | {triangles} triangles | {colliders} colliders".format(
            **data
        )
    )
    print(
        "PASS | {} clear prisms | {} visual/collision rays | worst difference {:.3f} m".format(
            len(ZONES), len(PROBES), data["max_mesh_error_m"]
        )
    )


if __name__ == "__main__":
    main()
