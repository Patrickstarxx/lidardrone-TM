#!/usr/bin/env python3
"""Compare saved Classic ring scans against direct intersections with the visual DAE triangles."""

import argparse
import json
import math
from pathlib import Path
from xml.etree import ElementTree as ET

from check import ROOT, WORLD, load_asset, model_file, require, transform, vec
from sweep import MAX_RANGE, STATIONS, UNIQUE, summary


def triangles():
    cache = {}
    for item in ET.parse(WORLD).findall("world/include"):
        name = item.findtext("name")
        folder = model_file(item.findtext("uri"))
        if folder not in cache:
            cache[folder] = load_asset(folder)
        vertices, faces, _ = cache[folder]
        pose = vec(item.findtext("pose"), 6)
        world = [transform(pose, p) for p in vertices]
        for i, j, k in faces:
            yield name, world[i], world[j], world[k]


def section(mesh, origin):
    """Cut both sides of every non-coplanar triangle with the sensor's horizontal plane."""
    ox, oy, oz = origin
    for name, a, b, c in mesh:
        lowest, highest = min(a[2], b[2], c[2]), max(a[2], b[2], c[2])
        if lowest == highest or not lowest <= oz <= highest:
            continue
        # At a shoulder or rim exactly at sensor height, include both the lower
        # and upper part's edges. Ignore isolated vertices with no segment.
        if oz == highest:
            rim = [(p[0] - ox, p[1] - oy) for p in (a, b, c) if p[2] == oz]
            if len(rim) == 2:
                (x, y), (s, t) = rim
                yield (x, y, s - x, t - y, x * t - y * s, name)
            continue
        points = []
        for p, q in ((a, b), (b, c), (c, a)):
            if (p[2] <= oz) == (q[2] <= oz):
                continue
            u = (oz - p[2]) / (q[2] - p[2])
            points.append((p[0] - ox + u * (q[0] - p[0]), p[1] - oy + u * (q[1] - p[1])))
        (x, y), (s, t) = points
        yield (x, y, s - x, t - y, x * t - y * s, name)


def first_hit(segments, angle):
    """2D ray/segment intersection. Reject hits outside the instrument's range."""
    dx, dy = math.cos(angle), math.sin(angle)
    nearest, model = MAX_RANGE, "range_limit"
    for x, y, u, v, numerator, tag in segments:
        det = dx * v - dy * u
        if abs(det) < 1e-12:
            continue
        r = numerator / det
        if 0.05 <= r < nearest and -1e-7 <= (x * dy - y * dx) / det <= 1 + 1e-7:
            nearest, model = r, tag
    return round(nearest, 6), model


def compare(source):
    require(
        source["limit_m"] == MAX_RANGE and source["world"] == "industrial_park", "Unexpected scan"
    )
    mesh = list(triangles())
    cpu_errors = []
    render_errors = []
    stations = {}
    mismatches = []
    for group, positions in STATIONS.items():
        for name, origin in positions.items():
            data = source["groups"][group]["sensors"][name]
            require(tuple(data["origin_m"]) == origin, "Origin mismatch")
            cpu = data["ray_m"]
            gpu = data["gpu_ray_m"]
            amin = data["angle_min_rad"]
            step = data["angle_step_rad"]
            require(len(cpu) == len(gpu) == UNIQUE, "Incomplete scan")
            segments = list(section(mesh, origin))
            local_cpu = []
            local_render = []
            for i, (x, y) in enumerate(zip(cpu, gpu)):
                hit, tag = first_hit(segments, amin + i * step)
                ce = round(abs(x - hit), 6)
                ge = round(abs(y - hit), 6)
                local_cpu.append(ce)
                local_render.append(ge)
                if max(ce, ge, abs(x - y)) > 1.0:
                    mismatches.append(
                        {
                            "station": name,
                            "index": i,
                            "nominal_deg": -180 + 360 * i / UNIQUE,
                            "mesh_model": tag,
                            "mesh_m": hit,
                            "ray_m": x,
                            "gpu_ray_m": y,
                        }
                    )
            stations[name] = {"ray_mesh": summary(local_cpu), "gpu_mesh": summary(local_render)}
            cpu_errors.extend(local_cpu)
            render_errors.extend(local_render)
    return {
        "reference": "DAE triangle slices, two-sided, coplanar faces omitted, 80 m cap",
        "ray_mesh": summary(cpu_errors),
        "gpu_mesh": summary(render_errors),
        "stations": stations,
        "any_pair_over_1m": mismatches,
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scan", type=Path, default=ROOT / "evidence" / "sweep.json")
    args = parser.parse_args()
    data = json.loads(args.scan.read_text(encoding="utf-8"))
    print(json.dumps(compare(data), indent=2, allow_nan=False))
