#!/usr/bin/env python3
"""Optional Classic ray vs gpu_ray comparison on a private X11-enabled server."""

import json
import math
import os
import re
import tempfile
import time
from pathlib import Path
from statistics import median
from xml.etree import ElementTree as ET

from check import MESH_LIMIT_M, require, validate
from probe import GZ_TOPIC, call, simulation, with_pool

# Each group uses a separate private server. All sensors are fixed in world coordinates.
STATIONS = {
    "ground_routes": {
        "a1": (2.85, 19.3, 0.68),
        "main": (22, 23.1, 0.62),
        "dock": (39, 27.6, 0.57),
        "road": (47, 12.4, 0.62),
        "start": (5.2, 0.5, 0.55),
    },
    "low_and_mid": {
        "ground": (10, 6, 0.32),
        "aisle2": (3.3, 37, 1.22),
        "road2": (20.7, 38, 1.67),
        "cargo": (37.5, 21.3, 0.85),
    },
    "perimeter_and_high": {
        "office": (47, 24.5, 1.6),
        "elevated": (4.7, 28, 3.4),
        "high": (39, 21.8, 5.76),
        "gate": (34, -2, 1.24),
    },
}
KINDS = ("ray", "gpu_ray")
MAX_RANGE = 80.0
UNIQUE = 720
MODEL = "tm_park_sweep"


def rig(temp, stations):
    root = ET.Element("sdf", version="1.6")
    model = ET.SubElement(root, "model", name=MODEL)
    ET.SubElement(model, "static").text = "true"
    link = ET.SubElement(model, "link", name="fixed")
    for key, pos in stations.items():
        for kind in KINDS:
            sensor = ET.SubElement(link, "sensor", name=key + "_" + kind, type=kind)
            ET.SubElement(sensor, "pose").text = " ".join(map(str, pos)) + " 0 0 0"
            ET.SubElement(sensor, "always_on").text = "true"
            ET.SubElement(sensor, "update_rate").text = "3"
            ET.SubElement(sensor, "visualize").text = "false"
            ray = ET.SubElement(sensor, "ray")
            horizontal = ET.SubElement(ET.SubElement(ray, "scan"), "horizontal")
            for field, value in (
                ("samples", str(UNIQUE + 1)),
                ("resolution", "1"),
                ("min_angle", "-3.14159265"),
                ("max_angle", "3.14159265"),
            ):
                ET.SubElement(horizontal, field).text = value
            interval = ET.SubElement(ray, "range")
            for field, value in (("min", "0.05"), ("max", str(MAX_RANGE)), ("resolution", ".001")):
                ET.SubElement(interval, field).text = value
    path = temp / "scan.sdf"
    ET.ElementTree(root).write(path, encoding="utf-8", xml_declaration=True)
    return path


def collect(temp, env, stations):
    call(env, "gz", "model", "-m", MODEL, "-f", rig(temp, stations))
    ids = [k + "_" + kind for k in stations for kind in KINDS]

    def topic(label):
        return GZ_TOPIC + MODEL + "/fixed/" + label + "/scan"

    for _ in range(25):
        found = set(call(env, "gz", "topic", "-l").splitlines())
        if all(topic(k) in found for k in ids):
            break
        time.sleep(0.35)
    else:
        raise RuntimeError(
            "Missing X11/GL context or scan topics: "
            + str([k for k in ids if topic(k) not in found])
        )

    def capture(label):
        frames = []
        angles = set()
        for _ in range(2):
            raw = call(env, "gz", "topic", "-e", topic(label), "-d", "2", timeout=16)
            for chunk in raw.split("scan {")[1:]:
                values = [float(v) for v in re.findall(r"^\s*ranges:\s*(\S+)", chunk, re.MULTILINE)]
                if len(values) == UNIQUE + 1:
                    a = tuple(
                        float(
                            re.search(r"^\s*" + field + r":\s*(\S+)", chunk, re.MULTILINE).group(1)
                        )
                        for field in ("angle_min", "angle_step")
                    )
                    require(
                        abs(a[0] + math.pi) < 1e-4 and abs(a[1] * UNIQUE - math.tau) < 1e-4,
                        "Unexpected scan angle",
                    )
                    angles.add(a)
                    require(all(v > 0 for v in values), "Missing or invalid range: " + label)
                    # Positive infinity means no hit. -pi and +pi duplicate a direction.
                    frames.append([min(MAX_RANGE, v) for v in values[:-1]])
            if len(frames) >= 2:
                break
        require(len(frames) >= 2, "Insufficient complete frames: " + label)
        values = [round(median(seq), 6) for seq in zip(*frames)]
        require(len(values) == UNIQUE and min(values) < MAX_RANGE, "Empty scan: " + label)
        require(len(angles) == 1, "Inconsistent scan angles")
        return label, (len(frames), values, angles.pop())

    return dict(with_pool(capture, ids, workers=2))


def summary(errors):
    ordered = sorted(errors)
    fields = {
        f"p{q}_m": round(ordered[math.ceil(len(ordered) * q / 100) - 1], 6) for q in (90, 95, 99)
    }
    return dict(
        directions=len(errors),
        within_15cm=sum(x <= MESH_LIMIT_M for x in errors),
        over_1m=sum(x > 1 for x in errors),
        median_m=round(median(ordered), 6),
        max_m=round(ordered[-1], 6),
        **fields,
    )


def main():
    world = validate()
    require(
        bool(os.getenv("DISPLAY")),
        "Requires a working X11 display and OpenGL. For a headless CPU test use ./run.sh verify",
    )
    runs = {}
    all_errors = []
    for group, stations in STATIONS.items():
        run = {"sensors": {}}
        with tempfile.TemporaryDirectory(prefix="tm-park-scan-") as folder:
            temp = Path(folder)
            with simulation(temp, run, render=True) as env:
                data = collect(temp, env, stations)
        group_errors = []
        for key, pos in stations.items():
            n, cpu, angles = data[key + "_ray"]
            m, gpu, gpu_angles = data[key + "_gpu_ray"]
            require(angles == gpu_angles, "CPU and rendered scan angle mismatch")
            errors = [round(abs(x - y), 6) for x, y in zip(cpu, gpu)]
            group_errors.extend(errors)
            i = errors.index(max(errors))
            run["sensors"][key] = {
                "origin_m": pos,
                "frames_ray": n,
                "frames_gpu_ray": m,
                "angle_min_rad": angles[0],
                "angle_step_rad": angles[1],
                "summary": summary(errors),
                "worst_azimuth_deg": -180 + 360 * i / UNIQUE,
                "both_at_range_limit": sum(x == y == MAX_RANGE for x, y in zip(cpu, gpu)),
                "one_at_range_limit": sum(
                    (x == MAX_RANGE) != (y == MAX_RANGE) for x, y in zip(cpu, gpu)
                ),
                "ray_m": cpu,
                "gpu_ray_m": gpu,
            }
        run["summary"] = summary(group_errors)
        runs[group] = run
        all_errors.extend(group_errors)
    report = {
        "world": world["world"],
        "entry": "run.sh server",
        "diagnostic": "ray vs gpu_ray, fixed poses",
        "min_range_m": 0.05,
        "limit_m": MAX_RANGE,
        "rate_hz": 3,
        "start_deg": -180,
        "step_deg": 360 / UNIQUE,
        "statistic": "Frame median, no return capped at 80 m, duplicate +pi discarded",
        "per_direction_tolerance_m": MESH_LIMIT_M,
        "summary": summary(all_errors),
        "groups": runs,
    }
    print(json.dumps(report, ensure_ascii=False, allow_nan=False))


if __name__ == "__main__":
    main()
