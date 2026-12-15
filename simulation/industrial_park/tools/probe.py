#!/usr/bin/env python3
"""Isolated Classic 11 server tests for this park. No ROS, vehicle or autopilot is loaded."""

import argparse
import concurrent.futures
import json
import math
import os
import platform
import re
import shutil
import signal
import socket
import statistics
import subprocess
import tempfile
import time
from contextlib import contextmanager
from pathlib import Path
from xml.etree import ElementTree as ET

from check import MESH_LIMIT_M, PROBES, ROOT, SIM_LIMIT_M, WORLD, require, validate

GZ_TOPIC = "/gazebo/industrial_park/"
RUN = ROOT / "run.sh"
WARMUP_S = 5
SAMPLE_S = 30


def free_port():
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
        sock.bind(("127.0.0.1", 0))
        return sock.getsockname()[1]


def call(env, *args, timeout=15):
    proc = subprocess.run(
        list(map(str, args)),
        env=env,
        capture_output=True,
        check=False,
        text=True,
        timeout=timeout,
    )
    if proc.returncode != 0:
        raise RuntimeError(
            f"{args[0:2]} exit {proc.returncode} {proc.stderr[-1200:]} {proc.stdout[-300:]}"
        )
    return proc.stdout


def with_pool(fn, items, workers=4):
    with concurrent.futures.ThreadPoolExecutor(max_workers=workers) as pool:
        return list(pool.map(fn, items))


@contextmanager
def simulation(temp, info, render=False):
    """Use a private loopback master and temporary HOME even when a simulator is already running."""
    for command in ("gzserver", "gz"):
        require(shutil.which(command), f"Requires Gazebo Classic 11: missing {command}")
    env = os.environ.copy()
    if render:
        # Keep the X11 cookie path valid after replacing HOME with an empty test home.
        env.setdefault("XAUTHORITY", str(Path.home() / ".Xauthority"))
    else:
        env.pop("DISPLAY", None)
        env.pop("WAYLAND_DISPLAY", None)
    port = free_port()
    env.update(
        {
            "HOME": str(temp),
            "GAZEBO_MASTER_URI": f"http://127.0.0.1:{port}",
            "GAZEBO_IP": "127.0.0.1",
            "IGN_IP": "127.0.0.1",
            "IGN_PARTITION": f"tm_park_{port}",
            "TM_PARK_PORT": str(port),
            "GAZEBO_MODEL_PATH": str(ROOT / "models"),
            "GAZEBO_MODEL_DATABASE_URI": "",
            "ALSOFT_DRIVERS": "null",
            "LC_ALL": "C",
        }
    )
    checked = call(env, "gz", "sdf", "-k", WORLD, timeout=40)
    require("Check complete" in checked, "SDF parser did not confirm the world")
    info["sdf"] = checked.strip()
    logfile = temp / "server.log"
    start = time.monotonic()
    with logfile.open("w") as log:
        server = subprocess.Popen(
            [str(RUN), "server"],
            env=env,
            stdout=log,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )
        try:
            until = start + 45
            time.sleep(0.85)
            while time.monotonic() < until:
                if server.poll() is not None:
                    raise RuntimeError(
                        "Server stopped during launch: "
                        + logfile.read_text(errors="replace")[-1300:]
                    )
                try:
                    topics = call(env, "gz", "topic", "-l", timeout=6)
                    if GZ_TOPIC + "world_stats" in topics:
                        break
                except (OSError, RuntimeError, subprocess.TimeoutExpired):
                    pass
                time.sleep(0.25)
            else:
                raise RuntimeError("The private industrial_park master did not become ready")
            require(server.poll() is None, "The private server failed to start")
            info["ready_wall_s"] = round(time.monotonic() - start, 3)
            yield env
        finally:
            if server.poll() is None:
                server.send_signal(signal.SIGINT)
                try:
                    server.wait(timeout=12)
                except subprocess.TimeoutExpired:
                    server.terminate()
                    try:
                        server.wait(timeout=6)
                    except subprocess.TimeoutExpired:
                        server.kill()
                        server.wait()
            data = re.sub(r"\x1b\[[0-9;]*m", "", logfile.read_text(errors="replace"))
            version = re.search(r"simulator, version ([\d.]+)", data)
            if not version or not version.group(1).startswith("11."):
                raise RuntimeError("Expected Gazebo Classic 11. Server log: " + data[-1200:])
            info["gazebo_version"] = version.group(1)
            info["server_exit"] = server.returncode
            info["headless_display_warning"] = "Can't open display" in data
            if render:
                require(not info["headless_display_warning"], "Can't open X11 display")
                ogre = temp / ".gazebo" / "ogre.log"
                if ogre.is_file():
                    lines = ogre.read_text(errors="replace").splitlines()
                    info["renderer"] = next(
                        (
                            l.split("GL_RENDERER =")[-1].strip()
                            for l in lines
                            if "GL_RENDERER =" in l
                        ),
                        "unspecified",
                    )
                    info["atlas_loads"] = sum("Texture:" in l and "atlas.png" in l for l in lines)
            errors = [
                line
                for line in data.splitlines()
                if ("[Err]" in line and "Can't open display" not in line)
                or re.search(
                    "Unable to find uri|Unable to load mesh|Missing model.config|File or path does not exist",
                    line,
                    re.IGNORECASE,
                )
            ]
            require(not errors, "Unexpected gzserver errors: " + "\n".join(errors[:8]))
            require(
                server.returncode in (0, -signal.SIGINT),
                f"Unexpected gzserver exit {server.returncode}",
            )


def sensors(temp):
    sdf = ET.Element("sdf", version="1.6")
    model = ET.SubElement(sdf, "model", name="tm_ray_check")
    ET.SubElement(model, "static").text = "true"
    link = ET.SubElement(model, "link", name="scanner")
    yaw = {"+x": 0, "-x": math.pi, "+y": math.pi / 2, "-y": -math.pi / 2}
    for label, (x, y, z), angle, target in PROBES:
        sensor = ET.SubElement(link, "sensor", type="ray", name=label)
        ET.SubElement(sensor, "pose").text = f"{x} {y} {z} 0 0 {yaw[angle]}"
        for field, value in (("always_on", "true"), ("update_rate", "5"), ("visualize", "false")):
            ET.SubElement(sensor, field).text = value
        ray = ET.SubElement(sensor, "ray")
        h = ET.SubElement(ET.SubElement(ray, "scan"), "horizontal")
        for field, value in [
            ("samples", "3"),
            ("resolution", "1"),
            ("min_angle", "-0.003"),
            ("max_angle", "0.003"),
        ]:
            ET.SubElement(h, field).text = value
        interval = ET.SubElement(ray, "range")
        for field, value in [("min", "0.02"), ("max", "80"), ("resolution", "0.001")]:
            ET.SubElement(interval, field).text = value
    path = temp / "ray_check.sdf"
    ET.ElementTree(sdf).write(path, encoding="utf-8", xml_declaration=True)
    return path


def verify_scans(temp, env, reference):
    call(env, "gz", "model", "-m", "tm_ray_check", "-f", sensors(temp))
    ids = list(reference)

    def topic(label):
        return GZ_TOPIC + "tm_ray_check/scanner/" + label + "/scan"

    for _ in range(20):
        available = set(call(env, "gz", "topic", "-l").splitlines())
        if all(topic(label) in available for label in ids):
            break
        time.sleep(0.25)
    else:
        raise RuntimeError(
            "Missing scan topics: " + str([label for label in ids if topic(label) not in available])
        )

    def scan(label):
        ideal = reference[label]
        frames = []
        for attempt in range(2):
            raw = call(env, "gz", "topic", "-e", topic(label), "-d", "1", timeout=10)
            for chunk in raw.split("scan {")[1:]:
                ranges = re.findall(r"^\s*ranges:\s*(\S+)", chunk, re.MULTILINE)
                if len(ranges) == 3:
                    frames.append(float(ranges[1]))
            if len(frames) >= 2:
                break
        require(
            len(frames) >= 2 and all(math.isfinite(x) for x in frames),
            f"{label}: insufficient scan data {frames}",
        )
        errors = [abs(v - ideal["collision_m"]) for v in frames]
        require(max(errors) < SIM_LIMIT_M, f"{label}: sensor {frames} expected {ideal}")
        visual_error = max(abs(v - ideal["mesh_m"]) for v in frames)
        require(visual_error < MESH_LIMIT_M, f"{label}: mesh/sensor discrepancy {visual_error}")
        return label, dict(
            ideal,
            frames=len(frames),
            measured_m=round(statistics.median(frames), 6),
            max_collision_error_m=round(max(errors), 6),
            max_visual_error_m=round(visual_error, 6),
        )

    scans = dict(with_pool(scan, ids))
    call(env, "gz", "model", "-m", "tm_ray_check", "-d")
    return scans


def check_drop(temp, env):
    # A light 12 cm box has three equal diagonal moments m*a^2/6. The sensor rig was removed.
    path = temp / "drop.sdf"
    path.write_text(
        """<sdf version="1.6"><model name="tm_box"><static>false</static><link name="test">
    <inertial><mass>0.5</mass><inertia><ixx>0.0012</ixx><iyy>0.0012</iyy><izz>0.0012</izz></inertia></inertial>
    <collision name="box"><geometry><box><size>0.12 0.12 0.12</size></box></geometry></collision>
    </link></model></sdf>""",
        encoding="utf-8",
    )
    sites = [
        ("floor", 0, 0, 0),
        ("container", 33.4, 16.48, 2.59),
        ("dock", 33.4, 34.2, 1.2),
        ("truck", 50.83, 14.45, 3.627),
    ]

    def spawn(site):
        n, x, y, h = site
        call(env, "gz", "model", "-m", "tm_drop_" + n, "-f", path, "-x", x, "-y", y, "-z", h + 0.76)

    for site in sites:
        spawn(site)
    time.sleep(1.3)

    def pose(site):
        n, x, y, h = site
        values = [float(v) for v in call(env, "gz", "model", "-m", "tm_drop_" + n, "-p").split()]
        require(
            len(values) == 6 and math.dist(values[:3], [x, y, h + 0.06]) < 0.017,
            f"{n}: test box missed expected support at z={h} ({values})",
        )
        return n, {
            "expected_center_m": round(h + 0.06, 4),
            "settled_center_m": values[2],
            "x": x,
            "y": y,
        }

    result = dict(pose(s) for s in sites)
    for name in result:
        call(env, "gz", "model", "-m", "tm_drop_" + name, "-d")
    return result


def measure(env):
    time.sleep(WARMUP_S)
    raw = call(env, "gz", "stats", "-p", "-d", SAMPLE_S, timeout=SAMPLE_S + 18)
    rows = []
    for line in raw.splitlines():
        values = [v.strip() for v in line.split(",")]
        if len(values) != 4 or values[-1] not in ("T", "F"):
            continue
        require(values[-1] == "F", "Paused simulation during sample")
        rows.append(tuple(map(float, values[:3])))
    require(len(rows) >= 40, "Missing statistics samples")
    dt_sim = rows[-1][1] - rows[0][1]
    dt_real = rows[-1][2] - rows[0][2]
    require(dt_real >= SAMPLE_S * 0.8 and dt_sim > 0, "Incomplete timing window")
    return {
        "scope": "static world only, no GUI, test probes or vehicles under control",
        "physics": "ODE",
        "step_s": 0.001,
        "target_hz": 1000,
        "warmup_wall_s": WARMUP_S,
        "requested_wall_s": SAMPLE_S,
        "samples": len(rows),
        "delta_sim_s": round(dt_sim, 6),
        "delta_wall_s": round(dt_real, 6),
        "rtf_from_deltas": round(dt_sim / dt_real, 6),
        "median_reported_rtf": statistics.median(v[0] for v in rows),
        "columns": ["gz_stats_rtf", "simulation_s", "wall_s"],
        "raw": rows,
    }


def verify_models(env):
    names = [
        "site",
        "warehouse_a",
        "warehouse_b",
        "dispatch",
        "office",
        "gatehouse",
        "entry",
        "truck",
        "forklift",
        "blue_container",
        "red_container",
        "white_container",
        "freight_00",
        "pallets_00",
        "guardrails",
        "fence",
    ]

    def query(n):
        record = call(env, "gz", "model", "-m", n, "-i")
        require(
            f'name: "{n}"' in record and "is_static: true" in record and "collision {" in record,
            "Missing or dynamic body " + n,
        )
        return n

    # Model queries share a request/reply channel. Serialize to avoid reply races.
    return [query(name) for name in names]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=["measure", "verify"])
    args = parser.parse_args()
    reference = validate()
    out = {
        "mode": args.mode,
        "world": reference["world"],
        "entry": "run.sh server",
        "platform": platform.system() + " " + platform.release() + " " + platform.machine(),
        "logical_cpus_visible": len(os.sched_getaffinity(0))
        if hasattr(os, "sched_getaffinity")
        else os.cpu_count(),
        "world_static_instances": reference["instances"],
    }
    with tempfile.TemporaryDirectory(prefix="tm-park-") as folder:
        temp = Path(folder)
        with simulation(temp, out) as env:
            if args.mode == "measure":
                out["timing"] = measure(env)
            else:
                out["static_models_sampled"] = verify_models(env)
                out["cpu_rays"] = verify_scans(temp, env, reference["rays"])
                out["worst_visual_error_m"] = max(
                    r["max_visual_error_m"] for r in out["cpu_rays"].values()
                )
                out["worst_collision_error_m"] = max(
                    r["max_collision_error_m"] for r in out["cpu_rays"].values()
                )
                out["drops"] = check_drop(temp, env)
    out["status"] = "PASS"
    print(json.dumps(out, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
