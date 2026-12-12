"""Read-only offline replay for the delivery simulator. Python 3.8+."""
import argparse
import bisect
import contextlib
import csv
import hashlib
import io
import json
import math
from pathlib import Path
import re
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "avoidance"))
import verify
import scene

ROOT = "/delivery_sim/"
GOAL = ROOT + "goal"
COMMAND = ROOT + "mavros/setpoint_raw/local"
PLAN = ROOT + "planned"
GROUND = "/delivery/robot_arrived"
ODOM = ROOT + "estimated/odom"
CLOUD = ROOT + "estimated/cloud"


def check(condition, message):
    if not condition:
        raise ValueError(message)


def digest(data):
    return hashlib.sha256(data).hexdigest()


def parse(text):
    return json.loads(text, parse_float=lambda x: number(float(x)), parse_constant=number)


def fingerprint(obj):
    return digest(json.dumps(obj, sort_keys=True, allow_nan=False).encode())


def number(x):
    check(type(x) in (float, int) and math.isfinite(x), "invalid number")
    return x


def xyz(values):
    check(isinstance(values, (list, tuple)) and len(values) == 3, "expected XYZ")
    return tuple(map(number, values))


def distance(p, box):
    q = [abs(x-c)-s/2 for x, c, s in zip(p, box["center"], box["size"])]
    return math.hypot(*(max(x, 0) for x in q)) + min(max(q), 0)


def errors(actual, other, skew):
    times = [t for t, _ in actual]
    values = []
    for t, p in other:
        i = bisect.bisect_left(times, t)
        ts, point = min(actual[max(0, i-1):i+1], key=lambda a: abs(a[0]-t))
        if abs(ts-t) <= skew:
            values.append(math.dist(point, p))
    return dict(pairs=len(values), unmatched=len(other)-len(values),
                rmse_m=math.sqrt(sum(x*x for x in values)/len(values)) if values else None,
                max_m=max(values, default=None))


def baseline(folder, result, report):
    result.update(type="truth_known_baseline", ground="none", clock="wall_monotonic",
                  revision=None, controller="mission.py", frame="world",
                  config=dict(center=scene.CENTER, size=scene.SIZE, goal=scene.GOAL,
                              radius_m=scene.RADIUS, clearance_m=scene.MARGIN,
                              arrival_m=scene.TOL, limit_s=scene.LIMIT, hold_s=1))
    for key in ("end_gap_s", "elapsed_s", "arrival_error_m", "min_clearance_m",
                "planned_min_clearance_m"):
        if report.get(key) is not None:
            result["metrics"][key] = number(report[key])
        else:
            result["missing"].append(key)
    for name in ("actual.csv", "planned.csv"):
        if not (folder/name).is_file():
            result["missing"].append(name)
    check(report["pass"] is True, report.get("reason") or "baseline failed")
    verify.geometry_tests()
    with contextlib.redirect_stdout(io.StringIO()):
        verify.verify(folder)
    tracks = []
    for name in ("actual", "planned"):
        with (folder/(name+".csv")).open() as f:
            tracks.append([(float(r["elapsed_s"]), tuple(float(r[k]) for k in "xyz"))
                           for r in csv.DictReader(f)])
    result["metrics"]["tracking"] = errors(*tracks, skew=0.1)


def read_track(path, cfg, boxes):
    rows, margins = [], []
    with path.open() as f:
        reader = csv.reader(f)
        header = next(reader, [])
        check(header in (["elapsed_s", "x", "y", "z"],
                         ["elapsed_s", "x", "y", "z", "clearance_m"]), path.name+" schema")
        for row in reader:
            check(len(row) == len(header), path.name+" column count")
            t, x, y, z, *logged = map(float, row)
            p = xyz((x, y, z))
            check(0 <= number(t) <= cfg["limit_s"] and
                  (not rows or 0 < t-rows[-1][0] <= cfg["max_gap_s"]+1e-9),
                  path.name+" time or gap")
            rows.append((t, p))
            margin = min(distance(p, box) for box in boxes)-cfg["radius_m"]
            if logged:
                check(math.isclose(margin, logged[0], abs_tol=1e-5), path.name+" clearance")
            margins.append(margin)
    check(len(rows) >= 2, path.name+" too short")
    return rows, min(margins)


def provenance(graph, events, m, end, plan, cfg):
    nav, ctrl, ego = (m[k] for k in ("dispatch", "tracker", "planner"))
    for node, exe in ((nav, "offb_NAV"), (ctrl, "cxr_egoctrl_v1")):
        info = graph["nodes"][node]
        check(Path(info["exe"]).name == exe and node.split("/")[-1] == exe
              and re.fullmatch("[a-f0-9]{64}", info["sha256"]), "controller identity "+exe)
    pubs, subs = graph["publishers"], graph["subscribers"]
    check(pubs[GOAL] == [nav] and pubs[COMMAND] == [ctrl] and
          nav == ROOT+"offb_NAV" and ctrl == ROOT+"cxr_egoctrl_v1" and ego in subs[GOAL] and ctrl in subs[PLAN],
          "controller graph")
    sensor = m["type"] == "sensor_full"
    inputs = [ODOM, CLOUD] if sensor else [ROOT+"truth", ROOT+"obstacle"]
    for topic in inputs:
        check(ego in subs[topic] and pubs[topic], "planner input "+topic)
    check(ctrl in subs[inputs[0]] and pubs[PLAN], "tracker input")
    if sensor:
        for topic in (ROOT+"truth", ROOT+"obstacle"):
            check(not {ego, ctrl}.intersection(subs.get(topic, [])), "fixture subscribed by planner")
    previous = 0
    observed = {}
    for e in events:
        t, topic, source = number(e["elapsed_s"]), e["topic"], e["callerid"]
        check(previous <= t <= end and source in pubs[topic], "event time or publisher")
        previous = t
        observed.setdefault(topic, []).append(e)
    dispatch = observed[GOAL][0]["elapsed_s"]
    check(dispatch <= plan[0][0] and observed[GOAL][0]["frame"] == "world"
          and math.dist(xyz(observed[GOAL][0]["value"]), xyz(m["goal"])) <= 1e-5,
          "dispatch timing, frame or target")
    commands = [e["elapsed_s"] for e in observed[COMMAND] if e["elapsed_s"] >= plan[0][0]]
    check(commands and commands[0]-plan[0][0] <= cfg["max_gap_s"]
          and commands[-1] >= plan[-1][0]-cfg["max_gap_s"]
          and all(b-a <= cfg["max_gap_s"] for a, b in zip(commands, commands[1:])),
          "tracker output coverage")
    if sensor:
        for topic, frame in ((ROOT+"sensors/points", "lidar_link"),
                             (ROOT+"sensors/imu", "imu_link"), (ODOM, "world"), (CLOUD, "world")):
            samples = observed[topic]
            check(len(samples) >= 2 and all(e["frame"] == frame for e in samples)
                  and samples[0]["elapsed_s"] <= cfg["max_gap_s"]
                  and end-samples[-1]["elapsed_s"] <= cfg["max_gap_s"]
                  and all(0 < b["elapsed_s"]-a["elapsed_s"] <= cfg["max_gap_s"]
                          for a,b in zip(samples, samples[1:])), "sensor "+topic)
    if m["ground"] != "none":
        check(nav in subs[GROUND] and pubs[GROUND] == [m["ground_node"]], "ground owner")
        arrival = observed[GROUND]
        check(arrival[0]["value"] is False and arrival[-1]["value"] is True
              and all(type(e["value"]) is bool for e in arrival), "expected false to true")
        return next(e["elapsed_s"] for e in arrival if e["value"])


def original(folder, result, report):
    """D's v1 observer uses wall elapsed tracks and a separate ROS clock log."""
    check(folder.name.startswith("integration.") and report["inputs"] == "gazebo_truth+known_box"
          and "manifest.json" not in result["evidence"], "expected original fixture")
    cfg = dict(max_gap_s=.5, max_skew_s=.1, limit_s=scene.LIMIT, radius_m=scene.RADIUS,
               clearance_m=scene.MARGIN, arrival_m=scene.TOL, hold_s=1,
               goal=scene.GOAL, center=scene.CENTER, size=scene.SIZE)
    result.update(type="controller_truth", ground="none", revision=None, config=cfg,
                  clock="wall_monotonic", frame="world", frame_source="observer contract",
                  protocol="observe.py v1")
    result["missing"] = [key for key in ("actual.csv", "planned.csv", "commands.csv",
                                         "graph.json", "binaries.sha256") if key not in result["evidence"]]
    metrics = result["metrics"]
    for key in ("elapsed_s", "arrival_error_m", "min_clearance_m", "planned_min_clearance_m"):
        if report.get(key) is not None:
            metrics[key] = number(report[key])
        else:
            result["missing"].append(key)
    check(report["pass"] is True, report.get("reason") or "launcher failure")
    check(report["ready"] is True and report["tracking_motion"] is True
          and report["connected"] is True and report["map_points"] > 0, "readiness or motion")
    graph = parse((folder/"graph.json").read_text())
    owners = {"goal":"offb_NAV", "planned":"trajectory", "ego/planning/bspline":"ego",
              "mavros/setpoint_raw/local":"cxr_egoctrl_v1", "mavros/state":"mavros"}
    for topic, owner in owners.items():
        check(graph["publishers"][ROOT+topic] == [ROOT+owner]
              and report["messages"][topic+" from "+ROOT+owner] > 0, "source "+topic)
        check(not any(k.startswith(topic+" from ") and k != topic+" from "+ROOT+owner
                      for k in report["messages"]), "competing source "+topic)
    for topic, owner in (("goal","ego"), ("planned","cxr_egoctrl_v1"), ("truth","ego"),
                         ("truth","cxr_egoctrl_v1"), ("truth_pose","offb_NAV"),
                         ("obstacle","ego"), ("mavros/setpoint_raw/local","mavros")):
        check(ROOT+owner in graph["subscribers"][ROOT+topic], "subscriber "+topic)
    binaries = {}
    for line in (folder/"binaries.sha256").read_text().splitlines():
        sha, path = line.split(None, 1)
        check(re.fullmatch("[a-f0-9]{64}", sha), "invalid binary hash")
        binaries[Path(path).name] = sha
    result["binaries"] = {k:binaries[k] for k in ("offb_NAV","cxr_egoctrl_v1")}
    with (folder/"commands.csv").open() as f:
        stamp = first = None
        active = motion = False
        for row in csv.DictReader(f):
            t = number(float(row["sim_s"]))
            check(t > 0 and (stamp is None or stamp <= t <= stamp+.5)
                  and row["caller"] == ROOT+"cxr_egoctrl_v1", "command time or owner")
            stamp = t
            first = first or t
            now_active = row["mode"] == "OFFBOARD" and row["armed"] == "True"
            check(not active or now_active, "lost simulated state")
            active = now_active
            speed = math.hypot(*(number(float(row[k])) for k in ("vx","vy","vz")))
            motion |= active and speed > .05
    check(motion and stamp > first, "missing command motion or clock")
    boxes = [dict(center=scene.CENTER, size=scene.SIZE)]
    actual, margin = read_track(folder/"actual.csv", cfg, boxes)
    plan, planned_margin = read_track(folder/"planned.csv", cfg, boxes)
    end, last = actual[-1]
    metrics["tracking"] = errors(actual, plan, cfg["max_skew_s"])
    for key, expected in (("elapsed_s",end), ("arrival_error_m",math.dist(last, scene.GOAL)),
                          ("min_clearance_m",margin), ("planned_min_clearance_m",planned_margin)):
        check(math.isclose(metrics[key], expected, abs_tol=1e-6), "report mismatch "+key)
    check(actual[0][0] <= .5 and plan[-1][0] <= end and not metrics["tracking"]["unmatched"]
          and min(margin, planned_margin) >= scene.MARGIN
          and math.dist(plan[-1][1], scene.GOAL) <= scene.TOL/2, "track coverage or clearance")
    for t, point in reversed(actual):
        if math.dist(point, scene.GOAL) > scene.TOL:
            break
        metrics["arrival_s"] = t
    check(end-metrics.get("arrival_s", end) >= 1, "arrival hold")


def integrated(folder, result, report, cfg):
    m = parse((folder/"manifest.json").read_text())
    check(m["schema"] == 1 and m["type"] in ("controller_truth", "sensor_full")
          and m["ground"] in ("none", "mock", "moving")
          and (m["type"] != "sensor_full" or m["ground"] != "none"), "experiment type")
    check(m["run_id"] == folder.name and re.fullmatch("[a-f0-9]{40}", m["revision"])
          and type(m["seed"]) is int and m["launch"] and
          re.fullmatch("[a-f0-9]{64}", m["world_sha256"]), "run metadata")
    result.update(missing=[], config=cfg, manifest=m, **{k:m[k] for k in
                  ("type", "ground", "revision", "frame", "clock")})
    check(m["frame"] == "world" and m["clock"] == "/clock" and number(m["start_s"]) >= 0,
          "world /clock required")
    check(m["config_sha256"] == result["config_sha256"], "threshold config mismatch")
    goal = xyz(m["goal"])
    boxes = m["boxes"]
    check(boxes and all(xyz(b["center"]) and min(xyz(b["size"])) > 0 for b in boxes),
          "invalid collision boxes")
    names = ["actual", "planned"]
    if m["type"] == "sensor_full" or (folder/"estimated.csv").exists():
        names.append("estimated")
    if m["ground"] == "moving":
        names.append("ground")
    required = [n+".csv" for n in names]+["graph.json", "events.jsonl"]
    result["missing"] = [f for f in required if not (folder/f).is_file()]
    check(report["pass"] is True, report.get("reason") or "launcher failed")
    tracks = {n: read_track(folder/(n+".csv"), cfg, boxes) for n in names}
    actual, margin = tracks["actual"]
    plan, planned_margin = tracks["planned"]
    end, last = actual[-1]
    metrics = result["metrics"]
    metrics.update(elapsed_s=end, min_clearance_m=margin, planned_min_clearance_m=planned_margin,
                   tracking=errors(actual, plan, cfg["max_skew_s"]),
                   arrival_error_m=math.dist(last, goal))
    if "estimated" in tracks:
        estimated = tracks["estimated"][0]
        metrics["localization"] = errors(actual, estimated, cfg["max_skew_s"])
        check(not metrics["localization"]["unmatched"] and estimated[0][0] <= cfg["max_gap_s"]
              and end-estimated[-1][0] <= cfg["max_gap_s"], "estimate coverage")
    check(actual[0][0] <= cfg["max_gap_s"] and not metrics["tracking"]["unmatched"]
          and math.isclose(number(report["elapsed_s"]), end, abs_tol=1e-5), "time coverage")
    check(min(margin, planned_margin) >= cfg["clearance_m"], "sampled clearance")
    arrived = None
    for t, p in reversed(actual):
        if math.dist(p, goal) > cfg["arrival_m"]:
            break
        arrived = t
    check(arrived is not None and end-arrived >= cfg["hold_s"], "arrival hold")
    metrics["arrival_s"] = arrived
    check(math.dist(plan[-1][1], goal) <= cfg["arrival_m"], "planned endpoint")
    graph = parse((folder/"graph.json").read_text())
    events = [parse(line) for line in (folder/"events.jsonl").read_text().splitlines()]
    ground = provenance(graph, events, m, end, plan, cfg)
    if ground is not None:
        check(ground >= arrived, "premature ground event")
        metrics.update(ground_arrival_s=ground, handoff_wait_s=ground-arrived)
    if m["ground"] == "moving":
        samples = tracks["ground"][0]
        target = xyz(m["ground_goal"])
        t, p = min(samples, key=lambda a: abs(a[0]-ground))
        metrics["ground_error_m"] = math.dist(p, target)
        check(m["ground_model"] and m["ground_source"] == "/gazebo/model_states" and "mock" not in m["ground_node"].lower()
              and abs(t-ground) <= cfg["max_skew_s"] and samples[0][0] < ground
              and math.dist(samples[0][1], p) >= cfg["ground_motion_m"]
              and math.dist(samples[0][1], target) > cfg["ground_arrival_m"]
              and metrics["ground_error_m"] <= cfg["ground_arrival_m"], "ground movement or endpoint")


def replay(folder, legacy, cfg, sha, native=False):
    out = dict(schema=1, run_id=folder.name, type="unknown", ground="unknown",
               config_sha256=None if legacy or native else sha, success=False, missing=[],
               metrics=dict(localization=None, tracking=None, handoff_wait_s=None),
               evidence={})
    try:
        for name in ("manifest.json", "result.json", "graph.json", "events.jsonl",
                     "actual.csv", "planned.csv", "estimated.csv", "ground.csv", "commands.csv", "binaries.sha256"):
            if (folder/name).is_file():
                out["evidence"][name] = digest((folder/name).read_bytes())
        report = parse((folder/"result.json").read_text())
        out["launcher_reason"] = report.get("reason")
        if native:
            original(folder, out, report)
        elif legacy:
            check(folder.name.startswith("avoidance.") and "manifest.json" not in out["evidence"],
                  "expected avoidance.* legacy directory")
            baseline(folder, out, report)
        else:
            integrated(folder, out, report, cfg)
        out.update(success=True, reason=None)
    except (ValueError, TypeError, OSError, LookupError, AttributeError, ArithmeticError, csv.Error) as exc:
        if isinstance(exc, (FileNotFoundError, KeyError)):
            item = Path(exc.filename).name if isinstance(exc, FileNotFoundError) else str(exc.args[0])
            if item not in out["missing"]:
                out["missing"].append(item)
        out["reason"] = str(exc) or type(exc).__name__
    return out


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--original", action="store_true", help="D observe.py v1 fixture")
    mode.add_argument("--baseline", action="store_true", help="legacy avoidance.* only")
    parser.add_argument("--config", type=Path, default=HERE/"proposed.json")
    parser.add_argument("folders", type=Path, nargs="+")
    args = parser.parse_args()
    if len(set(p.name for p in args.folders)) != len(args.folders):
        parser.error("duplicate run ID")
    if (args.baseline or args.original) and args.config != HERE/"proposed.json":
        parser.error("legacy verifier has fixed thresholds")
    raw = args.config.read_bytes()
    cfg = json.loads(raw)
    if set(cfg) != set(parse((HERE/"proposed.json").read_text())) or not all(
            number(v) > 0 for v in cfg.values()):
        parser.error("invalid thresholds")
    runs = [replay(p, args.baseline, cfg, digest(raw), args.original) for p in args.folders]
    groups = {}
    for r in runs:
        experiment = {k:v for k,v in r.get("manifest", {}).items()
                      if k not in ("run_id", "start_s", "seed")}
        key = fingerprint([r["type"], r["ground"], experiment, r.get("config")])
        group = groups.setdefault(key, dict(type=r["type"], ground=r["ground"],
                                            ids=[], successes=0))
        group["ids"].append(r["run_id"])
        group["successes"] += int(r["success"])
        group["success_rate"] = group["successes"]/len(group["ids"])
    print(json.dumps(dict(schema=1, runs=runs, groups=groups), allow_nan=False, indent=2))
    return int(any(not r["success"] for r in runs))


if __name__ == "__main__":
    sys.exit(main())
