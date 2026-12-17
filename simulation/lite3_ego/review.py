"""Replay the evidence, never commands. Run from the completed Results directory."""
from bisect import bisect_left
from collections import Counter
import csv
from dataclasses import asdict
import json
import math
from pathlib import Path

import numpy as np
import rosbag

from lite3_motion.motion import LIMITS, limit
from lite3_motion.review import JOINT_KEYS, read_physics
from . import channels as ch
from .review_detour import DetourEvidence
from .review_lidar import LidarEvidence
from .control import (FRAME, FRESH_S, PLANE, Plan, Pose, Reference, body_command, complete,
                      require, xyz, yaw_of)


def save(name, data):
    Path(name).write_text(json.dumps(data, allow_nan=False, indent=2)+"\n")


def table(name, columns, rows):
    with open(name, "w", newline="") as out:
        writer = csv.writer(out)
        writer.writerow(columns.split())
        writer.writerows(rows)


def evaluate(points, knots, degree, t):
    """Independent de Boor evaluation of the position or derivative spline."""
    k = max(degree, min(len(points)-1, bisect_left(knots, t)-1))
    d = list(points[k-degree:k+1])
    for r in range(1, degree+1):
        for j in range(degree, r-1, -1):
            i = j+k-degree
            a = (t-knots[i])/(knots[i+degree+1-r]-knots[i])
            d[j] = tuple((1-a)*x+a*y for x, y in zip(d[j-1], d[j]))
    return d[degree]


def sample(plan, stamp):
    p, u, n = plan.points, plan.knots, plan.degree
    t = stamp-plan.start+u[n]
    deriv = [tuple(n*(y-x)/(u[i+n+1]-u[i+1]) for x, y in zip(a, b))
             for i, (a, b) in enumerate(zip(p, p[1:]))]
    return evaluate(p, u, n, t), evaluate(deriv, u[1:-1], n-1, t)


def at(phys, stamp):
    i = np.searchsorted(phys["t"], stamp-1e-7)
    require(i < len(phys) and abs(phys["t"][i]-stamp) < 1e-7, "missing physics tick")
    return phys[i]


def read_bag(phys, owners, detour):
    counts = Counter()
    plans, refs, odoms = {}, {}, {}
    truth, goals, arrived, samples, phases, commands, projected = [], [], [], [], [], [], []
    with rosbag.Bag("ground.bag") as bag:
        for topic, msg, tick, header in bag.read_messages(return_connection_header=True):
            t = tick.to_sec()
            counts[topic] += 1
            require(topic not in ch.FORBIDDEN, "unexpected interface "+topic)
            who = header["callerid"]
            if isinstance(who, bytes):
                who = who.decode()
            if topic in owners:
                require(who == owners[topic], "unexpected publisher "+who)
            if topic == ch.TRUTH:
                if detour:
                    detour.model(msg)
                else:
                    require(sorted(msg.name) == ["floor", "lite3"], "wrong scene")
                i = msg.name.index("lite3")
                p, v = msg.pose[i], msg.twist[i]
                truth.append((t, *xyz(p.position), yaw_of(p.orientation), *xyz(v.linear), *xyz(v.angular)))
            elif topic in (ch.CLOUD, ch.INFLATED, ch.RAW, ch.TIMING, ch.HITS, ch.LIVE):
                require(detour and topic in owners, "unexpected obstacle source "+topic)
                detour.cloud(topic, msg, t)
            elif topic == ch.GOAL:
                require(msg.header.frame_id == FRAME, "goal frame")
                goals.append((msg.header.stamp.to_sec(), list(xyz(msg.pose.position))))
            elif topic == ch.PLAN:
                plan = Plan.read(msg)
                require(plan.traj_id not in plans, "duplicate trajectory ID")
                plans[plan.traj_id] = plan
            elif topic == ch.REF:
                ref = Reference.read(msg)
                refs[ref.traj_id, ref.stamp] = ref
                samples.append((ref.stamp, ref.traj_id, *xyz(msg.position), *xyz(msg.velocity),
                                *xyz(msg.acceleration), ref.yaw))
            elif topic == ch.ODOM:
                if ch.RAW in owners:
                    detour.odometry(msg)
                pose = Pose.read(msg)
                odoms[pose.stamp] = pose
            elif topic == ch.PROJECTED:
                require(msg.header.frame_id == FRAME and msg.child_frame_id == "lite3_planar_world_axes"
                        and msg.pose.pose.position.z == PLANE and msg.twist.twist.linear.z == 0,
                        "wrong EGO odometry projection")
                projected.append((msg.header.stamp.to_sec(), *xyz(msg.pose.pose.position),
                                  *xyz(msg.twist.twist.linear)))
            elif topic == ch.CMD:
                v, w = msg.twist.linear, msg.twist.angular
                require(msg.header.frame_id == "base_link" and v.z == w.x == w.y == 0 and
                        all(math.isfinite(a) for a in (v.x, v.y, w.z)), "not planar body velocity")
                commands.append((msg.header.stamp.to_sec(), (v.x, v.y, w.z)))
            elif topic == ch.JOINTS:
                require(msg.name == [k+"_joint" for k in JOINT_KEYS] and
                        len(msg.position) == len(msg.effort) == 12, "wrong joints")
                row = at(phys, msg.header.stamp.to_sec())
                for key, q, tau in zip(JOINT_KEYS, msg.position, msg.effort):
                    require(abs(row[key+"_rad"]-q) < 1e-9 and abs(row[key+"_Nm"]-tau) < 1e-9,
                            "joint/physics mismatch: "+key)
            elif topic == ch.STATUS:
                state = json.loads(msg.data)
                row = at(phys, state["stamp"])
                if detour:
                    require(state["obstacle_steps"] == row["obstacle_steps"] == 0, "obstacle contact")
                require(state["state"] == row["state"] and state["support"] == row["mask"] and
                        state["reason"] == row["reason"], "motion status mismatch")
            elif topic == ch.PHASE:
                phases.append(json.loads(msg.data))
            elif topic == ch.ARRIVAL:
                arrived.append((t, msg.data))
    save("rosbag.json", dict(counts=counts, publishers=owners, goals=goals,
                             phases=phases, robot_arrived=arrived))
    save("bsplines.json", [dict(**asdict(p), end=p.end, frame=FRAME) for p in plans.values()])
    table("planned.csv", "stamp traj_id x y z vx vy vz ax ay az yaw", samples)
    table("truth.csv", "bag_s x y z yaw vx vy vz wx wy wz", truth)
    table("odom.csv", "stamp x y z yaw", [tuple(asdict(p).values()) for p in odoms.values()])
    table("planner_odom.csv", "stamp x y z vx vy vz", projected)
    require(all(counts[t] > 0 for t in owners), "missing bag topics")
    for stamp, x, y, *_ in projected:
        if goals[0][0] <= stamp <= arrived[-1][0]:
            require((x, y) == (odoms[stamp].x, odoms[stamp].y), "planner XY not from odometry")
    for stamp, traj_id, *values in samples:
        p = plans[traj_id]
        require(p.start-1e-8 <= stamp <= p.end+1e-8, "sample out of time")
        pos, vel = sample(p, stamp)
        require(math.dist(values[:3], pos) < 1e-7 and math.dist(values[3:6], vel) < 1e-7,
                "server output not from recorded EGO spline")
    return counts, plans, refs, odoms, commands, phases, goals, arrived, np.asarray(truth)


def verify_control(odoms, refs, commands, plans, brake, phys):
    wire = {round(t, 7): v for t, v in commands}
    # Driver records 9 decimal places. Compare each distinct accepted target to its
    # time-stamped Twist, not to the ramped gait reference or measured body velocity.
    received = {}
    for row in phys[np.isin(phys["reason"], ["applied", "limited"])]:
        stamp = round(float(row["stamp"]), 7)
        if stamp not in received:
            expected, limited = limit(wire[stamp])
            target = [row["target_"+k] for k in "xyw"]
            require(math.dist(expected, target) < 1e-9 and (row["reason"] == "limited") == limited,
                    "driver target differs from velocity wire")
            received[stamp] = row["t"]
    used, times = set(), []
    with open("control.csv") as f:
        for row in csv.DictReader(f):
            s = float(row["command_s"])
            traj = int(row["traj_id"])
            ref = refs[traj, float(row["reference_s"])]
            odom = odoms[float(row["odom_s"])]
            require(not complete(plans[traj], ref, s) and abs(s-odom.stamp) < FRESH_S,
                    "command time not covered by trajectory and odometry")
            expected = body_command(ref, odom)
            require(math.dist(wire[round(s, 7)], expected) < 1e-9, "motion wire vs. tracking law")
            target = [float(row["target_"+key]) for key in ("vx", "vy", "wz")]
            require(math.dist(limit(expected)[0], target) < 1e-9, "velocity limiting mismatch")
            times.append(s)
            used.add(traj)
    require(used == set(plans) and len(times) > 1 and
            0 < min(np.diff(times)) and max(np.diff(times)) < LIMITS.timeout_s, "incomplete tracking")
    require(set(round(t, 7) for t, v in commands if any(v)).issubset(
            {round(t, 7) for t in times}), "unexplained nonzero commands")
    require(not any(wire[round(brake["brake_s"], 7)]) and times[-1] < brake["brake_s"] and
            complete(plans[brake["traj_id"]], refs[brake["traj_id"], brake["last_sample_s"]],
                     brake["brake_s"]), "no normal terminal brake")
    require(received and min(received) >= times[0]-1e-7 and max(received) < brake["brake_s"],
            "driver active outside tracking interval")
    return len(times), len(received)


def main():
    task = json.loads(Path("task.json").read_text())
    cfg = json.loads(Path("settings.json").read_text())
    events = [json.loads(line) for line in Path("events.jsonl").read_text().splitlines()]
    phys = read_physics(Path("physics.csv"))
    evidence = LidarEvidence if "lidar" in task else DetourEvidence
    detour = evidence(task) if "obstacle" in task else None
    counts, plans, refs, odoms, commands, phases, goals, arrived, truth = read_bag(
        phys, ch.publishers(task), detour)
    dispatch = ["NOT_ARRIVED", "GOAL", "ARRIVED"]
    if detour:
        dispatch = ["MAP_READY", "NOT_ARRIVED", "GOAL", "PASSED_BOX", "ARRIVED"]
    require([e["event"] for e in events if e["event"] != "TRACKER"] ==
            dispatch, "unexpected dispatch sequence")
    require(len(goals) == 1 and goals[0][1] == task["goal"], "wrong delivery goal")
    require([a[1] for a in arrived] == [False, True], "expected one false then one true")
    sequence = ["READY"] + ["TRACKING"]*len(plans) + ["BRAKING", "STOPPED"]
    require([p["phase"] for p in phases] == sequence and
            [p["traj_id"] for p in phases[1:-2]] == list(plans),
            "tracking state sequence")
    brake, stop = phases[-2:]
    used, received = verify_control(odoms, refs, commands, plans, brake, phys)
    goal_s = goals[0][0]
    brake_s, stopped_s, true_s = brake["brake_s"], stop["driver_s"], arrived[1][0]
    require(arrived[0][0] < goal_s <= min(p.start for p in plans.values()) < brake_s <
            stopped_s <= true_s and abs(true_s-events[-1]["sim_s"]) < FRESH_S,
            "arrival timing or missing stop")
    require(np.allclose(np.diff(phys["t"]), .001) and not np.any(np.diff(phys["epoch"])),
            "discontinuous physics")
    moving = phys[(phys["t"] >= goal_s) & (phys["t"] < brake_s)]
    require(np.any(np.isin(moving["reason"], ["applied", "limited"])) and
            not np.any(np.isin(phys["reason"], ["timeout", "rejected"])) and
            not np.any(phys["other"]), "driver or contact fault")
    spans = {k: float(np.ptp(moving[k+"_rad"])) for k in JOINT_KEYS}
    efforts = {k: float(np.max(np.abs(moving[k+"_Nm"]))) for k in JOINT_KEYS}
    require(min(spans.values()) > .001 and min(efforts.values()) > 0, "missing joint motion")
    window = phys[(phys["t"] >= stopped_s-task["hold_s"]-1e-7) &
                  (phys["t"] <= true_s+1e-7)]
    require(len(window) >= 1001 and at(phys, stopped_s)["state"] == "stopped" and
            np.all(window["mask"] == 15) and np.all(window["omega"] <= cfg["stopped_w_radps"]) and
            np.all(sum(window[k]**2 for k in ("vx", "vy", "vz")) <= cfg["stopped_v_mps"]**2) and
            all(not np.any(window[k+"_"+a]) for k in ("target", "applied") for a in "xyw"),
            "arrival without continuous supported stance")
    segment = truth[(truth[:, 0] >= goal_s) & (truth[:, 0] <= true_s)]
    require(len(segment) > 1 and segment[0, 0]-goal_s < FRESH_S and
            true_s-segment[-1, 0] < FRESH_S and max(np.diff(segment[:, 0])) < FRESH_S,
            "missing model_states coverage")
    start, final = segment[0, 1:4], segment[-1, 1:4]
    travel = math.dist(start[:2], final[:2])
    distance = math.dist(final, task["goal"])
    require(travel >= task["min_travel_m"] and distance <= task["arrival_m"],
            "Gazebo did not confirm arrival")
    result = dict(result="LITE3_EGO_PASS", task=task, traj_ids=list(plans),
                  position_command_count=counts[ch.REF], checked_control_calls=used,
                  driver_targets_verified=received,
                  joint_state_count=counts[ch.JOINTS], start_truth_xyz_m=start.tolist(),
                  final_truth_xyz_m=final.tolist(), displacement_xy_m=travel, range_xyz_m=distance,
                  truth_samples=len(truth), goal_s=goal_s, brake_s=brake_s, stopped_s=stopped_s,
                  held_s=stop["held_s"], feedback_publisher=ch.GROUND, robot_arrived=arrived,
                  joint_span_rad=spans, peak_effort_Nm=efforts)
    if detour:
        result["detour"] = detour.verify(phys, refs, segment, task, goal_s, true_s)
        result["detour"].update(detour.original_plans(plans, sample))
        result["result"] = "LITE3_MID360_PASS" if "lidar" in task else "LITE3_EGO_DETOUR_PASS"
    save("review.json", result)
    print(result["result"], "trajectories", len(plans), "control calls", used,
          "travel", round(travel, 3), "m", "feedback", arrived)


if __name__ == "__main__":
    main()
