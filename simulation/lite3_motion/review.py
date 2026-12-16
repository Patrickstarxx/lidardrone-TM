"""Offline functional acceptance. Read 1 ms physics, events and the independently recorded bag."""
import csv
import json
import math
import sys
from collections import Counter
from pathlib import Path

import numpy as np
import rosbag

from .exercise import AXES, EXTRA, OWNERS, FORBIDDEN
from .ros_link import CMD, STATUS, JOINTS

LEGS = ("FL", "FR", "HL", "HR")
JOINT_KEYS = [leg+"_"+axis for leg in LEGS for axis in ("HipX", "HipY", "Knee")]
TRANSLATION = {"forward": (0,1), "backward": (0,-1), "strafe_left": (1,1), "strafe_right": (1,-1)}
TURN = {"turn_left": 1, "turn_right": -1}


def check(ok, what):
    if not ok:
        raise ValueError(what)


def save(path, data):
    path.write_text(json.dumps(data, allow_nan=False, indent=2) + "\n")


def read_physics(path):
    with path.open() as inp:
        fields = next(csv.reader(inp))
    types = [(k, "U12" if k in ("state", "reason") else "f8") for k in fields]
    return np.loadtxt(str(path), delimiter=",", skiprows=1, dtype=types)


def point(p):
    return p.x, p.y, p.z


def read_bag(path, phys, client="/motion_test"):
    owners = {**OWNERS, CMD: client}
    counts = Counter()
    poses, commands = [], []
    matched = 0
    with rosbag.Bag(str(path)) as bag:
        for name, msg, tick, header in bag.read_messages(return_connection_header=True):
            counts[name] += 1
            who = header["callerid"]
            if isinstance(who, bytes):
                who = who.decode()
            if name in owners:
                check(owners[name]==who, "unexpected publisher "+who)
            t = tick.to_sec()
            if name == "/gazebo/model_states":
                check(sorted(msg.name)==["floor","lite3"], "wrong models")
                i = msg.name.index("lite3")
                pose = msg.pose[i]
                q = pose.orientation
                yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
                poses.append([t,*point(pose.position),yaw,*point(msg.twist[i].linear),*point(msg.twist[i].angular)])
            elif name == CMD:
                check(msg.header.frame_id=="base_link", "wrong command frame")
                v, w = msg.twist.linear, msg.twist.angular
                check(v.z==w.x==w.y==0 and all(math.isfinite(a) for a in (v.x,v.y,w.z)), "wire velocity")
                commands.append([t,msg.header.stamp.to_sec(),v.x,v.y,w.z])
            elif name == JOINTS:
                check(msg.name==[k+"_joint" for k in JOINT_KEYS] and len(msg.position)==len(msg.effort)==12,
                      "joint identity")
                ts = msg.header.stamp.to_sec()
                row = phys[np.searchsorted(phys["t"], ts-1e-7)]
                check(abs(row["t"]-ts)<1e-7, "time at joint feedback")
                for k,q,tau in zip(JOINT_KEYS,msg.position,msg.effort):
                    check(abs(row[k+"_rad"]-q)<5.01e-10 and abs(row[k+"_Nm"]-tau)<5.01e-10,
                          "physics vs joint state: "+k)
                matched += 1
            elif name == STATUS:
                state = json.loads(msg.data)
                ts = state["stamp"]
                row = phys[np.searchsorted(phys["t"], ts-1e-7)]
                check(abs(row["t"]-ts)<1e-7 and state["state"]==row["state"] and
                      state["support"]==row["mask"] and state["reason"]==row["reason"], "status mismatch")
    check(not any(counts[k] for k in FORBIDDEN) and all(counts[k] for k in OWNERS), "topic set")
    check(matched>0 and len(poses)>0, "missing ROS evidence")
    for filename, fields, rows in [
        ("truth.csv","bag_s,x,y,z,yaw,vx,vy,vz,wx,wy,wz",poses),
        ("commands.csv","bag_s,stamp,vx,vy,wz",commands)]:
        with (path.parent/filename).open("w") as out:
            writer = csv.writer(out)
            writer.writerow(fields.split(","))
            writer.writerows(rows)
    return np.array(poses), np.array(commands), dict(counts)


def project(x, y, yaw):
    c, s = np.cos(yaw[0]), np.sin(yaw[0])
    dx, dy = x-x[0], y-y[0]
    return np.array([c*dx+s*dy, -s*dx+c*dy, np.unwrap(yaw)-yaw[0]])


def assess(name, records, phys, truth, commands, cfg):
    ev = {r["event"]:r for r in records if r.get("name")==name}
    start = ev["start"]["command"]["stamp"]
    end = ev["end"]["sim_s"]
    settled = ev["settled"]["status"]["stamp"]
    a = phys[(phys["t"]>=start) & (phys["t"]<=end)]
    b = truth[(truth[:,0]>=start) & (truth[:,0]<=end)]
    c = commands[(commands[:,1]>=start-1e-6) & (commands[:,1]<end-1e-6)]
    check(len(a)>0 and len(b)>0 and len(c)>0, "empty action "+name)
    check(b[0,0]-start<.03 and end-b[-1,0]<.03 and np.diff(b[:,0]).max()<.05, "truth coverage "+name)
    body = project(a["x"],a["y"],a["yaw"])
    bag_body = project(b[:,1],b[:,2],b[:,4])
    dx,dy,dyaw = body[:,-1].tolist()
    peaks = np.max(np.abs(body),axis=1)
    radius = float(np.max(np.hypot(body[0],body[1])))
    active = np.flatnonzero(np.any([a["target_"+k]!=0 for k in "xyw"],axis=0))
    check(len(active)>0, "driver never accepted "+name)
    off = int(active[-1]+1)
    check(off<len(a), "no brake "+name)
    brake = float(a["t"][off])
    applied = np.array([a["applied_"+k] for k in "xyw"])
    zero = np.flatnonzero(np.any(applied!=0,axis=0))[-1]+1
    quiet = a[(a["t"]>=settled-cfg["hold_s"]-1e-7) & (a["t"]<=settled+1e-7)]
    speed = np.sqrt(quiet["vx"]**2+quiet["vy"]**2+quiet["vz"]**2)
    stationary = bool(len(quiet)>=round(1000*cfg["hold_s"])+1 and
        np.all(quiet["mask"]==15) and np.all(quiet["other"]==0) and
        np.all([quiet[k+j]==0 for k in ("target_","applied_") for j in "xyw"]) and
        np.max(speed)<=cfg["stopped_v_mps"] and np.max(quiet["omega"])<=cfg["stopped_w_radps"] and
        np.all(a["state"][a["t"]>=settled]=="stopped"))
    spans = {k:float(np.ptp(a[k+"_rad"])) for k in JOINT_KEYS}
    efforts = {k:float(np.max(np.abs(a[k+"_Nm"]))) for k in JOINT_KEYS}
    diagonal = [int(np.sum(a["mask"]==bits)) for bits in (9,6)]
    problems = []

    def expect(ok, why):
        if not ok:
            problems.append(why)

    expect(stationary, "stationary window")
    expect(np.max(np.abs(body[:,-1]-bag_body[:,-1]))<.015, "bag vs physics endpoint")
    expect(min(spans.values())>.001 and all(0<tau<=(36 if k.endswith("Knee") else 24)+1e-6
           for k,tau in efforts.items()) and min(diagonal)>0, "joint motion or support")
    expect(not np.any(a["other"]) and np.min(a["z"])>.27 and np.max(a["z"])<.42 and
           np.max(np.abs(a["roll"]))<.45 and np.max(np.abs(a["pitch"]))<.45, "stance")
    budget = np.sum(np.abs(np.diff(applied,axis=1))/
                    np.array([[cfg["vx"]],[cfg["vy"]],[cfg["wz"]]]), axis=0)
    expect(np.max(budget)<=.001/cfg["ramp_s"]+1e-7, "slew limit")
    expect(zero>off and settled-a["t"][zero]>=cfg["hold_s"]-1e-6, "smooth stop")
    expect(np.all(np.diff(active)==1), "interrupted or restarted")
    nonzero = c[np.any(c[:,2:]!=0,axis=1),2:]
    if name in AXES or name=="combined":
        expected = np.zeros(3)
        if name in TRANSLATION:
            axis, sign = TRANSLATION[name]
            expected[axis] = sign*AXES[name]
        elif name in TURN:
            expected[2] = TURN[name]*AXES[name]
        else:
            expected[:] = [.08,.05,.135]
        expect(len(nonzero)>0 and np.allclose(nonzero,expected) and
               np.allclose(c[-1,2:],0.), "signed wire commands")
        expect(np.allclose(applied[:,active[len(active)//2]], expected), "driver plateau")
    reason = str(a["reason"][off])
    if name in TRANSLATION:
        axis, sign = TRANSLATION[name]
        main = sign*body[axis,-1]
        expect(main>=.15, "translation sign or range")
        expect(peaks[1-axis]<=min(.10,.40*main), "cross-axis excursion")
        expect(peaks[2]<=.30, "heading excursion")
    if name in TURN:
        expect(TURN[name]*dyaw>=.45, "turn sign or range")
        expect(radius<=.10, "turn radius")
    if name in AXES or name=="combined":
        duration = 3.5 if name=="combined" else 3.
        expect(reason=="stop" and abs(brake-start-duration)<.06, "timed stop")
        if name=="combined":
            expect(dx>.06 and dy>.06 and dyaw>.10, "combination signs or range")
    if name=="timeout":
        last = ev["last_refresh"]["command"]["stamp"]
        expect(reason=="timeout" and abs(brake-last-cfg["timeout_s"])<.015, "driver watchdog")
        expect(dx>.12 and np.allclose(c[:,2],.32) and
               np.allclose(a["target_x"][active],cfg["vx"]) and
               np.all(a["state"][active]=="limited"), "limiter or refreshed motion")
    elif name=="reverse_stop":
        switch = ev["replace"]["command"]["stamp"]
        k = np.searchsorted(a["t"], switch)
        expect(body[0,k]>.12 and body[0,k]-dx>.12 and applied[0].min()<-.1 and
               applied[0].max()>.1, "reversal")
        expect(reason=="stop" and abs(brake-ev["stop"]["command"]["stamp"])<.03, "explicit stop")
    elif name=="invalid":
        expect(dx>.08 and reason=="stop" and ev["reject"]["command"]["state"]=="rejected" and
               abs(brake-ev["reject"]["command"]["stamp"])<.03, "rejection stop")
    elif name=="resume":
        ack = ev["first_ack"]
        expect(ack["epoch"]==ev["start"]["initial_epoch"] and
               abs(ack["stamp"]-start)<1e-6 and ack["sim_s"]<=ev["renew"]["sim_s"] and
               abs(a["stamp"][active[0]]-start)<1e-6, "first fresh post-pause sample")
        expect(dx<-.10 and reason=="stop" and
               abs(brake-ev["renew"]["command"]["stamp"]-1.8)<.06, "post-pause reverse and stop")
    elif name=="pause":
        pause = ev["paused"]
        resume = ev["resume_requested"]
        expect(resume["wall"]-pause["wall"]>cfg["timeout_s"] and
               abs(resume["sim_s"]-pause["sim_s"])<.01 and
               a["epoch"][-1]==a["epoch"][0]+1 and
               reason in ("pause","stop") and abs(brake-resume["sim_s"])<.03, "pause cancellation")
    return dict(name=name,passed=not problems,problems=problems,command=ev["start"]["command"],
                start_s=start,brake_s=brake,zero_s=float(a["t"][zero]),stopped_s=settled,end_s=end,
                stop_cause=reason,start_world_xy_yaw=[float(a[k][0]) for k in ("x","y","yaw")],
                dx_m=dx,dy_m=dy,dyaw_rad=dyaw,peak_abs_body=peaks.tolist(),max_radius_m=radius,
                bag_body_endpoint=bag_body[:,-1].tolist(),stationary=stationary,hold_samples=len(quiet),
                max_still_mps=float(speed.max()),max_still_radps=float(quiet["omega"].max()),
                joint_spans_rad=spans,peak_command_Nm=efforts,diagonal_samples=diagonal,wire_samples=len(c),
                x_min_m=float(body[0].min()),x_max_m=float(body[0].max()))


def suite(path):
    cfg = json.loads((path/"settings.json").read_text())
    events = [json.loads(line) for line in (path/"events.jsonl").read_text().splitlines()]
    names = [r["name"] for r in events if r["event"]=="start"]
    check(names==[*AXES,*EXTRA] and events[-1]["event"]=="complete", "incomplete run")
    check("stage=done exit=0" in (path/"stages.log").read_text(), "unclean simulator exit")
    check((path/"links").read_text().split()[0]=="lo" and
          set((path/"private.ns").read_text().splitlines()).isdisjoint((path/"parent.ns").read_text().splitlines()),
          "simulation isolation")
    phys = read_physics(path/"physics.csv")
    check(np.max(np.abs(np.diff(phys["t"])-.001))<1e-7, "physics coverage")
    truth, commands, counts = read_bag(path/"motion.bag",phys)
    results = []
    for name in names:
        rec = assess(name,events,phys,truth,commands,cfg)
        results.append(rec)
        print("%-15s %+.4f %+.4f %+.4f radius %.4f %s %s" %
              (name,rec["dx_m"],rec["dy_m"],rec["dyaw_rad"],rec["max_radius_m"],
               rec["stop_cause"],rec["problems"] or "PASS"))
    ok = all(r["passed"] for r in results)
    result = "MOTION_PASS" if ok else "MOTION_FAIL"
    save(path/"review.json",dict(result=result,run=path.resolve().name,actions=results,
                                 physics_rows=len(phys),messages=counts))
    print(result)
    return 0 if ok else 1


def client_trial(path, kind):
    """Additional examples are checked separately. Neither asserts a delivery."""
    client = {"point": "/lite3_point_example", "disconnect": "/disconnect_test"}[kind]
    phys = read_physics(path/"physics.csv")
    truth, commands, counts = read_bag(path/"motion.bag", phys, client)
    check("stage=done exit=0" in (path/"stages.log").read_text(), "unclean exit")
    check(np.max(np.abs(np.diff(phys["t"])-.001))<1e-7, "physics gap")
    active = np.flatnonzero(np.any([phys["target_"+k]!=0 for k in "xyw"], axis=0))
    check(len(active)>0 and np.all(np.diff(active)==1), "continuous motion")
    off = active[-1]+1
    brake = float(phys["t"][off])
    stop = phys[(phys["t"]>=brake) & (phys["state"]=="stopped")][0]
    held = phys[(phys["t"]>=stop["t"]-1.-1e-7) & (phys["t"]<=stop["t"])]
    speed = np.sqrt(held["vx"]**2+held["vy"]**2+held["vz"]**2)
    check(len(held)==1001 and np.all(held["mask"]==15) and not np.any(phys["other"]) and
          np.all([held["applied_"+k]==0 for k in "xyw"]) and
          np.max(speed)<=.02 and np.max(held["omega"])<=.10, "four-foot hold")
    initial = truth[np.argmin(abs(truth[:,0]-commands[0,1])),1:4]
    final = truth[np.argmin(abs(truth[:,0]-stop["t"])),1:4]
    move = math.dist(initial[:2], final[:2])
    result = dict(trial=kind, messages=counts, displacement_xy_m=move, final_truth_xyz_m=final.tolist(),
                  brake_s=brake, stopped_s=float(stop["t"]), held_samples=len(held),
                  stop_cause=str(phys["reason"][off]), delivery_feedback=False)
    if kind=="point":
        point = json.loads((path/"point.json").read_text())
        target = [1.2, 0., .35]
        remaining = math.dist(final, target)
        check(point["goal"]==target and point["frame"]=="world" and move>=.50 and remaining<=.35
              and result["stop_cause"]=="stop" and abs(point["brake_s"]-brake)<.03
              and math.dist(point["final_xyz_m"],final)<.01, "point evidence")
        result.update(result="POINT_MOTION_PASS", goal_world_m=target, range_xyz_m=remaining)
    else:
        obs = json.loads((path/"after-client.json").read_text())
        check(obs["first_observation"]["state"]=="applied" and
              obs["stopped"]["state"]=="stopped" and np.allclose(commands[:,2:], [.16,0,0]) and
              result["stop_cause"]=="timeout" and abs(brake-commands[-1,1]-.20)<.015 and
              move>.08, "timeout without final stop")
        result.update(result="DISCONNECT_PASS", last_command_s=float(commands[-1,1]))
    save(path/"review.json", result)
    print(result["result"], "motion_m", move, "stop_cause", result["stop_cause"])
    return 0


if __name__ == "__main__":
    run = Path(sys.argv[1])
    mode = sys.argv[2] if len(sys.argv)>2 else "suite"
    sys.exit(suite(run) if mode=="suite" else client_trial(run, mode))
