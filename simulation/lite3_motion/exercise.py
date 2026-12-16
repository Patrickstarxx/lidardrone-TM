"""One isolated r3 sequence. The script asks for body motion and observes driver status.
No goal, model state, transform, landing or arrival is published by this test.
"""
from dataclasses import asdict
import json
import os
from pathlib import Path
import time
import xmlrpc.client

import rosgraph
import rospy
from std_srvs.srv import Empty

from .motion import Lite3Motion, LIMITS
from .ros_link import CMD, STATUS, JOINTS

AXES = {"forward": .16, "backward": .16, "strafe_left": .12, "strafe_right": .12,
        "turn_left": .50, "turn_right": .50}
EXTRA = ("combined", "timeout", "reverse_stop", "invalid", "pause", "resume")
OWNERS = {CMD: "/motion_test", STATUS: "/gazebo", JOINTS: "/gazebo",
          "/clock": "/gazebo", "/gazebo/model_states": "/gazebo"}
FORBIDDEN = ("/delivery/goal", "/delivery/robot_arrived", "/dog_target",
             "/gazebo/set_link_state", "/gazebo/set_model_state", "/mavros/state")


def event(kind, **fields):
    rec = dict(event=kind, sim_s=rospy.get_time(), wall=time.monotonic(), **fields)
    line = json.dumps(rec, allow_nan=False)
    print(line, flush=True)
    with open("events.jsonl", "a") as out:
        out.write(line + "\n")


def check(ok, what):
    if not ok:
        raise RuntimeError(what)


def wait(predicate, what, timeout=10):
    end = time.monotonic()+timeout
    while not rospy.is_shutdown() and time.monotonic() < end:
        value = predicate()
        if value:
            return value
        time.sleep(.004)
    raise TimeoutError(what)


def graph(master, label):
    pub, sub, srv = map(dict, master.getSystemState())
    if not all(pub.get(t)==[owner] and "/motion_record" in sub.get(t, []) for t,owner in OWNERS.items()):
        return False
    check("/gazebo" in sub[CMD] and "/motion_test" in sub[STATUS], "driver link")
    check(not any(pub.get(t) for t in FORBIDDEN), "external command source")
    check(not any(s.startswith("/mavros/") for s in srv), "flight services")
    procs = {}
    for name in ["/gazebo", "/motion_record", "/motion_test"]:
        uri = master.lookupNode(name)
        pid = xmlrpc.client.ServerProxy(uri).getPid("/motion_test")[2]
        procs[name] = dict(pid=pid, uri=uri, net=os.readlink("/proc/%s/ns/net"%pid))
    check(procs["/gazebo"]["pid"]==int(os.environ["GZ_PID"]) and
          procs["/motion_record"]["pid"]==int(os.environ["BAG_PID"]) and
          procs["/motion_test"]["pid"]==os.getpid() and
          len({x["net"] for x in procs.values()})==1, "instance ownership")
    Path("graph-"+label+".json").write_text(json.dumps(
        dict(nodes=procs,publishers=pub,subscribers=sub,services=srv), indent=2)+"\n")
    return True


def settled(client, after=0):
    state = client.status()
    if (state["ready"] and state["state"]=="stopped" and state["support"]==15
            and not state["other_contact"] and state["stamp"]>after):
        return state
    return None


def until(stamp):
    wait(lambda: rospy.get_time() >= stamp, "advancing simulation time")


def run_case(client, name):
    before = wait(lambda: settled(client), "initial stance")
    if name in AXES:
        req = getattr(client, name)(AXES[name], duration=3.)
    elif name == "combined":
        req = client.set_velocity(.08, .05, .135, duration=3.5)
    elif name == "timeout":
        req = client.set_velocity(.32, 0., 0.)
    elif name == "resume":
        # Prove the very first message is processed without another callback.
        req = client.backward(.16)
    else:
        req = client.forward(.16, duration=6.)
    check(req.state==("limited" if name=="timeout" else "applied"), str(req))
    event("start", name=name, command=asdict(req), initial_epoch=before["epoch"])
    def acknowledged():
        s = client.status()
        if s["fresh"] and s["state"]==req.state and abs(s["command_stamp"]-req.stamp)<1e-6:
            return s
        return None

    if name == "resume":
        first = wait(acknowledged, "first post-pause command", 1.)
        event("first_ack", name=name, stamp=first["command_stamp"], epoch=first["epoch"])
        follow = client.backward(.16, duration=1.8)
        check(follow.state=="applied", "post-pause continuation")
        event("renew", name=name, command=asdict(follow))
    else:
        wait(lambda: client.status()["state"]==req.state, "command acknowledgement")
    if name == "timeout":
        # Keep a live stream for 1.8 simulation seconds and then cease publishing.
        due = req.stamp+LIMITS.refresh_s
        last = req
        while due < req.stamp+1.8-1e-6:
            until(due)
            last = client.set_velocity(.32, 0., 0.)
            check(last.state=="limited", "limit state")
            due += LIMITS.refresh_s
        event("last_refresh", name=name, command=asdict(last))
    elif name == "reverse_stop":
        until(req.stamp+2.)
        rev = client.backward(.16, duration=6.)
        check(rev.state=="applied", "reverse")
        event("replace", name=name, command=asdict(rev))
        until(rev.stamp+2.7)
        event("stop", name=name, command=asdict(client.stop()))
    elif name == "invalid":
        until(req.stamp+1.45)
        bad = client.set_velocity(float("nan"), 0., 0.)
        check(bad.state=="rejected", "NaN rejection")
        event("reject", name=name, input="NaN on vx", command=asdict(bad))
    elif name == "pause":
        until(req.stamp+1.45)
        pause = rospy.ServiceProxy("/gazebo/pause_physics", Empty)
        resume = rospy.ServiceProxy("/gazebo/unpause_physics", Empty)
        pause()
        try:
            event("paused", name=name)
            time.sleep(.36)  # Freeze /clock beyond the wall watchdog, without moving the model.
            event("resume_requested", name=name)
        finally:
            resume()
    stop = wait(lambda: settled(client, req.stamp), "four-foot stop after "+name, 13.)
    event("settled", name=name, status={k:v for k,v in stop.items() if k!="last_command"})
    until(stop["stamp"]+.20)
    check(settled(client, stop["stamp"]) is not None, "unexpected restart")
    event("end", name=name)


def main():
    rospy.init_node("motion_test", disable_signals=True)
    master = rosgraph.Master(rospy.get_name())
    with Lite3Motion() as client:
        wait(lambda: rospy.get_time()>=2 and settled(client) and graph(master,"ready"),
             "steady model, command endpoint and recorder", 25)
        for name in (*AXES, *EXTRA):
            run_case(client, name)
        check(graph(master,"end"), "endpoints changed")
        event("complete")
    rospy.signal_shutdown("motion tests finished")


if __name__ == "__main__":
    main()
