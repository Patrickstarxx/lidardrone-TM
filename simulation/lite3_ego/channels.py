"""The single private ROS graph used for the one-goal run."""
import json
import os
from pathlib import Path
import socket
import xmlrpc.client

from .control import require

EGO = "/lite3_ego/ego"
SERVER = "/lite3_ego/trajectory"
TRACKER = "/lite3_tracker"
GROUND = "/lite3_ground"
BAG = "/ground_record"
ODOM = "/lite3_ego/odom"
PROJECTED = "/lite3_ego/planner_odom"
GOAL = "/lite3_ego/goal"
PLAN = EGO+"/planning/bspline"
REF = "/lite3_ego/planned"
PHASE = "/lite3_ego/phase"
ARRIVAL = "/delivery/robot_arrived"
TRUTH = "/gazebo/model_states"
CMD = "/lite3_sim/body_velocity"
STATUS = "/lite3_sim/motion_status"
JOINTS = "/lite3_sim/joint_states"
CLOUD = "/lite3_ego/obstacle"
INFLATED = EGO+"/grid_map/occupancy_inflate"
LIDAR = "/lite3_mid360"
RAW = "/lite3_ego/mid360/raw"
TIMING = "/lite3_ego/mid360/time"
HITS = "/lite3_ego/mid360/points"
LIVE = "/lite3_ego/mid360/world"

PUBLISHERS = {"/clock": "/gazebo", TRUTH: "/gazebo", ODOM: "/gazebo", JOINTS: "/gazebo",
              STATUS: "/gazebo", PROJECTED: GROUND, GOAL: GROUND, ARRIVAL: GROUND,
              PLAN: EGO, REF: SERVER, PHASE: TRACKER, CMD: TRACKER}
CONSUMERS = {ODOM: [GROUND, TRACKER], PROJECTED: [EGO], GOAL: [EGO],
             PLAN: [SERVER, TRACKER], REF: [TRACKER], CMD: ["/gazebo"],
             STATUS: [GROUND, TRACKER], PHASE: [GROUND]}
FORBIDDEN = ("/gazebo/set_model_state", "/gazebo/set_link_state", "/mavros/state", "/dog_target")


def isolated():
    # Called *before* any client initializes ROS.
    require(os.environ.get("ROS_MASTER_URI") == "http://127.0.0.1:11311" and
            [name for _, name in socket.if_nameindex()] == ["lo"] and
            os.readlink("/proc/self/ns/net") == Path("private.ns").read_text().splitlines()[0],
            "requires this runner's loopback-only namespace")


def publishers(task):
    if "lidar" in task:
        return {**PUBLISHERS, RAW: "/gazebo", TIMING: "/gazebo", HITS: LIDAR, LIVE: LIDAR, INFLATED: EGO}
    if "obstacle" in task:
        return {**PUBLISHERS, CLOUD: GROUND, INFLATED: EGO}
    return PUBLISHERS


def recording_inputs(master, topics):
    """Check actual TCPROS connections. Subscriber registration alone can precede data."""
    _, sub, _ = master.getSystemState()
    listeners = dict(sub)
    if not all(BAG in listeners.get(t, []) for t in topics):
        return False
    recorder = xmlrpc.client.ServerProxy(master.lookupNode(BAG))
    code, _, links = recorder.getBusInfo(LIDAR)
    require(code == 1, "failed to query recorder")
    connected = {row[4] for row in links if row[2] == "i" and row[5]}
    return topics <= connected


def graph(master, label, task):
    pub, sub, srv = map(dict, master.getSystemState())
    require(not any(pub.get(t) for t in FORBIDDEN) and
            not any(t.startswith("/mavros/") for t in srv), "unexpected vehicle interfaces")
    hidden = (TRUTH, GOAL, PROJECTED, CLOUD, INFLATED, RAW, TIMING, HITS, LIVE)
    require(not any(TRACKER in sub.get(t, []) for t in hidden),
            "tracker must use only odometry and planning references")
    consumers = dict(CONSUMERS)
    if "lidar" in task:
        require(not pub.get(CLOUD) and EGO not in sub.get(CLOUD, []), "static map must be disconnected")
        require(not any(LIDAR in clients for topic, clients in sub.items()
                        if topic not in (RAW, TIMING, ODOM, "/clock", "/rosout")),
                "lidar node may only use raw scans, sensor timing and odometry")
        consumers.update({ODOM: [GROUND, TRACKER, LIDAR], RAW: [LIDAR], TIMING: [LIDAR],
                          LIVE: [EGO, GROUND], INFLATED: [GROUND]})
    elif "obstacle" in task:
        consumers.update({CLOUD: [EGO], INFLATED: [GROUND]})
    for topic, owner in publishers(task).items():
        if not pub.get(topic) or BAG not in sub.get(topic, []):
            return False
        require(pub[topic] == [owner], "unexpected publisher on "+topic)
        if not set(consumers.get(topic, ())).issubset(sub[topic]):
            return False
    nodes = {}
    for name in sorted(set(publishers(task).values()) | {BAG}):
        uri = master.lookupNode(name)
        pid = xmlrpc.client.ServerProxy(uri).getPid(GROUND)[2]
        nodes[name] = dict(pid=pid, uri=uri, net=os.readlink(f"/proc/{pid}/ns/net"),
                           exe=os.readlink(f"/proc/{pid}/exe"))
    require(nodes["/gazebo"]["pid"] == int(os.environ["GZ_PID"]) and
            nodes[BAG]["pid"] == int(os.environ["BAG_PID"]) and
            nodes[TRACKER]["pid"] == int(os.environ["TRACK_PID"]) and
            nodes[GROUND]["pid"] == os.getpid() and len({n["net"] for n in nodes.values()}) == 1,
            "wrong simulation processes")
    lib = Path(os.environ["EGO_WS"])/"devel/lib/ego_planner"
    if "lidar" in task:
        require(nodes[LIDAR]["pid"] == int(os.environ["LIDAR_PID"]), "wrong lidar process")
    for name, binary in ((EGO, "ego_planner_node"), (SERVER, "traj_server")):
        require(Path(nodes[name]["exe"]) == (lib/binary).resolve(), "wrong binary for "+name)
    Path("graph-"+label+".json").write_text(json.dumps(
        dict(nodes=nodes, publishers=pub, subscribers=sub, services=srv), indent=2)+"\n")
    return True


if __name__ == "__main__":
    task = json.loads(Path("task.json").read_text())
    extra = [CLOUD] if "lidar" in task else []
    print(" ".join([*publishers(task), *extra, *FORBIDDEN, "/rosout"]))
