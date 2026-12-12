"""Synthetic observer v1 records for offline CLI regression."""
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

METRICS = Path(__file__).resolve().parents[1]/"metrics"
sys.path.insert(0, str(METRICS.parent/"avoidance"))
import scene


class Original(unittest.TestCase):
    def test_native(self):
        with tempfile.TemporaryDirectory(prefix="integration.") as d:
            folder = Path(d)
            ns = "/delivery_sim/"
            owners = {"goal":"offb_NAV", "planned":"trajectory", "ego/planning/bspline":"ego",
                      "mavros/setpoint_raw/local":"cxr_egoctrl_v1", "mavros/state":"mavros"}
            subs = {"goal":["ego"],"planned":["cxr_egoctrl_v1"], "truth":["ego","cxr_egoctrl_v1"],
                    "truth_pose":["offb_NAV"], "obstacle":["ego"], "mavros/setpoint_raw/local":["mavros"]}
            graph = dict(publishers={ns+k:[ns+v] for k,v in owners.items()},
                         subscribers={ns+k:[ns+x for x in v] for k,v in subs.items()})
            (folder/"graph.json").write_text(json.dumps(graph))
            (folder/"binaries.sha256").write_text("".join("a"*64+"  /test/"+n+"\n"
                                                for n in ("offb_NAV","cxr_egoctrl_v1")))
            points = [scene.START, (3,-2,1.5), scene.GOAL, scene.GOAL, scene.GOAL]
            rows = ["elapsed_s,x,y,z,clearance_m"]
            commands = ["sim_s,mode,armed,caller,mask,vx,vy,vz"]
            for i, p in enumerate(points):
                rows.append(",".join(map(str,(i/2,*p,scene.clearance(p)))))
                commands.append(f"{10+i/2},OFFBOARD,True,{ns}cxr_egoctrl_v1,0,0.1,0,0")
            for name in ("actual","planned"):
                (folder/(name+".csv")).write_text("\n".join(rows))
            (folder/"commands.csv").write_text("\n".join(commands))
            margin = min(map(scene.clearance, points))
            report = dict(inputs="gazebo_truth+known_box", ready=True, tracking_motion=True,
                          connected=True, map_points=1, elapsed_s=2, arrival_error_m=0,
                          min_clearance_m=margin, planned_min_clearance_m=margin,
                          messages={k+" from "+ns+v:1 for k,v in owners.items()})
            report["pass"] = True
            for expected in (0,1):
                (folder/"result.json").write_text(json.dumps(report))
                proc = subprocess.run([sys.executable,"-B",str(METRICS/"replay.py"),"--original",d],
                                      capture_output=True,text=True)
                self.assertEqual(proc.returncode, expected, proc.stdout+proc.stderr)
                self.assertEqual(json.loads(proc.stdout)["runs"][0]["type"], "controller_truth")
                report["messages"]["goal from /impostor"] = 1
