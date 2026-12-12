"""Synthetic contract tests only. No ROS, flight or benchmark results."""
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

METRICS = Path(__file__).resolve().parents[1]/"metrics"
ROOT = "/delivery_sim/"
NAV, CTRL = ROOT+"offb_NAV", ROOT+"cxr_egoctrl_v1"
RAW, GOAL = ROOT+"mavros/setpoint_raw/local", ROOT+"goal"
ARRIVAL = "/delivery/robot_arrived"
ODOM, CLOUD = ROOT+"estimated/odom", ROOT+"estimated/cloud"


class Replay(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.folder = Path(tmp.name)/"integration.fixture"
        self.folder.mkdir()
        self.manifest = dict(schema=1, type="sensor_full", ground="moving",
                             run_id=self.folder.name, frame="world", clock="/clock", start_s=12,
                             revision="a"*40, seed=1, launch="synthetic test", world_sha256="b"*64,
                             config_sha256=hashlib.sha256((METRICS/"proposed.json").read_bytes()).hexdigest(),
                             goal=[1,0,1], boxes=[dict(center=[4,0,1], size=[1,1,1])],
                             dispatch=NAV, tracker=CTRL, planner="/ego", ground_model="cart",
                             ground_source="/gazebo/model_states", ground_node="/cart", ground_goal=[1,0,0])
        self.graph = dict(nodes={n:dict(exe="/test"+n, sha256="c"*64) for n in (NAV, CTRL)},
                          publishers={GOAL:[NAV], RAW:[CTRL], ARRIVAL:["/cart"], ROOT+"planned":["/traj"]},
                          subscribers={GOAL:["/ego"], ROOT+"planned":[CTRL], ARRIVAL:[NAV],
                                       ODOM:["/ego", CTRL], CLOUD:["/ego"]})
        self.events = [dict(elapsed_s=0, topic=GOAL, callerid=NAV, frame="world", value=[1,0,1]),
                       dict(elapsed_s=0, topic=ARRIVAL, callerid="/cart", value=False),
                       dict(elapsed_s=1.5, topic=ARRIVAL, callerid="/cart", value=True)]
        times = [0, .5, 1, 1.5, 2]
        for t in times:
            self.events.append(dict(elapsed_s=t, topic=RAW, callerid=CTRL))
            for topic, frame in ((ROOT+"sensors/points","lidar_link"), (ROOT+"sensors/imu","imu_link"),
                                 (ODOM,"world"), (CLOUD,"world")):
                self.graph["publishers"][topic] = ["/sensor"]
                self.events.append(dict(elapsed_s=t, topic=topic, callerid="/sensor", frame=frame))
        for name in ("actual", "planned", "estimated", "ground"):
            rows = ["elapsed_s,x,y,z"]
            for t in times:
                x = min(t, 1) + (.125 if name == "estimated" else 0)
                rows.append(f"{t},{x},0,{int(name != 'ground')}")
            (self.folder/(name+".csv")).write_text("\n".join(rows))
        self.report = {"pass":True, "elapsed_s":2}

    def save(self):
        for name, obj in (("result", self.report), ("manifest", self.manifest), ("graph", self.graph)):
            (self.folder/(name+".json")).write_text(json.dumps(obj))
        (self.folder/"events.jsonl").write_text("\n".join(map(json.dumps,
            sorted(self.events, key=lambda e:e["elapsed_s"]))))

    def cli(self, expected=1, *more):
        self.save()
        p = subprocess.run([sys.executable, "-B", str(METRICS/"replay.py"), str(self.folder), *more],
                           capture_output=True, text=True)
        self.assertEqual(p.returncode, expected, p.stderr+p.stdout)
        return json.loads(p.stdout) if expected != 2 else None

    def test_metrics(self):
        m = self.cli(0)["runs"][0]["metrics"]
        self.assertEqual(m["localization"]["rmse_m"], .125)
        self.assertEqual(m["tracking"]["rmse_m"], 0)
        self.assertEqual(m["handoff_wait_s"], .5)
        self.assertEqual(m["min_clearance_m"], 2.15)

    def test_truth_gate(self):
        self.manifest.update(type="controller_truth", ground="none")
        for topic in (ROOT+"truth", ROOT+"obstacle"):
            self.graph["subscribers"][topic] = ["/ego", CTRL]
            self.graph["publishers"][topic] = ["/adapter"]
        self.assertIsNone(self.cli(0)["runs"][0]["metrics"]["handoff_wait_s"])

    def test_wrong_controller(self):
        self.graph["nodes"][CTRL]["exe"] = "/test/mission.py"
        self.assertIn("identity", self.cli()["runs"][0]["reason"])

    def test_fixture_leak(self):
        self.graph["subscribers"][ROOT+"truth"] = ["/ego"]
        self.assertIn("fixture", self.cli()["runs"][0]["reason"])

    def test_missing(self):
        (self.folder/"estimated.csv").unlink()
        self.assertIn("estimated.csv", self.cli()["runs"][0]["missing"])

    def test_end_event(self):
        self.events[2]["value"] = False
        self.assertIn("false to true", self.cli()["runs"][0]["reason"])

    def test_mock(self):
        self.manifest["ground"] = "mock"
        (self.folder/"ground.csv").unlink()
        self.assertEqual(self.cli(0)["runs"][0]["ground"], "mock")

    def test_stationary(self):
        (self.folder/"ground.csv").write_text("elapsed_s,x,y,z\n1,1,0,0\n1.5,1,0,0")
        self.assertIn("movement", self.cli()["runs"][0]["reason"])

    def test_frame(self):
        self.manifest["frame"] = "map"
        self.assertIn("world", self.cli()["runs"][0]["reason"])

    def test_clock_reset(self):
        (self.folder/"actual.csv").write_text("elapsed_s,x,y,z\n0,1,0,0\n0,1,0,0")
        self.assertIn("time", self.cli()["runs"][0]["reason"])

    def test_collision(self):
        self.manifest["boxes"][0]["center"] = [1,0,1]
        self.assertIn("clearance", self.cli()["runs"][0]["reason"])

    def test_repeat(self):
        other = self.folder.with_name("integration.failed")
        other.mkdir()
        (other/"manifest.json").write_text(json.dumps(dict(self.manifest, run_id=other.name, seed=2)))
        (other/"result.json").write_text('{"pass":false,"reason":"timeout"}')
        data = self.cli(1, str(other))
        self.assertEqual(next(iter(data["groups"].values()))["success_rate"], .5)
        self.assertEqual(data["runs"][1]["reason"], "timeout")
        self.cli(2, str(self.folder))


if __name__ == "__main__":
    unittest.main()
