"""Synthetic only. No running simulator, external services or historical files needed."""
import ast
import copy
import io
import json
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

import numpy as np

import review as r
from mission_trace import check_trace


def fixture():
    end = 6_000_000
    ts = np.arange(100_000, end + 1, 100_000)
    off = ts >= 2_000_000

    def stream(yes="", no=""):
        return dict(timestamp=ts.copy(), **{k: np.ones_like(ts) for k in yes.split()},
                    **{k: np.zeros_like(ts) for k in no.split()})

    s = stream(no="failsafe armed_time takeoff_time")
    s.update(nav_state=np.where(off, 14, 2), nav_state_user_intention=np.where(off, 14, 2),
             nav_state_timestamp=np.where(off, 2_000_000, 100_000), arming_state=np.ones_like(ts),
             pre_flight_checks_pass=off.copy())
    local = stream("xy_valid z_valid v_xy_valid v_z_valid", "heading_good_for_control")
    local.update({k: np.zeros(len(ts)) for k in "x y z vx vy vz".split()})
    ev = stream()
    ev.update(timestamp_sample=ts.copy(), **{f"position[{i}]": np.zeros(len(ts)) for i in range(3)})
    d = dict(vehicle_status=s, vehicle_local_position=local, vehicle_visual_odometry=ev,
             actuator_armed=stream(no="armed prearmed force_failsafe ready_to_arm"),
             vehicle_control_mode=dict(stream(no="flag_armed"), flag_control_offboard_enabled=off.copy()),
             vehicle_land_detected=stream("landed"),
             estimator_selector_status=stream(no="primary_instance"),
             estimator_status_flags=stream("cs_yaw_align cs_ev_pos cs_ev_hgt cs_baro_hgt",
                                           "cs_gps cs_gps_hgt cs_gps_yaw"),
             estimator_aid_src_ev_pos=stream("fused", "innovation_rejected"),
             estimator_aid_src_ev_hgt=stream("fused", "innovation_rejected"),
             failsafe_flags=stream("global_position_invalid", "angular_velocity_invalid attitude_invalid "
                                   "local_altitude_invalid local_position_invalid local_velocity_invalid "
                                   "offboard_control_signal_lost"),
             offboard_control_mode=stream("velocity", "position acceleration attitude body_rate "
                                          "thrust_and_torque direct_actuator"))
    d["vehicle_command"] = {k: np.array([v]) for k, v in dict(
        timestamp=1_930_000, command=176, from_external=1, source_system=1, source_component=240,
        target_system=1, target_component=0, param1=1, param2=6).items()}
    d["vehicle_command_ack"] = {k: np.array([v]) for k, v in dict(
        timestamp=1_950_000, command=176, from_external=0, target_system=1, target_component=240, result=0).items()}
    return d, dict(r.LOCAL_PARAMS, COM_OF_LOSS_T=1.0), end


class Evidence(unittest.TestCase):
    def setUp(self):
        self.d, self.params, self.end = fixture()

    def run_check(self, fn):
        if fn in (r.native_evidence, r.exchange):
            return fn(self.d)
        if fn == r.disarmed:
            return fn(self.d, self.end)
        return fn(self.d, self.params, self.end)

    def rejects(self, fn, *changes):
        for topic, key, value in changes:
            with self.subTest(topic=topic, key=key):
                self.d, self.params, self.end = fixture()
                self.d[topic][key][-2] = value
                with self.assertRaises(ValueError):
                    self.run_check(fn)

    def test_positive_dimensions_separately(self):
        self.assertEqual(self.run_check(r.local_evidence)["local_samples"], 51)
        self.assertEqual(self.run_check(r.signal_evidence)["velocity_samples"], 51)
        self.assertEqual(self.run_check(r.native_evidence)["passed"], 41)
        self.assertEqual(self.run_check(r.exchange)["ack_us"], 1_950_000)
        self.assertEqual(self.run_check(r.disarmed)["samples"], 60)

    def test_no_dependency_on_boot_mode_or_its_preflight(self):
        s = self.d["vehicle_status"]
        for default in (0, 2, 4):
            for initial_pass in (False, True):
                s["nav_state"][:19] = default
                s["nav_state_user_intention"][:19] = default
                s["pre_flight_checks_pass"][:19] = initial_pass
                self.assertEqual(self.run_check(r.native_evidence)["passed"], 41)
        s["nav_state"][:] = 4
        s["pre_flight_checks_pass"][:] = True
        with self.assertRaises(ValueError):
            self.run_check(r.native_evidence)

    def test_gnss_parameter_or_aid(self):
        self.params["EKF2_GPS_CTRL"] = 1
        with self.assertRaises(ValueError):
            self.run_check(r.local_evidence)
        self.params["EKF2_GPS_CTRL"] = 0
        self.d["estimator_aid_src_gnss_vel"] = self.d["estimator_aid_src_ev_pos"]
        with self.assertRaises(ValueError):
            self.run_check(r.local_evidence)

    def test_estimator_faults(self):
        self.rejects(r.local_evidence, ("vehicle_local_position", "v_xy_valid", 0),
                     ("vehicle_local_position", "vz", np.nan), ("estimator_selector_status", "primary_instance", 1),
                     ("estimator_status_flags", "cs_gps_yaw", 1), ("estimator_status_flags", "cs_yaw_align", 0),
                     ("estimator_aid_src_ev_pos", "fused", 0), ("estimator_aid_src_ev_hgt", "innovation_rejected", 1),
                     ("vehicle_visual_odometry", "timestamp_sample", 9_000_000),
                     ("vehicle_visual_odometry", "position[2]", np.nan))

    def test_missing_or_empty_evidence(self):
        for fn, topic in [(r.signal_evidence, "offboard_control_mode"), (r.exchange, "vehicle_command_ack"),
                          (r.local_evidence, "estimator_status_flags"), (r.disarmed, "vehicle_land_detected")]:
            original = self.d.pop(topic)
            with self.assertRaises(KeyError):
                self.run_check(fn)
            self.d[topic] = original
        with self.assertRaises(ValueError):
            r.stamps(dict(timestamp=np.array([], dtype=int)))

    def test_local_success_does_not_supply_signal(self):
        self.d["failsafe_flags"]["offboard_control_signal_lost"][:] = 1
        self.run_check(r.local_evidence)
        with self.assertRaises(ValueError):
            self.run_check(r.signal_evidence)

    def test_signal_faults(self):
        self.rejects(r.signal_evidence, ("offboard_control_mode", "position", 1),
                     ("offboard_control_mode", "velocity", 0), ("offboard_control_mode", "direct_actuator", 1),
                     ("failsafe_flags", "local_velocity_invalid", 1), ("failsafe_flags", "offboard_control_signal_lost", 1))

    def test_stale_truncated_or_gapped_signal(self):
        for sel in (slice(None, -10), slice(20, None), np.r_[0:27, 37:60]):
            self.d, self.params, self.end = fixture()
            self.d["offboard_control_mode"] = {k: x[sel] for k, x in self.d["offboard_control_mode"].items()}
            with self.assertRaises(ValueError):
                self.run_check(r.signal_evidence)

    def test_disarm_and_native_faults(self):
        self.rejects(r.disarmed, ("vehicle_status", "arming_state", 2), ("actuator_armed", "armed", 1),
                     ("vehicle_status", "failsafe", 1), ("vehicle_control_mode", "flag_armed", 1),
                     ("vehicle_land_detected", "landed", 0), ("vehicle_status", "takeoff_time", 200))
        self.rejects(r.native_evidence, ("vehicle_status", "nav_state", 4),
                     ("vehicle_status", "nav_state_user_intention", 18),
                     ("vehicle_status", "pre_flight_checks_pass", False),
                     ("vehicle_control_mode", "flag_control_offboard_enabled", False),
                     ("vehicle_status", "nav_state_timestamp", 5_800_000))

    def test_ack_without_native_confirmation(self):
        self.run_check(r.exchange)
        self.d["vehicle_status"]["pre_flight_checks_pass"][:] = False
        with self.assertRaises(ValueError):
            self.run_check(r.native_evidence)

    def test_exchange_identity_result_and_order(self):
        for topic, key, value in [("vehicle_command_ack", "target_component", 1),
                                  ("vehicle_command_ack", "result", 1), ("vehicle_command_ack", "timestamp", 1),
                                  ("vehicle_command", "from_external", 0), ("vehicle_command", "command", 400),
                                  ("vehicle_command", "param2", 4)]:
            self.d, self.params, self.end = fixture()
            self.d[topic][key][0] = value
            with self.assertRaises(ValueError):
                self.run_check(r.exchange)

    def test_bad_clock_or_value(self):
        self.rejects(r.signal_evidence, ("offboard_control_mode", "timestamp", 6_000_000),
                     ("offboard_control_mode", "timestamp", 1), ("offboard_control_mode", "velocity", 2))

    def test_cli_bad_input_never_authorizes(self):
        for error in (FileNotFoundError("missing record"), ValueError("altered archive"), KeyError("armed")):
            with patch.object(r, "load_archive", side_effect=error), patch.object(
                    sys, "argv", ["review", "--candidate", "x", "--history", "y"]), patch.object(
                    sys, "stdout", new_callable=io.StringIO) as output:
                self.assertEqual(r.main(), 2)
                report = json.loads(output.getvalue())
                self.assertFalse(report["run_authorized"] or report["flight_ready"])

    def test_historical_window_excludes_future_samples(self):
        at = 5_500_000
        v = self.d["estimator_aid_src_ev_pos"]
        v["fused"][:] = v["timestamp"] >= at
        window = r.reference_window(self.d, at)["estimator_aid_src_ev_pos"]
        self.assertEqual(window["fused"], 0)
        self.assertLess(window["last_us"], at)

    def test_provenance_timing_and_ros_state(self):
        ros = "/delivery_sim/mavros"
        side = {"mode_request.json": {"mode_sent": True, "request_s": 3.0},
                "mode_stream.json": {"points": [[i/20, "/delivery_sim/cxr_egoctrl_v1"] for i in range(10, 80)],
                                     "states": [[2.5, True, False, "OTHER", ros],
                                                [3.5, True, False, "OFFBOARD", ros]]},
                "result.json": {"native_checks": [True]*3}}
        r.history_stream(side, 3_000_000, 4_000_000)
        for section, index, value in [("points", 1, "/unknown"), ("points", 0, 8.0),
                                      ("states", 0, 4.5), ("states", 2, True), ("states", 1, False)]:
            changed = copy.deepcopy(side)
            changed["mode_stream.json"][section][-1][index] = value
            with self.assertRaises(ValueError):
                r.history_stream(changed, 3_000_000, 4_000_000)

    def test_baseline_failure_cannot_be_turned_into_clearance(self):
        stub = {key: {"observed": True} for key in ("signal", "native", "exchange")}
        stub.update(stationary_allowlist_match=False, interfaces={"raw_input": ["/mavlink/to"]})
        result = r.compare({}, stub)
        self.assertIn("unchanged_stationary_allowlist", result["evidence_gaps"])
        self.assertIn("raw_input_registered", result["evidence_gaps"])
        self.assertFalse(result["offboard_through_landing_proven"])

    def test_static_read_only_surface(self):
        for filename in ("review.py", "mission_trace.py"):
            tree = ast.parse(Path(__file__).with_name(filename).read_text())
            for node in ast.walk(tree):
                if isinstance(node, ast.Import):
                    self.assertTrue({i.name for i in node.names} <=
                                    {"argparse", "hashlib", "io", "json", "re", "sys", "numpy"})
                if isinstance(node, ast.ImportFrom):
                    self.assertIn(node.module, {"review", "pathlib", "pyulog"})
                if isinstance(node, ast.Call):
                    name = getattr(node.func, "id", getattr(node.func, "attr", ""))
                    self.assertNotIn(name, {"open", "write_text", "write_bytes", "unlink", "system", "popen",
                                            "connect", "publish", "ServiceProxy", "exec", "eval", "__import__"})
                self.assertNotIsInstance(node, ast.Assert)


def mission():
    rows = []
    phases = ("init", "confirmed", "takeoff", "route", "wait", "settle", "handoff", "return", "landing", "landed")
    for i, phase in enumerate(phases):
        rows.append(dict(timestamp=100_000*(i+1), phase=phase, nav_state=2 if i == 0 else 14,
                         nav_state_user_intention=2 if i == 0 else 14, nav_state_timestamp=1 if i == 0 else 200_000,
                         native_ok=(i == 1), connected=True, offboard_enabled=i > 0, armed=2 <= i <= 8,
                         landed=i in (0, 1, 9), signal_lost=(i == 0), failsafe=False, task_output=3 <= i <= 7,
                         requested_mode=None))
    return rows


class MissionRule(unittest.TestCase):
    def test_consistent_synthetic_trace(self):
        for default in (0, 2, 4):
            rows = mission()
            rows[0].update(nav_state=default, nav_state_user_intention=default)
            check_trace(rows)

    def test_no_confirmation_or_landing(self):
        rows = mission()
        for bad in (rows[:1], rows[:2], rows[:1]+rows[2:], rows[:-1], rows[:-2]):
            with self.assertRaises(ValueError):
                check_trace(bad)

    def test_no_flight_or_output_in_initialization(self):
        for k, val in [("requested_mode", 4), ("task_output", True), ("armed", True), ("landed", False)]:
            rows = mission()
            rows[0][k] = val
            with self.assertRaises(ValueError):
                check_trace(rows)

    def test_mode_loss_at_any_phase_or_reentry(self):
        for index in range(1, len(mission())):
            for key, value in [("nav_state", 4), ("nav_state", 18), ("nav_state_user_intention", 4),
                               ("requested_mode", 4), ("requested_mode", 14), ("signal_lost", True),
                               ("connected", False), ("failsafe", True), ("offboard_enabled", False)]:
                with self.subTest(index=index, key=key, value=value):
                    rows = mission()
                    rows[index][key] = value
                    with self.assertRaises(ValueError):
                        check_trace(rows)

    def test_incomplete_conflicting_and_invalid_records(self):
        for index, key, value in [(1, "native_ok", False), (1, "armed", True), (1, "task_output", True),
                                  (5, "timestamp", 500_000), (6, "timestamp", 2_000_000),
                                  (7, "nav_state_timestamp", 700_000), (8, "armed", False),
                                  (9, "landed", False), (9, "landed", "true")]:
            rows = mission()
            rows[index][key] = value
            with self.assertRaises(ValueError):
                check_trace(rows)
        rows = mission()
        del rows[-1]["nav_state"]
        with self.assertRaises(KeyError):
            check_trace(rows)


if __name__ == "__main__":
    unittest.main()
