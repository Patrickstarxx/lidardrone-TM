"""Read-only comparison of two frozen PX4 SITL archives. No execution interface."""
import argparse
import hashlib
import io
import json
from pathlib import Path
import re
import sys

import numpy as np
from pyulog import ULog


# Bundle hash covers relative filenames and each file's SHA-256, including the ULog.
INPUTS = {
    "history": (
        "92cc45970dc790f8127ef4bad5e965a18cddcd03026576321f9862fb4e1e7eb5",
        """sitl/log/2026-12-12/15_57_21.ulg manifest.json fusion_graph.json
        mode_request.json mode_stream.json result.json controller.launch
        health_report.before health_report.after0 health_report.after1 health_report.after2"""),
    "candidate": (
        "04815b591c875fe0f2bbbf884230bb140f1096798341be073545fab2b18256f8",
        """sitl/log/2026-12-14/05_11_45.ulg spec.json ground.json graph_before.json
        graph_after.json links private.ns parent.ns transport.maps transport.sha256 transport.arm"""),
}
REVISION = "4817c0618a1286846116e90c6eb8919efaa013cf"
LOCAL_PARAMS = {"EKF2_GPS_CTRL": 0, "EKF2_HGT_REF": 3, "EKF2_EV_CTRL": 3,
                "EKF2_EV_DELAY": 0, "EKF2_BARO_CTRL": 1, "EKF2_DELAY_MAX": 200}
SAFETY_PREFIXES = ("COM_", "CBRK_", "SYS_", "FD_", "EKF2_", "MAV_", "NAV_")
OFFBOARD = 14
FIVE_S = 5_000_000


def require(condition, reason):
    if not condition:
        raise ValueError(reason)


def load_archive(root, role):
    digest, names = INPUTS[role]
    files = {}
    for name in names.split():
        p = root/name
        require(p.is_file() and not p.is_symlink() and p.resolve().parent == root.resolve()/Path(name).parent,
                f"{role}: missing or redirected {name}")
        files[name] = p.read_bytes()
    hashes = {k: hashlib.sha256(data).hexdigest() for k, data in files.items()}
    actual = hashlib.sha256(json.dumps(hashes, sort_keys=True).encode()).hexdigest()
    require(actual == digest, f"{role}: mixed or changed archive")
    log = ULog(io.BytesIO(files.pop(names.split()[0])))
    require(not log.file_corruption and not log.dropouts, f"{role}: ULog loss or corruption")
    require(log.msg_info_dict["ver_sw"] == REVISION and log.msg_info_dict["ver_hw"] == "PX4_SITL",
            "PX4 build mismatch")
    topics = {}
    for t in log.data_list:
        if t.name.startswith("estimator_aid_src_gnss_"):
            require(len(t.data["fused"]) and np.all(t.data["fused"] == 0), "GNSS aid fused")
        if t.multi_id == 0:
            require(t.name not in topics, "duplicate primary stream")
            topics[t.name] = t.data
    for _, key, value in log.changed_parameters:
        if key.startswith(SAFETY_PREFIXES):
            require(log.initial_parameters[key] == value, f"parameter changed: {key}")
    side = {k: json.loads(v) if k.endswith(".json") else v.decode() for k, v in files.items()}
    return topics, log.initial_parameters, int(log.last_timestamp), side, hashes


def stamps(topic):
    ts = np.asarray(topic["timestamp"])
    require(ts.ndim == 1 and len(ts) and ts.dtype.kind in "iu" and ts[0] > 0 and
            np.all(ts[1:] > ts[:-1]), "missing, reversed or duplicate timestamp")
    return ts.astype(np.int64)


def tail(topic, end, gap):
    """Require coverage of both edges and the interior, not just a good last sample."""
    ts = stamps(topic)
    sel = ts >= end - FIVE_S
    window = ts[sel]
    require(len(window) > 1 and window[-1] <= end and
            np.max(np.diff(np.r_[end-FIVE_S, window, end])) < gap, "stale or sparse evidence")
    return sel


def flag(topic, key):
    values = np.asarray(topic[key])
    require(values.shape == topic["timestamp"].shape and values.dtype.kind in "biu" and
            np.all((values == 0) | (values == 1)), "malformed flag: " + key)
    return values.astype(bool)


def bits(topic, keys, sel, expected):
    return all(np.all(flag(topic, key)[sel] == expected) for key in keys.split())


def local_evidence(d, params, end):
    require(all(params[k] == v for k, v in LOCAL_PARAMS.items()), "local parameter mismatch")
    primary = d["estimator_selector_status"]
    tail(primary, end, 1_200_000)
    require(np.all(primary["primary_instance"] == 0), "primary EKF changed")
    est = d["estimator_status_flags"]
    em = tail(est, end, 1_200_000)
    require(bits(est, "cs_gps cs_gps_hgt cs_gps_yaw", slice(None), False), "GPS fusion")
    require(bits(est, "cs_yaw_align cs_ev_pos cs_ev_hgt cs_baro_hgt", em, True), "alignment/aid")
    for name, data in d.items():
        if name.startswith("estimator_aid_src_gnss_"):
            require(len(stamps(data)) and not flag(data, "fused").any(), "GNSS fusion")
    loc = d["vehicle_local_position"]
    lm = tail(loc, end, 250_000)
    require(bits(loc, "xy_valid z_valid v_xy_valid v_z_valid", lm, True), "invalid local estimate")
    require(all(np.isfinite(loc[k][lm]).all() for k in ("x", "y", "z", "vx", "vy", "vz")),
            "non-finite local estimate")
    f = d["failsafe_flags"]
    fm = tail(f, end, 750_000)
    require(bits(f, "angular_velocity_invalid attitude_invalid local_position_invalid "
                    "local_altitude_invalid local_velocity_invalid", fm, False), "estimator failsafe")
    ev = d["vehicle_visual_odometry"]
    vm = tail(ev, end, 250_000)
    age = ev["timestamp"][vm].astype(np.int64) - ev["timestamp_sample"][vm].astype(np.int64)
    require(np.all((ev["timestamp_sample"][vm] > 0) & (age >= 0) & (age < 350_000))
            and all(np.isfinite(ev[f"position[{i}]"][vm]).all() for i in range(3)), "visual input")
    aids = {}
    for axis in ("pos", "hgt"):
        aid = d["estimator_aid_src_ev_" + axis]
        mask = tail(aid, end, 250_000)
        fused = flag(aid, "fused")
        rejected = flag(aid, "innovation_rejected")
        require(mask.sum() > 30 and fused[mask].all() and not rejected[mask].any(), "EV " + axis)
        aids[axis] = dict(first_fused_us=int(aid["timestamp"][fused][0]), tail_fused=int(mask.sum()))
    return dict(tail_us=[end-FIVE_S, end], local_samples=int(lm.sum()), ev=aids,
                last_velocity_invalid_us=next((int(t) for t in f["timestamp"][flag(f, "local_velocity_invalid")][::-1]), None),
                gnss_topics=sorted(k for k in d if k.startswith("estimator_aid_src_gnss_")),
                heading_good_for_control=int(flag(loc, "heading_good_for_control")[lm].sum()))


def disarmed(d, end):
    status, armed, ctrl = (d[k] for k in ("vehicle_status", "actuator_armed", "vehicle_control_mode"))
    ts = stamps(status)
    require(ts[0] < 750_000 and np.max(np.diff(np.r_[ts, end])) < 750_000 and ts[-1] <= end,
            "incomplete status timeline")
    require(np.array_equal(stamps(ctrl), ts) and np.array_equal(stamps(armed), ts), "status clocks")
    require(np.all(status["arming_state"] == 1) and np.all(status["armed_time"] == 0)
            and np.all(status["takeoff_time"] == 0) and not flag(status, "failsafe").any()
            and bits(armed, "armed prearmed force_failsafe", slice(None), False)
            and not flag(ctrl, "flag_armed").any(), "not continuously disarmed")
    land = d["vehicle_land_detected"]
    tail(land, end, 1_200_000)
    lt = stamps(land)
    require(lt[0] < 1_200_000 and np.max(np.diff(lt)) < 1_200_000
            and flag(land, "landed").all(), "not continuously landed")
    return dict(samples=len(ts), ready_to_arm=int(flag(armed, "ready_to_arm").sum()))


def signal_evidence(d, params, end):
    f = d["failsafe_flags"]
    fm = tail(f, end, 750_000)
    require(params["COM_OF_LOSS_T"] == 1.0, "unexpected signal timeout")
    limit = int(params["COM_OF_LOSS_T"] * 1e6)
    data = d["offboard_control_mode"]
    sel = tail(data, end, limit)
    require(bits(data, "velocity", slice(None), True) and bits(data, "position acceleration attitude "
            "body_rate thrust_and_torque direct_actuator", slice(None), False), "wrong control type")
    require(bits(f, "offboard_control_signal_lost local_velocity_invalid", fm, False), "signal or velocity lost")
    status = d["vehicle_status"]
    obs = np.r_[stamps(f)[fm], stamps(status)[status["nav_state"] == OFFBOARD]]
    ts = stamps(data)
    idx = np.searchsorted(ts, obs, side="right") - 1
    require(np.all(idx >= 0) and np.all(obs-ts[idx] < limit), "missing/stale preceding signal")
    return dict(total_samples=len(ts), velocity_samples=int(sel.sum()), max_logged_age_us=int(max(obs-ts[idx])),
                tail_max_gap_us=int(np.max(np.diff(ts[sel]))))

def native_evidence(d):
    s, control = d["vehicle_status"], d["vehicle_control_mode"]
    ts = stamps(s)
    off = s["nav_state"] == OFFBOARD
    require(np.any(off) and np.all(off[np.argmax(off):]), "missing OFFBOARD transition or fallback")
    require(np.all(s["nav_state_user_intention"][off] == OFFBOARD) and
            np.array_equal(stamps(control), ts) and np.array_equal(flag(control, "flag_control_offboard_enabled"), off),
            "control mode disagrees with status")
    epoch = s["nav_state_timestamp"][off]
    require(0 < epoch[0] <= ts[off][0] and np.all(epoch == epoch[0]), "changed navigation epoch")
    require(flag(s, "pre_flight_checks_pass")[off].all() and off.sum() >= 9 and
            ts[-1] - ts[off][0] >= 4_000_000 and np.all(np.diff(ts[off]) < 750_000),
            "insufficient sustained native checks")
    return dict(start_us=int(ts[off][0]), end_us=int(ts[-1]), passed=int(off.sum()))


def exchange(d):
    # Decode the recorded exchange only. This never changes the stationary command policy.
    c, ack = d["vehicle_command"], d["vehicle_command_ack"]
    ext = flag(c, "from_external")
    require(ext.sum() == 1 and c["command"][ext][0] == 176 and
            np.count_nonzero(c["command"] == 176) == 1, "unexpected external commands")
    i = int(np.flatnonzero(ext)[0])
    require(c["source_system"][i] == 1 and c["source_component"][i] == 240
            and c["target_system"][i] == 1 and c["target_component"][i] == 0
            and c["param1"][i] == 1 and c["param2"][i] == 6, "wrong request identity or mode")
    a = ack["command"] == 176
    require(a.sum() == 1 and ack["result"][a][0] == 0 and not flag(ack, "from_external")[a][0]
            and ack["target_system"][a][0] == c["source_system"][i]
            and ack["target_component"][a][0] == c["source_component"][i], "missing or incorrect ACK")
    req, reply = int(stamps(c)[i]), int(stamps(ack)[a][0])
    s = d["vehicle_status"]
    first = int(stamps(s)[s["nav_state"] == OFFBOARD][0])
    require(req <= reply <= first and first-req < 1_000_000, "exchange ordering/age")
    return dict(request_us=req, ack_us=reply, first_offboard_us=first,
                unmatched_ack_ids=sorted(set(map(int, ack["command"]))-set(map(int, c["command"]))))


def history_stream(side, request_us, end):
    recorded = side["mode_request.json"]
    stream = side["mode_stream.json"]
    points, states = stream["points"], stream["states"]
    req = request_us / 1e6
    require(recorded["mode_sent"] is True and recorded["request_s"] == req, "request mismatch")
    times = np.array([t for t, _ in points])
    before = times[times <= req]
    require(all(owner == "/delivery_sim/cxr_egoctrl_v1" for _, owner in points)
            and len(before) > 30 and before[-1]-before[0] > 1 and req-before[-1] < .25
            and np.all(np.diff(times) > 0) and np.max(np.diff(times)) < .25
            and req < times[-1] <= end/1e6, "source or timing of historical stream")
    state_times = np.array([s[0] for s in states])
    require(np.all(np.diff(state_times) > 0) and state_times[0] < req < state_times[-1] <= end/1e6
            and end/1e6-state_times[-1] < 2 and np.max(np.diff(state_times)) < 2, "ROS clock or gap")
    require(states[-1][3] == "OFFBOARD"
            and all(c is True and armed is False and src == "/delivery_sim/mavros"
                    for _, c, armed, mode, src in states), "historical ROS states")
    require(len(side["result.json"]["native_checks"]) == 3 and
            all(x is True for x in side["result.json"]["native_checks"]), "historical snapshots")
    return dict(points=len(points), before_request=len(before), max_gap_ms=round(float(max(np.diff(times)))*1e3, 3),
                last_point_us=round(float(times[-1])*1e6), unobserved_tail_us=end-round(float(times[-1])*1e6))


def interfaces(graph):
    pubs, subs, services = graph
    return dict(raw_input=[k for k, _ in subs if k.endswith("/mavlink/to")],
                command_services=[k for k, _ in services if "/cmd/" in k or k.endswith("/mission/push")],
                mode_services=[k for k, _ in services if k.endswith("/set_mode")],
                goal_publishers={k: owners for k, owners in pubs if "/goal" in k},
                signal_publishers={k: owners for k, owners in pubs if "/setpoint_raw/local" in k})


def reference_window(d, cutoff):
    """Strictly before the historical request. Never reads later samples into the counts."""
    result = {"interval_us_half_open": [cutoff-FIVE_S, cutoff]}
    for topic, names in (
        ("vehicle_local_position", ("xy_valid", "v_xy_valid")),
        ("estimator_status_flags", ("cs_yaw_align", "cs_ev_pos", "cs_ev_hgt")),
        ("estimator_aid_src_ev_pos", ("fused", "innovation_rejected")),
        ("estimator_aid_src_ev_hgt", ("fused", "innovation_rejected")),
        ("failsafe_flags", ("attitude_invalid", "local_velocity_invalid", "offboard_control_signal_lost")),
    ):
        ts = stamps(d[topic])
        mask = (ts >= cutoff-FIVE_S) & (ts < cutoff)
        require(mask.any(), "empty comparison window: " + topic)
        result[topic] = dict(samples=int(mask.sum()), last_us=int(ts[mask][-1]),
                             **{key: int(flag(d[topic], key)[mask].sum()) for key in names})
    return result


def review(role, root, reference_us=None):
    d, p, end, side, hashes = load_archive(root, role)
    history = role == "history"
    model = side["manifest.json" if history else "spec.json"]["model"]
    require((model, p["SYS_AUTOSTART"]) == (("stock iris", 10015) if history else ("delivery_quad", 19991)),
            "wrong airframe")
    s, f, c = d["vehicle_status"], d["failsafe_flags"], d["vehicle_command"]
    nav = s["nav_state"]
    passed = flag(s, "pre_flight_checks_pass")
    stamps(c)
    ids = sorted(set(map(int, c["command"])))
    require(all(np.all((f[k] & (1 << mode)) != 0) for k, mode in
                [("mode_req_offboard_signal", OFFBOARD),
                 ("mode_req_angular_velocity", OFFBOARD), ("mode_req_attitude", OFFBOARD)])
            and not np.any(f["mode_req_global_position"] & (1 << OFFBOARD)), "unexpected mode requirements")
    off = nav == OFFBOARD
    before = np.arange(len(nav)) < (int(np.argmax(off)) if off.any() else len(nav))
    initialization = {str(mode): int((nav[before] == mode).sum()) for mode in np.unique(nav[before])}
    obs = dict(model=model, sys_autostart=int(p["SYS_AUTOSTART"]), ulog_end_us=end,
               sha256=hashes, disarmed=disarmed(d, end), initialization_modes=initialization,
               offboard_samples=int(off.sum()), offboard_passed=int(passed[off].sum()),
               local=local_evidence(d, p, end), flags=len(f["timestamp"]),
               global_invalid=int(flag(f, "global_position_invalid").sum()),
               signal_lost=int(flag(f, "offboard_control_signal_lost").sum()),
               signal_logged="offboard_control_mode" in d, command_ids=ids,
               offboard_enabled=int(flag(d["vehicle_control_mode"], "flag_control_offboard_enabled").sum()),
               commands=[{k: int(c[k][i]) for k in ("command", "timestamp", "from_external",
                         "source_system", "source_component", "target_system", "target_component")}
                         for i in range(len(c["timestamp"]))],
               external_commands=int(flag(c, "from_external").sum()),
               stationary_allowlist_match=set(ids) <= {512, 519, 520},
               interfaces=interfaces(side["fusion_graph.json" if history else "graph_after.json"]))
    # A negative or unmeasured dimension must stay visible even when another one passes.
    for name, evaluate in (("signal", lambda: signal_evidence(d, p, end)),
                           ("native", lambda: native_evidence(d)), ("exchange", lambda: exchange(d))):
        try:
            obs[name] = dict(observed=True, **evaluate())
        except (ValueError, KeyError, IndexError) as error:
            obs[name] = dict(observed=False, missing_or_invalid=str(error))
    if history:
        require(obs["exchange"]["observed"], "historical exchange missing")
        reference_us = obs["exchange"]["request_us"]
        obs["ros_trace"] = history_stream(side, reference_us, end)
        obs["health_timestamps_us"] = [int(re.search(r"\btimestamp: (\d+)", side["health_report."+suffix])[1])
                                       for suffix in ("before", "after0", "after1", "after2")]
        obs["arming_remaps"] = side["controller.launch"].count('to="/disabled/no_service"')
    else:
        spec = side["spec.json"]
        require(spec["armed_allowed"] is False and spec["serial"] is False and spec["control_nodes"] == []
                and spec["flight_ready"] is False, "not a stationary fixture")
        require(side["transport.arm"].strip() == "patched" and
                all("/patched-lib/" in line for line in side["transport.maps"].splitlines()), "not patched")
        require(len(side["links"].splitlines()) == 1 and "1: lo:" in side["links"] and
                set(side["private.ns"].splitlines()).isdisjoint(side["parent.ns"].splitlines()), "namespace")
        obs["before_interfaces"] = interfaces(side["graph_before.json"])
        obs["ground_failures"] = [k for k, ok in side["ground.json"]["checks"].items() if ok is not True]
        require(side["ground.json"]["checks"]["original_command_allowlist"] is obs["stationary_allowlist_match"],
                "baseline command check mismatch")
        obs["ros_trace"] = None
        obs["patched_transport"] = side["transport.sha256"].split()[0]
    obs["before_historical_request"] = reference_window(d, reference_us)
    return obs


def compare(history, candidate):
    # These archives cannot establish prevention of arming. No acceptance or live path.
    gaps = ["arming_path_not_proven_unreachable", "no_continuous_no_goal_proof",
            "no_approved_isolated_mode_harness", "no_full_source_and_payload_trace"]
    for key in ("signal", "exchange", "native"):
        if not candidate[key]["observed"]:
            gaps.append("candidate_" + key)
    if not candidate["stationary_allowlist_match"]:
        gaps.append("unchanged_stationary_allowlist")
    if candidate["interfaces"]["raw_input"]:
        gaps.append("raw_input_registered")
    return dict(history=history, candidate=candidate, evidence_gaps=gaps,
                task_status="NOT_RUN", offboard_through_landing_proven=False)


def main():
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("--history", type=Path, required=True)
    parser.add_argument("--candidate", type=Path, required=True)
    args = parser.parse_args()
    result = dict(scope="offline_archive_only", flight_ready=False, run_authorized=False, revision=REVISION)
    try:
        history = review("history", args.history)
        candidate = review("candidate", args.candidate, history["exchange"]["request_us"])
        result.update(compare(history, candidate))
        result["verdict"] = "REJECT"
        output = json.dumps(result, indent=2, allow_nan=False)
    except Exception as exc:
        print(json.dumps(dict(verdict="INVALID_INPUT", reason=str(exc), run_authorized=False, flight_ready=False)))
        return 2
    print(output)
    return 1


if __name__ == "__main__":
    sys.exit(main())
