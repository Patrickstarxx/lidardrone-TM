"""Offline inspection of ONE run. No ROS master, control services or publishers."""
import argparse
from collections import Counter, defaultdict
import csv
import json
import math
from pathlib import Path
import sys

import numpy as np
from pyulog import ULog
import rosbag
import yaml
from height_profile import read_profile

NS = '/delivery_sim/'
MAV = NS + 'mavros/'
NAV = NS + 'offb_NAV'
TRACK = NS + 'cxr_egoctrl_v1'
TRUTH = '/gazebo/model_states'
RAW = MAV+'setpoint_raw/local'
GOAL = NS+'goal'
MODE = NS+'nav_mode'
PLAN = NS+'planned'
SPLINE = NS+'ego/planning/bspline'
POSE = MAV+'local_position/pose'
STATE = MAV+'state'


def xyz(p):
    return [p.x, p.y, p.z]


def write_csv(path, header, rows):
    with path.open('w', newline='') as f:
        w = csv.writer(f)
        w.writerow(header)
        w.writerows(rows)


def rows(dataset):
    result = []
    for i in range(len(dataset.get('timestamp', []))):
        row = {k: v[i].item() for k, v in dataset.items()}
        result.append({k: (v if math.isfinite(v) else None) for k, v in row.items()})
    return result


def inspect_commands(commands, acknowledgments, fly):
    expected = [176, 400] if fly else []
    external = [c for c in commands if c['from_external']]
    internal = [c for c in commands if not c['from_external']]
    known = [c for c in internal if c['command'] == 1001 and
             c['source_system'] == c['source_component'] == c['target_system'] == c['target_component'] == 1
             and [c['param'+str(i)] for i in range(1, 5)] == [-3., -3., -1., -1.]
             and (not external or c['timestamp'] < external[0]['timestamp'])]
    unrecognized = []
    for i, c in enumerate(external):
        if (i >= len(expected) or c['command'] != expected[i] or c['source_system'] != 1
                or c['source_component'] != 240 or c['target_system'] != 1
                or c['param1'] != 1 or c['param2'] != (6 if i == 0 else 0)
                or c['target_component'] != (0 if i == 0 else 1)):
            unrecognized.append(c)
    matched = [a for a in acknowledgments if a['command'] in (176, 400)]
    pairs = (len(matched) == len(external) == len(expected) and
             all(a['command'] == c['command'] and not a['from_external'] and a['result'] == 0
                 and a['target_system'] == c['source_system'] and a['target_component'] == c['source_component']
                 and a['timestamp'] >= c['timestamp'] for a, c in zip(matched, external)))
    return dict(external=external, unauthorized_external=unrecognized, startup_gimbal=known,
                other_internal=[c for c in internal if c not in known], acknowledgments=acknowledgments,
                command_order=[c['command'] for c in external] == expected,
                authorized_and_acknowledged=bool(pairs and not unrecognized))


def check_mode(vs, ctrl, armed, failsafe, endpoint):
    start = np.flatnonzero(vs['nav_state'] == 14)
    if not len(start):
        return {}, False
    i = start[0]
    entry = int(vs['nav_state_timestamp'][i])
    valid = (vs['timestamp'] >= entry) & (vs['timestamp'] <= endpoint)
    armed_us = [int(x) for x in vs['armed_time'][valid] if x]
    arm = min(armed_us) if armed_us else 0
    takeoff_us = [int(x) for x in vs['takeoff_time'][valid] if x]
    control = (ctrl['timestamp'] >= entry) & (ctrl['timestamp'] <= endpoint)
    signal = (failsafe['timestamp'] >= entry) & (failsafe['timestamp'] <= endpoint)
    actuators = (armed['timestamp'] >= arm) & (armed['timestamp'] <= endpoint)
    mode = dict(entry_us=entry, armed_us=arm, takeoff_us=min(takeoff_us) if takeoff_us else 0,
                endpoint_us=endpoint, samples=int(valid.sum()), first_sample_us=int(vs['timestamp'][i]),
                last_log_status_us=int(vs['timestamp'][-1]),
                states=sorted(set(map(int, vs['nav_state'][valid]))),
                intentions=sorted(set(map(int, vs['nav_state_user_intention'][valid]))),
                entries=sorted(set(map(int, vs['nav_state_timestamp'][valid]))),
                preflight_disarmed=bool(vs['pre_flight_checks_pass'][i] and vs['arming_state'][i] == 1),
                failsafes=int(vs['failsafe'][valid].sum()),
                signal_lost=int(failsafe['offboard_control_signal_lost'][signal].sum()),
                offboard_enabled=int(ctrl['flag_control_offboard_enabled'][control].sum()),
                control_samples=int(control.sum()))
    ok = (entry < arm < mode['takeoff_us'] <= endpoint <= mode['last_log_status_us']
          and mode['states'] == mode['intentions'] == [14] and mode['entries'] == [entry]
          and mode['preflight_disarmed'] and not mode['failsafes'] and not mode['signal_lost']
          and signal.any() and mode['offboard_enabled'] == mode['control_samples'] > 0
          and actuators.any() and np.all(armed['armed'][actuators] == 1)
          and np.all(vs['arming_state'][valid & (vs['timestamp'] >= arm)] == 2))
    return mode, bool(ok)


def bag_data(path):
    counts = defaultdict(Counter)
    data = defaultdict(list)
    tracked = [TRUTH, STATE, POSE, GOAL, MODE, SPLINE, PLAN, RAW, '/rosout',
               NS+'lio/odom', NS+'lio/cloud', NS+'planner/cloud', MAV+'vision_pose/pose',
               NS+'mavlink/from', '/clock']
    with rosbag.Bag(str(path)) as bag:
        for name, msg, stamp, header in bag.read_messages(topics=tracked, return_connection_header=True):
            who = header['callerid']
            if isinstance(who, bytes):
                who = who.decode()
            counts[name][who] += 1
            t = stamp.to_sec()
            if name == TRUTH:
                j = msg.name.index('delivery_quad')
                data[name].append([t, *xyz(msg.pose[j].position), *xyz(msg.twist[j].linear)])
            elif name == POSE:
                data[name].append([t, *xyz(msg.pose.position)])
            elif name == STATE:
                data[name].append([t, msg.mode, msg.armed, msg.connected])
            elif name == MODE:
                data[name].append([t, msg.nav_mode])
            elif name == RAW:
                data[name].append([t, msg.type_mask, *xyz(msg.position), *xyz(msg.velocity),
                                   msg.header.stamp.to_sec(), msg.coordinate_frame, msg.yaw])
            elif name == GOAL:
                data[name].append([msg.header.stamp.to_sec(), *xyz(msg.pose.position),
                                  msg.header.frame_id, t])
            elif name == SPLINE:
                data[name].append([msg.start_time.to_sec(), msg.traj_id, t])
            elif name == PLAN:
                data[name].append([msg.header.stamp.to_sec(), msg.trajectory_id, *xyz(msg.position),
                                   *xyz(msg.velocity), t])
            elif name == '/rosout':
                text = msg.msg.strip()
                if msg.name == NAV and who == NAV and (text in ('TAKEOFF DONE!', 'wypt_reached',
                   'frame_id:invalid', 'No more valid waypoints', 'LANDING', 'RVIZ')
                   or text.startswith('sent_num=')):
                    data['events'].append([msg.header.stamp.to_sec(), text, t])
                if msg.name == NS+'mavros' and ('Time jump' in text or 'Unexpected command' in text
                                              or 'Flight software:' in text):
                    data['mavros_log'].append([t, text])
            elif name == NS+'mavlink/from' and msg.msgid == 148:
                data['version_reply_s'].append(t)
            elif name == '/clock':
                data[name].append(msg.clock.to_nsec())
    return data, counts


def near(series, t):
    # ModelStates is headerless. Use the first of the closest bag-receipt samples.
    return min(series, key=lambda row: abs(row[0]-t))


def arrival_records(data, expected):
    goals = data[GOAL]
    hits = [t for t, text, _ in data['events'] if text == 'wypt_reached']
    records = []
    for i, (g, hit) in enumerate(zip(goals, hits)):
        start = g[0]
        splines = [n for stamp, n, _ in data[SPLINE] if start <= stamp < hit]
        samples = [p for p in data[PLAN] if start <= p[0] < hit and p[1] in splines]
        vel = [p for p in data[RAW] if start <= p[0] < hit and p[1] == 3015]
        truth0 = near(data[TRUTH], start)
        truth1 = near(data[TRUTH], hit)
        local = max((p for p in data[POSE] if p[0] <= hit), key=lambda p: p[0])
        records.append(dict(index=i+1, goal_enu_m=g[1:4], sent_s=start, reached_s=hit,
                            trajectory_ids=splines, trajectory_samples=len(samples),
                            velocity_setpoints=len(vel), truth_start_enu_m=truth0[1:4],
                            truth_bag_s=truth1[0], truth_enu_m=truth1[1:4],
                            last_local_bag_s=local[0], last_local_enu_m=local[1:4]))
    expected_log = ['TAKEOFF DONE!']
    for i in range(len(expected)):
        expected_log.extend(['sent_num='+str(i), 'wypt_reached'])
    expected_log.append('frame_id:invalid')
    actual = [text for _, text, _ in data['events']]
    order_ok = (len(records) == len(goals) == len(hits) == len(expected)
                and actual == expected_log and all(g[1:4] == v and g[4] == 'map'
                for g, v in zip(goals, expected))
                and all(g[0] < hit and (i == 0 or hits[i-1] <= g[0])
                        for i, (g, hit) in enumerate(zip(goals, hits))))
    return records, order_ok


def review(run):
    profile = read_profile(run, historical=True)
    online = json.loads((run/'online.json').read_text())
    fly = online['action'] == '--script-start'
    effective = yaml.safe_load((run/'effective-params.yaml').read_text())['/waypoints']
    native = yaml.safe_load((run/'native-params.yaml').read_text())['/waypoints']
    # Archives from the first (two-goal) experiment have no count file.
    count_file = run/'route-count.txt'
    requested = int(count_file.read_text()) if count_file.exists() else 2
    goals = [[p['pose']['position'][a] for a in 'xyz'] for p in effective[:-1]]
    data, counts = bag_data(run/'flight.bag')
    arrivals, ordered = arrival_records(data, goals)
    (ulg,) = (run/'sitl/log').glob('*/*.ulg')
    log = ULog(str(ulg))

    def get(name):
        return log.get_dataset(name).data

    def optional(name):
        return next((d.data for d in log.data_list if d.name == name and d.multi_id == 0), {})

    vs = get('vehicle_status')
    ctrl = get('vehicle_control_mode')
    armed = get('actuator_armed')
    fs = get('failsafe_flags')
    landed = get('vehicle_land_detected')
    flags = get('estimator_status_flags')
    offb = get('offboard_control_mode')
    commands = inspect_commands(rows(optional('vehicle_command')), rows(optional('vehicle_command_ack')), fly)
    params = {k: log.initial_parameters.get(k) for k in
              ['SYS_AUTOSTART', 'EKF2_GPS_CTRL', 'EKF2_EV_CTRL', 'EKF2_HGT_REF',
               'EKF2_EV_DELAY', 'EKF2_BARO_CTRL', 'COM_OF_LOSS_T']}
    expected_publishers = {STATE: NS+'mavros', POSE: NS+'mavros', RAW: TRACK, TRUTH: '/gazebo',
                           NS+'lio/odom': '/sensor_lio', NS+'lio/cloud': '/sensor_lio',
                           MAV+'vision_pose/pose': NS+'bridge'}
    if fly:
        expected_publishers.update({GOAL: NAV, MODE: NAV, SPLINE: NS+'ego', PLAN: NS+'trajectory'})
    if (run/'body-cloud.csv').is_file():
        expected_publishers[NS+'planner/cloud'] = '/planner_self_filter'
    clock = np.array(data['/clock'], dtype=np.int64)
    checks = dict(online=online['online_ok'], clean_exit=(run/'exit.log').read_text().strip() == 'namespace_exit=0',
                  native_route=(requested in (2, 7) and len(native) == 7 and len(goals) == requested
                                and effective[:-1] == native[:requested]
                                and all(type(v) is float for p in effective[:-1]
                                        for part in p['pose'].values() for v in part.values())
                                and effective[-1]['header']['frame_id'] == 'invalid'),
                  sim_and_fusion=(params['SYS_AUTOSTART'] == 19991 and profile.matches(params, flags)),
                  original_publishers=all(set(counts[k]) == {v} for k,v in expected_publishers.items()),
                  commands=commands['command_order'] and commands['authorized_and_acknowledged'],
                  clock_in_order=(len(clock)>1 and np.all(np.diff(clock)>=0)))
    ready = next((e for e in online['events'] if e['event'] == 'ready'), None)
    ready_s = ready['sim_s'] if ready else 0
    standby = [p for p in data[RAW] if ready_s-2 <= p[0] <= ready_s]
    times = [p[0] for p in standby]
    checks['original_standby'] = bool(times and times[-1]-times[0] > 1 and
        max(np.diff(times+[ready_s])) < .5 and all(p[1] == 3015 and p[5:8] == [0.,0.,0.]
        and p[9] == 1 and p[10] == 0 for p in standby))
    summary = dict(run=run.name, action=online['action'], requested_waypoints=requested, stage=online['stage'],
                   reason=online.get('reason'), bag='flight.bag', ulog=str(ulg.relative_to(run)),
                   parameters=params, height_profile=profile.name, ulog_dropouts=len(log.dropouts),
                   checks=checks, commands=commands,
                   ros_topics=counts, mavros_log=data['mavros_log'], version_reply_s=data['version_reply_s'],
                   controller_log=data['events'], dispatches=data[GOAL], splines=data[SPLINE], arrivals=arrivals,
                   ready=ready, clock_backsteps=int((np.diff(clock)<0).sum()),
                   clock_max_step_s=float(np.max(np.diff(clock))*1e-9))
    if fly:
        end = round(arrivals[-1]['reached_s']*1e6) if ordered else int(vs['timestamp'][-1])
        mode, checks['continuous_offboard'] = check_mode(vs, ctrl, armed, fs, end)
        summary['mode'] = mode
        if mode:
            entry, arm = mode['entry_us'], mode['armed_us']
            calls = commands['external']
            checks['mode_before_normal_arm'] = (len(calls) == 2 and
                calls[0]['timestamp'] <= entry < calls[1]['timestamp'] <= arm and
                any(e['event'] == 'offboard_confirmed' and e['entry_us'] == entry
                    and e['px4_us'] < calls[1]['timestamp'] and not e['armed'] for e in online['events']))
            states = [s for s in data[STATE] if entry <= round(s[0]*1e6) <= end]
            checks['mavros_state'] = (bool(states) and all(s[1] == 'OFFBOARD' and s[3] for s in states)
                                      and not states[0][2] and states[-1][2])
            summary['mavros_mission_samples'] = len(states)
            check_end = min(int(np.searchsorted(vs['timestamp'], end)), len(vs['timestamp'])-1)
            checks['status_covers_endpoint'] = bool(vs['timestamp'][check_end] >= end and
                vs['nav_state_timestamp'][check_end] == entry and vs['nav_state'][check_end] == 14
                and vs['arming_state'][check_end] == 2 and not vs['failsafe'][check_end])
            summary['status_after_endpoint_us'] = int(vs['timestamp'][check_end])
            air = landed['timestamp'][(landed['landed'] == 0) & (landed['timestamp'] >= arm)]
            first_air = int(air[0]) if len(air) else 0
            summary['landed_false_us'] = first_air
            ground = near(data[TRUTH], arm*1e-6)
            summary['ground_at_arm'] = ground[:4]
            takeoff = next((t for t,text,_ in data['events'] if text == 'TAKEOFF DONE!'), None)
            above = near(data[TRUTH], takeoff) if takeoff else None
            summary['takeoff_done_truth'] = above[:4] if above else None
            motors = get('actuator_motors')
            span = (motors['timestamp'] >= first_air) & (motors['timestamp'] <= end)
            summary['motor_samples'] = int(span.sum())
            summary['motors_active'] = [bool(np.any(motors['control[%d]'%k][span]>0)) for k in range(4)]
            nav = [v for i, (_, v) in enumerate(data[MODE]) if not i or v != data[MODE][i-1][1]]
            summary['nav_modes'] = nav
            checks['powered_takeoff'] = (bool(above) and 0 < arm < first_air < end
                and above[3] > ground[3] and nav == [3,1] and all(summary['motors_active'])
                and data[GOAL] and takeoff < data[GOAL][0][0])
            window = (offb['timestamp'] >= entry) & (offb['timestamp'] <= end)
            summary['offboard_inputs'] = dict(position=int(offb['position'][window].sum()),
                                              velocity=int(offb['velocity'][window].sum()))
            summary['raw_through_endpoint'] = sum(entry <= round(p[0]*1e6) <= end for p in data[RAW])
        checks['ordered_reaches'] = ordered
        checks['ego_trajectory_tracking'] = bool(arrivals) and all(a['trajectory_ids'] and
                a['trajectory_samples'] > 0 and a['velocity_setpoints'] > 0 for a in arrivals)
        # The original controller is the arrival authority. This only tests
        # direction of motion on each leg, without a radius or dwell test.
        checks['gazebo_motion'] = bool(arrivals) and all(np.dot(
            np.subtract(a['truth_enu_m'], a['truth_start_enu_m']),
            np.subtract(a['goal_enu_m'], a['truth_start_enu_m'])) > 0 for a in arrivals)
    else:
        checks['remained_disarmed'] = (online['action'] == '--check' and
             np.all(vs['arming_state'] == 1) and not armed['armed'].any() and
             not (vs['nav_state'] == 14).any() and not data[GOAL] and not data[MODE]
             and not data[SPLINE] and not data[PLAN] and not commands['external'])
    summary['checks'] = {k:bool(v) for k,v in checks.items()}
    summary['failed'] = [k for k,v in summary['checks'].items() if not v]
    summary['result'] = 'FAIL' if summary['failed'] else ('FLIGHT_PASS' if fly else 'CHECK_ONLY_PASS')
    write_csv(run/'gazebo.csv', ['bag_s','x_m','y_m','z_m','vx_mps','vy_mps','vz_mps'], data[TRUTH])
    write_csv(run/'dispatch.csv', ['stamp_s','signal','bag_s'], data['events'])
    write_csv(run/'mavros-state.csv', ['bag_s','mode','armed','connected'], data[STATE])
    write_csv(run/'local-pose.csv', ['bag_s','x_m','y_m','z_m'], data[POSE])
    write_csv(run/'commands.csv', ['bag_s','mask','px','py','pz','vx','vy','vz','header_s','frame','yaw'], data[RAW])
    write_csv(run/'planned.csv', ['header_s','trajectory_id','x','y','z','vx','vy','vz','bag_s'], data[PLAN])
    keys = ('timestamp','nav_state','nav_state_user_intention','nav_state_timestamp','arming_state',
            'pre_flight_checks_pass','failsafe','armed_time','takeoff_time')
    write_csv(run/'px4-status.csv', keys, zip(*(vs[k] for k in keys)))
    (run/'review.json').write_text(json.dumps(summary, indent=2, allow_nan=False, ensure_ascii=False)+'\n')
    return summary


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    report = review(parser.parse_args().run.resolve())
    print(report['result'], report['run'], report['failed'])
    print(json.dumps(report['arrivals'], indent=2))
    sys.exit(int(bool(report['failed'])))
