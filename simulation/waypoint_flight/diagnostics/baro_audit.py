#!/usr/bin/env python3
"""Read-only comparison of a waypoint flight. No ROS node, publishers or flight criteria."""
import argparse
import csv
import json
from pathlib import Path

import numpy as np
from pyulog import ULog
import rosbag

NS = '/delivery_sim/'
POSE = NS + 'mavros/local_position/pose'
VISION = NS + 'mavros/vision_pose/pose'
LIO = NS + 'lio/odom'
GOAL = NS + 'goal'
NAV = NS + 'offb_NAV'


def dump(path, value):
    def convert(v):
        return v.item() if isinstance(v, np.generic) else v.tolist()
    path.write_text(json.dumps(value, default=convert, indent=2, allow_nan=False) + '\n')


def write_csv(path, cols, rows):
    with path.open('w', newline='') as f:
        w = csv.writer(f)
        w.writerow(cols.split())
        w.writerows(rows)


def bag_positions(run, out):
    topics = {POSE: ('local', NS+'mavros'), VISION: ('bridge', NS+'bridge'),
              LIO: ('lio', '/sensor_lio'), GOAL: ('goal', NAV)}
    series = {name: [] for name, _ in topics.values()}
    events = []
    with rosbag.Bag(str(run/'flight.bag'), 'r') as bag:
        for topic, msg, t, header in bag.read_messages(
                topics=[*topics, '/rosout'], return_connection_header=True):
            source = header['callerid']
            if isinstance(source, bytes):
                source = source.decode('utf-8')
            if topic == '/rosout':
                if source == NAV and msg.name == NAV:
                    s = msg.msg.strip()
                    if s in ('wypt_reached', 'TAKEOFF DONE!', 'frame_id:invalid') or s.startswith('sent_num='):
                        events.append([msg.header.stamp.to_sec(), s, t.to_sec()])
                continue
            name, expected = topics[topic]
            if source != expected:
                raise ValueError((topic, source, expected))
            p = msg.pose.pose.position if topic == LIO else msg.pose.position
            series[name].append([t.to_sec(), msg.header.stamp.to_sec(), p.x, p.y, p.z])
    write_csv(out/'controller.csv', 'event_s text bag_s', events)
    for name in series:
        series[name] = np.array(series[name])
        write_csv(out/(name+'.csv'), 'bag_s header_s x_m y_m z_m', series[name])
    return events, series


def window(d, lo, hi):
    return (d['timestamp'] >= lo) & (d['timestamp'] <= hi)


def summarize(data, lo, hi):
    fields = {
        'estimator_status_flags': ['cs_ev_pos', 'cs_baro_hgt', 'cs_ev_hgt', 'cs_ev_vel',
                                   'cs_ev_yaw', 'cs_gps', 'cs_gps_hgt', 'cs_gps_yaw', 'cs_rng_hgt'],
        'estimator_selector_status': ['primary_instance'],
        'vehicle_status': ['nav_state', 'nav_state_user_intention', 'arming_state',
                           'nav_state_timestamp', 'failsafe'],
        'vehicle_control_mode': ['flag_control_offboard_enabled'],
        'failsafe_flags': ['offboard_control_signal_lost'],
        'vehicle_local_position': ['xy_valid', 'z_valid', 'xy_reset_counter', 'z_reset_counter',
                                   'vxy_reset_counter', 'vz_reset_counter'],
        'estimator_aid_src_baro_hgt': ['fused', 'innovation_rejected'],
        'estimator_aid_src_ev_hgt': ['fused', 'innovation_rejected'],
        'estimator_aid_src_ev_pos': ['fused', 'innovation_rejected'],
    }
    stats = {}
    for topic, keys in fields.items():
        if topic not in data:
            stats[topic] = None
            continue
        d = data[topic]
        span = window(d, lo, hi)
        t = d['timestamp'][span]
        a = {'n': len(t)}
        if len(t):
            a.update(first_us=t[0], last_us=t[-1])
        for k in keys:
            if k in d:
                a[k] = {str(int(x)): int(n) for x, n in zip(*np.unique(d[k][span], return_counts=True))}
        stats[topic] = a
    return stats


def prior(t, rows):
    i = np.searchsorted(rows[:, 0], t, side='right') - 1
    if i < 0:
        raise ValueError('No message at or before '+str(t))
    return rows[i]


def compare(run, out):
    out.mkdir(exist_ok=True, parents=True)
    review = json.loads((run/'review.json').read_text())
    mode = review['mode']
    lo, hi = mode['entry_us'], mode['endpoint_us']
    entry = lo/1e6
    end = hi/1e6
    events, series = bag_positions(run, out)
    hits = [t for t, msg, _ in events if msg == 'wypt_reached']
    if hits != [r['reached_s'] for r in review['arrivals']]:
        raise ValueError('Mismatch between original arrival messages and review.json')
    u = ULog(str(run/review['ulog']))
    data = {d.name:d.data for d in u.data_list if d.multi_id == 0}
    p = data['vehicle_local_position']
    pressure = data['vehicle_air_data']
    ev = data['vehicle_visual_odometry']
    truth = np.loadtxt(str(run/'gazebo.csv'), delimiter=',', skiprows=1, ndmin=2)
    plan = np.loadtxt(str(run/'planned.csv'), delimiter=',', skiprows=1, ndmin=2)
    local, lio, bridge = (series[n] for n in ('local', 'lio', 'bridge'))
    # Use uORB publication time, not timestamp_sample. NED z is positive down.
    sources = dict(gz=(truth[:, 0], truth[:, 3]), local=(local[:, 0], local[:, 4]),
                   lio=(lio[:, 0], lio[:, 4]), bridge=(bridge[:, 0], bridge[:, 4]),
                   px4=(p['timestamp']/1e6, -p['z']), ev=(ev['timestamp']/1e6, -ev['position[2]']),
                   baro=(pressure['timestamp']/1e6, pressure['baro_alt_meter']))
    # Normalize every stream to its own static median over the same five seconds.
    rest = (entry - 5., entry)
    def baseline(t, z):
        sample = z[(t >= rest[0]) & (t < rest[1])]
        if not len(sample) or not np.all(np.isfinite(sample)):
            raise ValueError('No finite preflight height')
        return float(np.median(sample))
    bases = {k:baseline(*v) for k, v in sources.items()}
    stats = summarize(data, lo, hi)
    if any(np.any(np.diff(s[0]) < 0) for s in sources.values()):
        raise ValueError('Time reversal, inspect log')
    # Sample the flight at PX4 local-position publication times for descriptive traces.
    t = np.unique(np.r_[entry, p['timestamp'][window(p, lo, hi)]/1e6, end, hits])
    values = {k: np.interp(t, *s) for k, s in sources.items()}
    # Do not draw a fictitious LIO path across a missing scan sequence.
    # The held samples reflect what each topic last reported, not new measurements.
    for k in ('lio', 'bridge', 'ev'):
        stamps, z = sources[k]
        ids = np.searchsorted(stamps, t, side='right')-1
        if ids.min() < 0:
            raise ValueError('Missing pre-mission observations for ' + k)
        values[k] = z[ids]
    lio_age = t-lio[np.searchsorted(lio[:, 0], t, side='right')-1, 0]
    rise = {k: z-bases[k] for k, z in values.items()}
    gaps = {k:rise['gz']-rise[k] for k in sources if k != 'gz'}
    xyz = [np.interp(t, a[:, 0], a[:, i]) for a, offset in ((truth, 1), (local, 2))
           for i in (offset, offset+1)]
    planned = np.interp(t, plan[:, 0], plan[:, 4], left=np.nan, right=np.nan)
    names = ['sim_s', 'gz_x', 'gz_y','local_x','local_y','plan_z', 'lio_age_s']
    names.extend(k+'_z' for k in sources)
    names.extend(k+'_rise' for k in sources)
    names.extend('gz_minus_'+k+'_rise' for k in gaps)
    write_csv(out/'height-trace.csv', ' '.join(names),
              zip(t, *xyz, planned, lio_age, *values.values(), *rise.values(), *gaps.values()))

    rows = []
    details = []
    for a in review['arrivals']:
        i = a['index']
        hit = a['reached_s']
        q = int(np.searchsorted(t, hit))
        target = np.array(a['goal_enu_m'])
        last = prior(hit, local)
        g = np.array(a['truth_enu_m'])
        j = np.argmin(abs(truth[:, 0]-hit))
        if (not np.array_equal(last[2:5], a['last_local_enu_m'])
                or not np.array_equal(g, truth[j, 1:4])
                or not np.array_equal(series['goal'][i-1, 2:5], target)):
            raise ValueError('Disagreement between logged poses and review for point '+str(i))
        l = last[2:5]
        previous_lio = prior(hit, lio)
        rows.append([i, a['sent_s'], hit, 'wypt_reached', *target, last[0], *l, truth[j, 0], *g,
                     g[2]-target[2], g[2]-l[2], last[1], previous_lio[0], previous_lio[4],
                     values['px4'][q], values['ev'][q], rise['baro'][q], rise['gz'][q], rise['px4'][q],
                     gaps['px4'][q], gaps['lio'][q], ' '.join(map(str, a['trajectory_ids'])),
                     a['trajectory_samples'], a['velocity_setpoints']])
        details.append(dict(i=i, t=hit, goal=target, local=l, gz=g, dz_gz_goal=g[2]-target[2],
                            dz_gz_local=g[2]-l[2], gz_minus_px4_rise=gaps['px4'][q],
                            gz_minus_lio_rise=gaps['lio'][q]))
    write_csv(out/'waypoints.csv',
              'index sent_s hit_s signal target_x target_y target_z local_bag_s local_x local_y local_z '
              'gz_bag_s gz_x gz_y gz_z gz_minus_target_z gz_minus_local_z local_header_s lio_bag_s '
              'lio_z px4_z ev_z baro_rise gz_rise px4_rise gz_minus_px4_rise gz_minus_lio_rise '
              'spline_ids trajectory_samples velocity_setpoints', rows)
    def extent(x):
        j = np.argmax(abs(x))
        return dict(minimum=np.min(x), maximum=np.max(x), peak_abs=np.abs(x[j]), peak_s=t[j], final=x[-1])
    changes = [a for a in u.changed_parameters if a[1] in review['parameters'] and lo <= a[0] <= hi]
    result = dict(run=run.name, result=review['result'], mode=mode, first_s=entry, last_s=end, events=events,
                  profile=review.get('height_profile', 'ev'), params=review['parameters'],
                  param_changes=changes, ulog_dropouts=len(u.dropouts), rest_s=rest, rest_m=bases,
                  stats=stats, legs=details, gz_world_z=extent(values['gz']),
                  gz_minus_rise={k:extent(d) for k, d in gaps.items()},
                  max_truth_sample_offset_s=max((abs(a['truth_bag_s']-a['reached_s'])
                                                 for a in review['arrivals']), default=None),
                  max_local_age_s=max((a['reached_s']-a['last_local_bag_s']
                                      for a in review['arrivals']), default=None))
    dump(out/'height.json', result)
    print(run.name, result['result'], len(hits), 'reached')
    for a in details:
        print(a['i'], '%.4f' % a['t'], 'local', np.round(a['local'], 3), 'gz', np.round(a['gz'], 3))
    print('ground-relative difference GZ-PX4', result['gz_minus_rise']['px4'])


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('out', type=Path)
    args = parser.parse_args()
    compare(args.run.resolve(), args.out.resolve())
