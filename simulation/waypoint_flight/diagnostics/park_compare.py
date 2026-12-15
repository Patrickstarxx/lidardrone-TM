#!/usr/bin/env python3
"""Offline comparison of initial conditions, takeoff and native reaching events."""
import argparse
import csv
import json
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np
from pyulog import ULog


def save(file, rows):
    with file.open('w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(dict.fromkeys(k for row in rows for k in row)))
        w.writeheader()
        w.writerows(rows)


def nearest(d, times, key):
    t = d['timestamp'] / 1e6
    j = np.searchsorted(t, times).clip(1, len(t)-1)
    j -= np.abs(times-t[j-1]) <= np.abs(times-t[j])
    return d[key][j]


def examine(label, path, out):
    r = json.loads((path/'review.json').read_text())
    world = ET.parse(path/'assembled.world').find('world')
    mode = r.get('mode', {})
    tready = (r.get('ready') or {}).get('sim_s')
    names = ['sensor_combined', 'vehicle_local_position', 'vehicle_local_position_groundtruth',
             'vehicle_land_detected',
             'estimator_status_flags', 'estimator_states', 'estimator_aid_src_baro_hgt',
             'vehicle_thrust_setpoint', 'vehicle_air_data', 'vehicle_status']
    u = ULog(str(path/r['ulog']), message_name_filter_list=names)
    d = {v.name:v.data for v in u.data_list if v.multi_id == 0}
    entry = mode.get('entry_us', 0)/1e6 or tready or d['vehicle_status']['timestamp'][-1]/1e6
    c = r['commands']
    info = dict(label=label, folder=path.name, profile=r.get('height_profile', 'ev'),
                scene=world.get('name'), step_s=world.findtext('physics/max_step_size'),
                result=r['result'], reason=r.get('reason'), ready_s=tready,
                reference_s=entry, sent=len(r['dispatches']), reached=len(r['arrivals']),
                splines=len(r['splines']), startup_1001=len(c['startup_gimbal']),
                external=' '.join(str(k['command']) for k in c['external']),
                unexpected_external=len(c['unauthorized_external']), ulog_dropouts=len(u.dropouts))
    g = np.loadtxt(str(path/'gazebo.csv'), delimiter=',', skiprows=1)
    a, p, e = (d[k] for k in ('sensor_combined', 'vehicle_local_position', 'estimator_states'))
    def before(stamps):
        t = np.asarray(stamps)/1e6
        return (t >= entry-5) & (t < entry)
    accel = a['accelerometer_m_s2[2]'][before(a['timestamp'])].astype(float)
    plane = g[(g[:,0] >= entry-5) & (g[:,0] < entry)]
    info.update(ground_imu_n=len(accel), ground_imu_z_mean_m_s2=np.mean(accel),
                ground_imu_z_std_m_s2=np.std(accel), ground_bias_m_s2=np.median(e['states[15]'][before(e['timestamp'])]),
                ground_local_z_m=-np.median(p['z'][before(p['timestamp'])]),
                ground_truth_z_m=np.median(plane[:,3]), ground_truth_vz_std_m_s=np.std(plane[:,6]),
                first_ekf_output_s=e['timestamp'][0]/1e6)
    if not mode or not mode.get('armed_us'):
        return info
    arm = mode['armed_us']/1e6
    end = mode['endpoint_us']/1e6
    within = (g[:,0] >= arm) & (g[:,0] <= end)
    high = g[within][np.argmax(g[within,3])]
    tp = p['timestamp']/1e6
    info.update(arm_s=arm, end_s=end, peak_truth_s=high[0], peak_truth_z_m=high[3],
                peak_local_z_m=max(-p['z'][(tp >= arm) & (tp <= end)]),
                nav_modes=' '.join(map(str, mode['states'])), failsafes=mode['failsafes'],
                signal_lost=mode['signal_lost'], offboard_samples=mode['offboard_enabled'],
                continuous_offboard=r['checks'].get('continuous_offboard'))
    if r.get('takeoff_done_truth'):
        t = next(t for t,text,_ in r['controller_log'] if text == 'TAKEOFF DONE!')
        info.update(native_takeoff_s=t, local_at_takeoff_m=-nearest(p, np.array([t]), 'z')[0],
                    truth_at_takeoff_m=r['takeoff_done_truth'][3])
    if len(r['arrivals']) >= 5:
        w = r['arrivals'][4]
        info.update(p5_s=w['reached_s'], p5_target_m=w['goal_enu_m'][2], p5_local_m=w['last_local_enu_m'][2],
                    p5_truth_m=w['truth_enu_m'][2])
    if r['arrivals'] and 'vehicle_local_position_groundtruth' in d:
        # Both worlds use the pinned plugin default home of 488 m with an
        # empty SITL environment. This is a second recording of the same truth.
        if world.find('spherical_coordinates') is not None:
            raise ValueError('Inspect the world altitude before comparing simulator truth')
        gt = d['vehicle_local_position_groundtruth']
        rows = []
        for event in r['arrivals']:
            t = event['reached_s']
            j = np.argmin(np.abs(gt['timestamp'] / 1e6-t))
            ref_alt = float(gt['ref_alt'][j])
            z = ref_alt - float(gt['z'][j]) - 488.
            start = np.array(event['truth_start_enu_m'])
            target = np.array(event['goal_enu_m'])
            truth = np.array(event['truth_enu_m'])
            rows.append(dict(index=event['index'], event_s=t, signal='wypt_reached',
                        goal_z=target[2], local_z=event['last_local_enu_m'][2],
                        model_z=truth[2], ulog_truth_s=gt['timestamp'][j]/1e6,
                        ref_alt_m=ref_alt, down_z=gt['z'][j], home_alt_m=488.,
                        ulog_truth_z=z, ulog_minus_model_z=z-truth[2],
                        motion_dot_m2=float(np.dot(truth-start, target-start))))
        save(out/(label+'-truth.csv'), rows)
    b = d['estimator_aid_src_baro_hgt']
    q = d['vehicle_air_data']
    pressure0 = np.median(q['baro_alt_meter'][before(q['timestamp'])])
    start = np.flatnonzero((tp >= arm) & (tp <= min(end, arm+20)))
    t = tp[start]
    f = d['estimator_status_flags']
    table = dict(time_s=t, from_arm_s=t-arm, truth_z_m=np.interp(t, g[:,0], g[:,3]), local_z_m=-p['z'][start],
                 truth_vz=np.interp(t, g[:,0], g[:,6]), local_vz=-p['vz'][start],
                 pressure_z_ground_aligned=nearest(q,t,'baro_alt_meter')-pressure0+info['ground_truth_z_m'],
                 obs_up_m=-nearest(b,t,'observation'), baro_innovation=nearest(b,t,'innovation'),
                 fused=nearest(b,t,'fused'), ground_effect=nearest(f,t,'cs_gnd_effect'),
                 bias_z=nearest(e,t,'states[15]'), thrust_up=-nearest(d['vehicle_thrust_setpoint'],t,'xyz[2]'),
                 landed=nearest(d['vehicle_land_detected'],t,'landed'))
    save(out/(label+'-takeoff.csv'), [dict(zip(table, row)) for row in zip(*table.values())])
    return info


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('out', type=Path)
    parser.add_argument('run', nargs='+', help='label=/absolute/path/to/waypoints.run')
    args = parser.parse_args()
    args.out.mkdir(exist_ok=True, parents=True)
    rows = []
    for arg in args.run:
        label, directory = arg.split('=', 1)
        if not label.replace('_','').replace('-','').isalnum():
            raise ValueError('invalid label')
        item = examine(label, Path(directory), args.out)
        rows.append(item)
        print(label, item['result'], item['reached'], 'imu std %.4f, bias %.4f' %
              (item['ground_imu_z_std_m_s2'], item['ground_bias_m_s2']))
    save(args.out/'comparison.csv', rows)


if __name__ == '__main__':
    main()
