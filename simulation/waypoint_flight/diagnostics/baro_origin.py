#!/usr/bin/env python3
"""Separate baro origin, measurement error and EKF output using the recorded PX4 v1.15 data."""
import argparse
from pathlib import Path
import json
import xml.etree.ElementTree as ET

import numpy as np
from pyulog import ULog
from baro_audit import dump, write_csv


def transitions(d, name):
    ix = np.r_[0, np.flatnonzero(np.diff(d[name]))+1]
    return [[float(d['timestamp'][j])/1e6, int(d[name][j])] for j in ix]


def describe(x):
    return dict(n=len(x), low=np.min(x), median=np.median(x), high=np.max(x))


def audit(run, out):
    out.mkdir(exist_ok=True, parents=True)
    r = json.loads((run/'review.json').read_text())
    mode = r.get('mode', {})
    end = mode.get('endpoint_us', r['ready']['sim_s']*1e6)/1e6
    entry = mode.get('entry_us', r['ready']['sim_s']*1e6)/1e6
    names = ['estimator_aid_src_baro_hgt', 'vehicle_air_data', 'estimator_status_flags',
             'vehicle_local_position', 'estimator_states', 'vehicle_status', 'failsafe_flags']
    u = ULog(str(run/r['ulog']), message_name_filter_list=names)
    d = {k.name: k.data for k in u.data_list if k.multi_id == 0}
    a, b = d['vehicle_air_data'], d['estimator_aid_src_baro_hgt']
    f, v, e = d['estimator_status_flags'], d['vehicle_local_position'], d['estimator_states']
    g = np.loadtxt(str(run/'gazebo.csv'), delimiter=',', skiprows=1, ndmin=2)
    spawn = ET.parse(run/'assembled.world').find(".//model[@name='delivery_quad']").findtext('pose')
    params = u.initial_parameters
    ta = a['timestamp_sample'].astype(np.int64)
    tb = b['timestamp_sample'].astype(np.int64)
    # setBaroData() removes the configured delay and half a running EKF step.
    # Choose the closest sample to the nominal midpoint. Exclude uncovered edges.
    adj = tb + round(params['EKF2_BARO_DELAY']*1e3)
    target = adj + params['EKF2_PREDICT_US']/2.
    j = np.searchsorted(ta, target).clip(1, len(ta)-1)
    j -= abs(ta[j-1]-target) <= abs(ta[j]-target)
    keep = (adj >= ta[0]) & (target <= ta[-1]+params['EKF2_PREDICT_US'])
    j = j[keep]
    t = b['timestamp'][keep]/1e6
    delta = ta[j] - adj[keep]
    pressure = a['baro_alt_meter'][j].astype(float)
    up = -b['observation'][keep].astype(float)
    offset = pressure-up
    use = b['fused'][keep]
    when = ta[j]/1e6
    gz = np.interp(when, g[:, 0], g[:, 3])
    px = np.interp(when, v['timestamp']/1e6, -v['z'])
    pre = (when >= entry-5) & (when < entry)
    active = ((t >= entry) & (t <= end)) if mode else pre
    flags = {k:transitions(f, k) for k in ('cs_baro_hgt', 'cs_ev_hgt', 'cs_ev_pos',
             'cs_gnd_effect', 'cs_in_air', 'cs_gps', 'cs_fake_hgt') if k in f}
    start = next(s for s, value in flags['cs_baro_hgt'] if value == 1)
    fused = t[np.asarray(use, bool)]
    # Ground-relative pressure only for diagnosis; the aircraft never sees this calculation.
    baro0 = np.median(pressure[pre])
    gz0 = np.median(gz[pre])
    baro_world = pressure - baro0 + gz0
    write_csv(out/'baro-pairs.csv',
              'aid_publish_s aid_sample_s pressure_sample_s half_step_us baro_alt_m obs_up_m '
              'inferred_offset_m fused gz_z px4_z baro_ground_aligned_z gz_minus_aligned_baro '
              'ground_reference_term obs_minus_px4 gz_minus_px4',
              zip(t, tb[keep]/1e6, when, delta, pressure, up, offset, use, gz, px, baro_world,
                  gz-baro_world, baro_world-up, up-px, gz-px))
    def state_at(s):
        i = np.argmin(abs(e['timestamp']/1e6-s))
        return dict(pub_s=e['timestamp'][i]/1e6, sample_s=e['timestamp_sample'][i]/1e6,
                    z_up=-e['states[9]'][i], vz_up=-e['states[6]'][i],
                    gz_z_at_pub=np.interp(e['timestamp'][i]/1e6, g[:, 0], g[:, 3]))
    ts = e['timestamp']/1e6
    z = (ts <= entry)
    write_csv(out/'initialization.csv',
              'pub_s sample_s state_up_m state_vup_mps accel_bias_body_z gz_z_pub gz_vz_pub',
              zip(ts[z], e['timestamp_sample'][z]/1e6, -e['states[9]'][z], -e['states[6]'][z],
                  e['states[15]'][z], np.interp(ts[z], g[:, 0], g[:, 3]), np.interp(ts[z], g[:, 0], g[:, 6])))
    report = dict(name=run.name, profile=r.get('height_profile', 'ev'), result=r['result'],
                  run_type='flight' if mode else 'check', entry_or_check_s=entry,
                  spawn_pose=spawn, first_truth=g[0], gz_ground_m=gz0, ground_pressure_alt_m=baro0,
                  ground_observation_up_m=np.median(up[pre]), ground_local_up_m=np.median(px[pre]),
                  ground_initial_gap_m=gz0-np.median(px[pre]),
                  baro_active_s=start, first_fused_s=fused[0], first_filter_log=state_at(0),
                  at_baro_start=state_at(start), at_baro_first_fused=state_at(fused[0]),
                  flight_or_check_barometer=dict(
                      count=int(active.sum()), half_step_us=describe(delta[active]),
                      distinct_air_times=len(np.unique(ta[j][active])), offsets_m=describe(offset[active]),
                      ground_reference_term_m=describe(baro_world[active]-up[active]),
                      pressure_residual_m=describe(gz[active]-baro_world[active]),
                      fusion_dynamics_term_m=describe(up[active]-px[active]),
                      total_gz_minus_px4_m=describe(gz[active]-px[active])),
                  flag_history=flags, nav_history=transitions(d['vehicle_status'], 'nav_state'),
                  offboard_loss_history=transitions(d['failsafe_flags'], 'offboard_control_signal_lost'),
                  reset_history=transitions(v, 'z_reset_counter'))
    dump(out/'origin.json', report)
    print(run.name, r['result'], 'first, baro-active, start-z, obs, ground-local, ground-gz',
          np.round([ts[0], start, report['at_baro_start']['z_up'], np.median(up[pre]), np.median(px[pre]), gz0], 4))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('out', type=Path)
    args = parser.parse_args()
    audit(args.run, args.out)
