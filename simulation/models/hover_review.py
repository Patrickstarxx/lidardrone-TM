#!/usr/bin/env python3
"""Compare recorded delivery_quad world height, PX4 height and height aids."""
import argparse
import csv
from pathlib import Path
import json

import numpy as np
from pyulog import ULog


def review(poses, ulg):
    rows = list(csv.DictReader(poses.open()))
    t = np.array([float(x['t']) for x in rows])
    heights = np.array([float(x['z']) for x in rows])
    s = np.array([x['phase'] == 'rest' for x in rows])
    h = np.array([x['phase'] == 'hover' for x in rows])
    if not s.any() or not h.any():
        raise ValueError('rest and hover phases are required')
    u = ULog(str(ulg))
    if u.file_corruption:
        raise ValueError('ULog corrupted')
    def trace(name, key, sign=1, sampled=False, instance=0, hold=False):
        d = u.get_dataset(name, instance).data
        stamp = (d['timestamp_sample'] if sampled and 'timestamp_sample' in d
                 and np.all(d['timestamp_sample'] > 0) else d['timestamp'])
        tt = stamp.astype(float)/1e6
        arr = sign*d[key].astype(float)
        ok = np.isfinite(arr)
        if sum(ok) < 2 or np.any(np.diff(tt[ok]) < 0):
            raise ValueError('invalid trace: ' + name + '/' + key)
        if hold:
            indices = np.searchsorted(tt[ok], t, side='right') - 1
            return np.where(indices >= 0, arr[ok][np.maximum(indices, 0)], np.nan)
        return np.interp(t, tt[ok], arr[ok], left=np.nan, right=np.nan)
    def stat(a, mask=h):
        x = a[mask & np.isfinite(a)]
        if len(x) < 2:
            raise ValueError('incomplete trace in requested window')
        return dict(samples=len(x), mean=float(x.mean()), first=float(x[0]),
                    last=float(x[-1]), min=float(x.min()), max=float(x.max()))
    px4 = trace('vehicle_local_position', 'z', -1, True)
    home = trace('home_position', 'z', -1, hold=True)
    target = trace('trajectory_setpoint', 'position[2]', -1)
    ref = trace('vehicle_local_position', 'ref_alt', 1, True)
    gps = trace('vehicle_gps_position', 'altitude_msl_m', 1, True)
    gps_obs = trace('estimator_aid_src_gnss_hgt', 'observation', -1, True)
    baro_obs = trace('estimator_aid_src_baro_hgt', 'observation', -1, True)
    pressure = trace('sensor_baro', 'pressure', 1, True)
    # Standard-atmosphere approximation, used only for differential comparison.
    baro_rel = 44330. * (1 - (pressure/101325.)**.19029495)
    z0 = float(np.median(heights[s]))
    p0 = float(np.nanmedian(px4[s]))
    true_agl = heights-z0
    takeoff_alt = float(u.initial_parameters['MIS_TAKEOFF_ALT'])
    ap = u.get_dataset('vehicle_status').data
    result = dict(
        clock='Gazebo simulation seconds and corresponding PX4 boot timestamps; '
              'interpolation at Gazebo samples, unknown phases excluded',
        hover_time=[float(t[h][0]), float(t[h][-1])],
        armed_time=float(np.max(ap['armed_time']))/1e6,
        takeoff_time=float(np.max(ap['takeoff_time']))/1e6,
        z_ground_world=z0, px4_rest_local_up=p0,
        params={k:u.initial_parameters[k] for k in
                ('MIS_TAKEOFF_ALT','EKF2_HGT_REF','EKF2_GPS_CTRL','EKF2_BARO_CTRL')},
        world_z=stat(heights), true_agl=stat(true_agl),
        local_up_px4=stat(px4), local_up_px4_relative_rest=stat(px4-p0),
        home_local_up=stat(home), target_local_up=stat(target),
        ekf_ref_msl=stat(ref), gps_msl=stat(gps), gps_aid_up=stat(gps_obs),
        baro_aid_up=stat(baro_obs), raw_baro_height_isa=stat(baro_rel),
        altitude_excess_vs_nominal=stat(true_agl-takeoff_alt),
        alignment_error_world_to_px4_home=stat(true_agl-(px4-home)),
        control_error_above_local_target=stat(px4-target),
        local_target_minus_nominal_home_relative=stat((target-home)-takeoff_alt),
        raw_gps_diff_vs_true=stat(gps-np.nanmedian(gps[s])-true_agl),
        raw_baro_isa_diff_vs_true=stat(baro_rel-np.nanmedian(baro_rel[s])-true_agl),
        logged_z_reset_counter=sorted(set(int(x) for x in
            u.get_dataset('vehicle_local_position').data['z_reset_counter'])),
    )
    return result


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('poses', type=Path)
    p.add_argument('ulog', type=Path)
    args = p.parse_args()
    print(json.dumps(review(args.poses, args.ulog), indent=2, allow_nan=False))
