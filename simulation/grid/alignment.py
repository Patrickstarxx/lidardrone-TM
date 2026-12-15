"""Read an existing PX4 1.15.2 ULog only. Emit a per-sample evidence audit."""
import json
import sys
from pathlib import Path

import numpy as np
from pyulog import ULog


def vec(data,k,n=3):
    return np.column_stack([data[f'{k}[{i}]'] for i in range(n)]).astype(float)


def span(x):
    return [float(np.min(x)),float(np.max(x))]


def transitions(data,key):
    a=data[key]
    idx=np.r_[0,np.flatnonzero(a[1:]!=a[:-1])+1]
    return [[round(float(data['timestamp'][i])/1e6,6),int(a[i])] for i in idx]


def diagnose(ulog):
    d={x.name:x.data for x in ulog.data_list if x.multi_id==0}
    s=d['estimator_status']
    c=d['estimator_states']
    f=d['estimator_status_flags']
    fs=d['failsafe_flags']
    v=d['vehicle_visual_odometry']
    m=d['vehicle_magnetometer']
    a=d['estimator_aid_src_ev_pos']
    # PX4 v1.15.2: error state, not raw quaternion variance. First two NED axes.
    variance=c['covariances[0]'].astype(float)+c['covariances[1]']
    sigma=np.rad2deg(np.sqrt(variance))
    q=vec(v,'q',4)
    valid=np.isfinite(q).all(axis=1)&(np.max(abs(q),axis=1)<=1+1e-5)&(abs(np.linalg.norm(q,axis=1)-1)<=1e-5)
    count=int(len(v['timestamp']))
    ticks=s['timestamp_sample']
    if not np.array_equal(ticks,c['timestamp_sample']):
        raise ValueError('timebases differ')
    bits=s['control_mode_flags']
    rows=np.column_stack([ticks,variance,sigma,bits&1,(bits>>1)&1,s['filter_fault_flags']])
    np.savetxt('alignment.csv',rows,delimiter=',',fmt=['%d','%.10f','%.6f','%d','%d','%d'],
               header='sample_us,tilt_var_rad2,tilt_sigma_deg,tilt_align,yaw_align,filter_fault_flags',comments='')
    per_sec=[]
    for sec in sorted(set(int(t//1000000) for t in ticks)):
        ids=ticks//1000000==sec
        per_sec.append([sec,int(ids.sum()),*span(sigma[ids])])
    p=ulog.initial_parameters
    return dict(
        primary_instance=np.unique(d['estimator_selector_status']['primary_instance']).tolist(),
        logged_filter_samples=len(ticks),tilt_aligned=int(np.count_nonzero(bits&1)),
        yaw_aligned=int(np.count_nonzero(bits&2)),tilt_sigma_deg_span=span(sigma),
        tilt_sigma_end_deg=float(sigma[-1]),tilt_sigma_limit_deg=3,
        below_limit=int(np.count_nonzero(sigma<3)),per_second_sample_count_min_max=per_sec,
        ekf_fault_values=np.unique(s['filter_fault_flags']).tolist(),
        estimator_flags={key:transitions(f,key) for key in f
                         if key.startswith(('fs_','cs_mag')) or key in
                         ('cs_tilt_align','cs_yaw_align','cs_baro_hgt','cs_ev_pos','cs_ev_hgt','cs_vehicle_at_rest')},
        invalid_flags={key:transitions(fs,key) for key in fs if key.endswith('_invalid')},
        ev_count=count,ev_time_s=span(v['timestamp_sample']/1e6),
        ev_position_finite=int(np.isfinite(vec(v,'position')).all(axis=1).sum()),
        ev_q_valid=int(valid.sum()),ev_q_norm_error_max=float(np.max(abs(np.linalg.norm(q,axis=1)-1))),
        ev_pose_frames=np.unique(v['pose_frame']).tolist(),ev_reset=np.unique(v['reset_counter']).tolist(),
        ev_quality=np.unique(v['quality']).tolist(),quality_min=p['EKF2_EV_QMIN'],
        ev_interarrival_ms=span(np.diff(v['timestamp_sample'].astype(float))/1000),
        ev_position_variance=span(vec(v,'position_variance')),ev_orientation_variance=span(vec(v,'orientation_variance')),
        ev_variance_floor=[p['EKF2_EVP_NOISE']**2,p['EKF2_EVA_NOISE']**2],
        ev_xy_last_fuse_us=int(a['time_last_fuse'][-1]),
        ev_xy_finite=int(np.isfinite(vec(a,'observation',2)).all(axis=1).sum()),
        ev_xy_rows=len(a['timestamp']),mag_samples=len(m['timestamp']),
        mag_sensor_errors=int(d['sensor_mag']['error_count'].max()),
        mag_vector_norm_gauss=span(np.linalg.norm(vec(m,'magnetometer_ga'),axis=1)),
        preflight_success_samples=int(d['vehicle_status']['pre_flight_checks_pass'].sum()))


if __name__=='__main__':
    print(json.dumps(diagnose(ULog(sys.argv[1])),indent=2,allow_nan=False))
