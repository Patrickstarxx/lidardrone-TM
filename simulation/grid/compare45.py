"""Predeclared time windows on the existing no-motion check. No ROS graph calls."""
from pathlib import Path
import json
import sys
import rosbag
from pyulog import ULog
import numpy as np


def first(a,mask):
    ts=a['timestamp'][mask.astype(bool)]
    return float(ts[0])/1e6 if len(ts) else None


def summarize(path):
    spec=json.loads((path/'duration45.json').read_text())
    log=ULog(str(next((path/'sitl/log').glob('*/*.ulg'))))
    d={x.name:x.data for x in log.data_list if x.multi_id==0}
    states=d['estimator_states']
    status=d['estimator_status']
    bits=status['control_mode_flags']
    sigma=np.rad2deg(np.sqrt(states['covariances[0]']+states['covariances[1]']))
    out={'first_tilt_limit_s':first(states,sigma<3),'first_tilt_flag_s':first(status,bits&1),
         'first_yaw_flag_s':first(status,bits&2),'windows':[],
         'first_ev_received_s':float(d['vehicle_visual_odometry']['timestamp'][0])*1e-6,
         'first_preflight_ok_s':first(d['vehicle_status'],d['vehicle_status']['pre_flight_checks_pass'])}
    for name in ('ev_pos','ev_hgt'):
        a=d['estimator_aid_src_'+name]
        mask=a['fused'].astype(bool)
        onset=first(a,mask)
        out['first_'+name+'_fused_s']=onset
        if onset is not None:
            idx=np.flatnonzero(mask)[0]
            out['nonfused_after_start_'+name]=int(np.sum(~mask[idx:]))
    topics={'/delivery_sim/mavros/local_position/odom':'px4',
            '/delivery_sim/lio/odom':'lio','/delivery_sim/mavros/vision_pose/pose':'vision',
            '/gazebo/model_states':'truth'}
    rows={k:[] for k in topics.values()}
    with rosbag.Bag(str(path/'ground.bag')) as bag:
        for t,m,r in bag.read_messages(topics=list(topics)):
            key=topics[t]
            if key=='truth':
                if 'delivery_quad' not in m.name: continue
                p=m.pose[m.name.index('delivery_quad')].position
            else:
                p=m.pose.position if key=='vision' else m.pose.pose.position
            rows[key].append([r.to_sec(),p.x,p.y,p.z])
    ticks_end=states['timestamp'][-1]/1e6
    for lo,hi in spec['predeclared_windows_s']:
        block={'sim_s':[lo,hi]}
        def mask(a):
            return (a['timestamp']>=lo*1e6)&(a['timestamp']<hi*1e6)
        selected=sigma[mask(states)]
        block['complete']=bool(float(ticks_end)>=hi)
        block['available_through_s']=min(float(ticks_end),hi) if len(selected) else None
        if not len(selected):
            out['windows'].append(block)
            continue
        block['tilt_sigma_start_end_deg']=[float(selected[0]),float(selected[-1])]
        for k in ('ev_pos','ev_hgt'):
            a=d['estimator_aid_src_'+k]
            idx=mask(a)
            block[k]=dict(records=int(idx.sum()),fused=int(a['fused'][idx].sum()),
                          rejected=int(a['innovation_rejected'][idx].sum()))
        for k,series in rows.items():
            x=np.asarray(series)
            x=x[(x[:,0]>=lo)&(x[:,0]<hi)]
            if not len(x): continue
            block[k]={'xyz_last_m':x[-1,1:].tolist(),'z_abs_peak_m':float(np.abs(x[:,3]).max()),
                      'z_span_m':float(np.ptp(x[:,3])),'xy_radial_peak_m':float(np.linalg.norm(x[:,1:3],axis=1).max())}
        out['windows'].append(block)
    return out


if __name__=='__main__':
    print(json.dumps(summarize(Path(sys.argv[1])),indent=2,allow_nan=False))
