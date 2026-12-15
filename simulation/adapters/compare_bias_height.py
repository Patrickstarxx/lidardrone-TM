"""Offline no-GNSS dynamic pair. Signed Up errors in metres on EV aid sample times."""
import json
from pathlib import Path
import sys

import numpy as np
import pyulog
import rosbag


def summarize(run):
    u=pyulog.ULog(str(next(run.glob('sitl/log/*/*.ulg'))))
    d={x.name:x.data for x in u.data_list if x.multi_id==0}
    goal=json.loads((run/'diagnosis.json').read_text())['goal']
    aid=d['estimator_aid_src_ev_hgt']
    ev=d['vehicle_visual_odometry']
    t=aid['timestamp_sample']*1e-6
    # PX4 subtracts half the observed 8 ms EKF step at EV_DELAY=0.
    stamps=ev['timestamp_sample']*1e-6
    j=np.searchsorted(stamps,t+.004).clip(1,len(stamps)-1)
    j-=abs(stamps[j-1]-t-.004)<abs(stamps[j]-t-.004)
    ok=abs(stamps[j]-t-.004)<.002
    with rosbag.Bag(str(run/'moving.bag')) as bag:
        truth=np.array([[m.header.stamp.to_sec(),m.pose.pose.position.z-.054]
                        for _,m,_ in bag.read_messages(topics=['/evaluation/truth'])])
    lp=d['vehicle_local_position']
    ts=lp['timestamp_sample']*1e-6
    gt=np.interp(t,*truth.T)
    px=-np.interp(t,ts,lp['z'])
    raw=-ev['position[2]'][j]
    obs=-aid['observation']
    print(run,'Up metres, columns: raw-truth, obs-raw, obs-truth, px-obs, px-truth')
    for lo in (5,10):
        i=(t>=goal+lo)&(t<goal+lo+5)
        if (not i.any() or not ok[i].all() or not aid['fused'][i].all()
                or t[i][0]<max(truth[0,0],ts[0]) or t[i][-1]>min(truth[-1,0],ts[-1])
                or max(np.diff(np.r_[goal+lo,t[i],goal+lo+5]))>.08):
            raise ValueError('missing or unmatched EV data')
        e=np.stack([raw-gt,obs-raw,obs-gt,px-obs,px-gt],axis=1)[i]
        print(lo,len(e),'mean',e.mean(0),'rmse',np.sqrt((e**2).mean(0)))
    return u.initial_parameters


if __name__=='__main__':
    a,b=map(Path,sys.argv[1:])
    tag=b'<accelerometerTurnOnBiasSigma>0.196</accelerometerTurnOnBiasSigma>'
    original=(a/'assembled.world').read_bytes()
    if original.count(tag)!=1 or original.replace(tag,tag.replace(b'0.196',b'0'))!=(b/'assembled.world').read_bytes():
        raise ValueError('world mismatch')
    if summarize(a)!=summarize(b):
        raise ValueError('ULog initial parameter mismatch')
