"""Read-only moving probe. Never publish, align or correct navigation."""
import json
import math
import os
from pathlib import Path
import re
import subprocess
import threading
import time

import numpy as np
import rospy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from tf.transformations import euler_from_quaternion

data={}
samples=[]
status={}
last=0


def require(ok,reason):
    if not ok:
        raise RuntimeError(reason)


def poll():
    with open('fusion_live.jsonl','w',buffering=1) as log:
        while not rospy.is_shutdown():
            rows=[]
            for topic in ['estimator_selector_status','estimator_status_flags','estimator_aid_src_ev_pos','estimator_aid_src_ev_hgt']:
                text=subprocess.check_output([os.environ['EV_LISTENER'],topic],cwd='sitl',timeout=1,text=True)
                rows.append(dict(re.findall(r'^\s*(\w+):\s*(\S+)',text,re.M)))
            t=rospy.get_time()
            log.write(json.dumps([t,*rows])+'\n')
            primary,flags,*aids=rows
            ok=(primary['primary_instance']=='0' and flags['cs_ev_pos']==flags['cs_ev_hgt']=='True'
                and flags['cs_ev_vel']=='False' and all(a['estimator_instance']=='0' and
                a['fused']=='True' and a['innovation_rejected']=='False' and
                0<=int(a['timestamp'])-int(a['time_last_fuse'])<350000 for a in aids))
            if os.environ.get('D_NOGNSS')=='1':
                ok=ok and flags['cs_yaw_align']=='True' and flags['cs_baro_hgt']=='True' and all(
                    flags[k]=='False' for k in ('cs_gps','cs_gps_hgt','cs_gps_yaw'))
            times=[int(a['time_last_fuse']) for a in aids]
            if samples:
                ok=ok and all(x>y for x,y in zip(times,samples[-1][1]))
            samples.append((t,times,ok))
            time.sleep(.65)


def start(report):
    global log
    require(json.loads(Path('stationary.json').read_text())['pass'],'stationary gate missing')
    report['fusion']=status
    log=open('continuity.jsonl','w',buffering=1)
    for key,cls in [('lio/odom',Odometry),('lio/cloud',PointCloud2),('mavros/local_position/odom',Odometry)]:
        rospy.Subscriber(key,cls,lambda m,k=key:data.update({k:m}),queue_size=1,buff_size=1000000)
    threading.Thread(target=poll,daemon=True).start()


def pose(p):
    q=p.orientation
    return np.array([p.position.x,p.position.y,p.position.z]),euler_from_quaternion([q.x,q.y,q.z,q.w])[2]


def available(latest):
    return bool(samples) and len(data)==3 and "mavros/local_position/pose" in latest


def check(latest,t,ready,worker,stats,record_delta=False):
    global last
    if ready is None:
        return
    require(t>=last,'clock regression')
    if t-last<.04:
        return
    require(not last or t-last<.35,'clock or observer gap')
    last=t
    require(samples and samples[-1][2] and t-samples[-1][0]<1.5,'EV aid stale or rejected')
    l,c,f=[data[k] for k in ('lio/odom','lio/cloud','mavros/local_position/odom')]
    m=latest['mavros/local_position/pose'][1]
    require(l.header.frame_id==c.header.frame_id=='camera_init' and f.header.frame_id==m.header.frame_id=='map','unexpected frames')
    ages=[t-x.header.stamp.to_sec() for x in (l,c,f,m)]
    require(min(ages)>-.05 and max(ages)<.35,'stale localization')
    x,a=pose(l.pose.pose)
    y,b=pose(f.pose.pose)
    z,_=pose(m.pose)
    pts=np.ndarray((c.width,3),dtype='<f4',buffer=c.data,strides=(c.point_step,4))
    upper=-1.7 if os.environ.get('D_WIDE')=='1' else .8
    hits=int(np.sum((abs(pts[:,0]-2.3)<.12)&(pts[:,1]<upper)&(pts[:,1]>-3.8)&(pts[:,2]>.3)))
    delta=math.dist(x,y)
    yaw=abs(math.degrees(math.remainder(a-b,2*math.pi)))
    row=dict(sim_s=t,lio=x.tolist(),fcu=y.tolist(),delta_m=delta,yaw_deg=yaw,ages=ages,parcel_returns=hits)
    log.write(json.dumps(row,allow_nan=False)+'\n')
    status.update(row)
    if delta>=.20 and record_delta:
        status.setdefault('first_delta_crossing_s',t)
    require(math.isfinite(delta) and (delta<.20 or record_delta) and yaw<6 and math.dist(y,z)<.10,'local frame disagreement')
    if worker is None:
        require(max(np.linalg.norm(x),np.linalg.norm(y))<.20,'unstable initial position')
    if hits>=5:
        status['seen_s']=t
    status.setdefault('since',t)


def coverage(stats,t):
    require(t-status.get('seen_s',0)<.5 and t-stats['grid_seen'].get('parcel_block',0)<.75,
            'missing recent parcel returns or occupied flight-height voxels')


def authorize(stats,t):
    require(t-status.get('since',t)>3 and len(samples)>=3 and all(s[2] for s in samples),'unstable fusion')
    coverage(stats,t)


def finish(stats,t,start):
    coverage(stats,t)
    require(any(s[0]>start+1 for s in samples) and all(s[2] for s in samples),'missing moving fusion')
