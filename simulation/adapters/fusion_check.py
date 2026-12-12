"""Offline evidence for the stationary indoor SITL check."""
import io
import json
import re
import sys
from pathlib import Path
import rosbag

ns='/delivery_sim/'
lio='lio/odom'
vision='mavros/vision_pose/pose'
state='mavros/state'
cloud='lio/cloud'
odom='mavros/local_position/odom'
pose='mavros/local_position/pose'
out={}
checks={}
out['checks']=checks


def inspect():
    pubs,subs,_=map(dict,json.loads(Path('fusion_graph.json').read_text()))
    for key,owner,users in [
        (lio,'/sensor_lio',['bridge','ego']), (cloud,'/sensor_lio',['ego']),
        (vision,ns+'bridge',['mavros']), (odom,ns+'mavros',['cxr_egoctrl_v1']),
        (pose,ns+'mavros',['offb_NAV','bridge']), (state,ns+'mavros',[])]:
        checks[key]=pubs.get(ns+key)==[owner] and all(ns+u in subs.get(ns+key,[]) for u in users)
    checks['inputs']=sorted(t for t,v in subs.items() if '/sensor_lio' in v)==[
        '/clock',ns+'sensors/imu',ns+'sensors/timed']
    checks['no_fixture']=not any(ns+t in pubs for t in ['truth','truth_pose','truth_velocity','obstacle'])
    samples={k:[] for k in (lio,vision,state,cloud,odom,pose)}
    with rosbag.Bag('shadow.bag') as bag:
        for t,m,r in bag.read_messages(topics=[ns+k for k in samples]):
            samples[t[len(ns):]].append((r.to_sec(),m))
    end=max(r for r,m in samples[vision])
    for k,rows in samples.items():
        window=[(r,m) for r,m in rows if end-5<=r<=end]
        stamps=[m.header.stamp.to_sec() for r,m in window]
        gaps=[b-a for a,b in zip(stamps,stamps[1:])]
        out[k]=dict(count=len(window),frame=window[-1][1].header.frame_id,
                    max_gap=max(gaps),max_age=max(r-m.header.stamp.to_sec() for r,m in window))
        if k!=state:
            checks[k+'_fresh']=min(gaps)>0 and max(gaps)<.25 and stamps[-1]-stamps[0]>4.5 and out[k]['max_age']<.35
    checks['disarmed']=all(not m.armed for r,m in samples[state]) and all(m.connected for r,m in samples[state] if r>end-5)
    checks['native_zero']=all(m.twist.twist.linear.x==m.twist.twist.linear.y==m.twist.twist.linear.z==0 for r,m in samples[lio])
    # rosbag generates distinct Python Pose classes per parent message.
    def wire(p):
        b=io.BytesIO()
        p.serialize(b)
        return b.getvalue()
    ages=[]
    for r,m in samples[vision]:
        if r>end-5:
            ages.append(min(abs(m.header.stamp.to_sec()-a.header.stamp.to_sec()) for _,a in samples[lio] if wire(a.pose.pose)==wire(m.pose) and a.header.stamp<=m.header.stamp))
    out['max_matching_source_age']=max(ages)
    checks['copy']=max(ages)<.35
    checks['primary']=all(re.search(r'primary_instance:\s+0\b',Path('estimator_selector_status.'+str(i)).read_text()) for i in range(1,4))
    checks['param']=bool(re.search(r'EKF2_EV_CTRL .*: 3\b',Path('params.log').read_text()))
    for topic in ['estimator_status_flags','estimator_aid_src_ev_pos','estimator_aid_src_ev_hgt']:
        rows=[dict(re.findall(r'^\s*(\w+):\s*(\S+)',Path(topic+'.'+str(i)).read_text(),re.M)) for i in range(1,4)]
        out[topic]=rows
        if topic=='estimator_status_flags':
            checks[topic]=all(r['cs_ev_pos']==r['cs_ev_hgt']=='True' and r['cs_ev_vel']=='False' for r in rows)
        else:
            times=[int(r['time_last_fuse']) for r in rows]
            checks[topic]=all(r['estimator_instance']=='0' and 0<=int(r['timestamp'])-int(r['time_last_fuse'])<350000 and r['fused']=='True' and r['innovation_rejected']=='False' for r in rows) and times[2]>times[1]>times[0]>0


try:
    inspect()
except Exception as exc:
    out['error']=repr(exc)
out['pass']='error' not in out and all(checks.values())
Path('result.json').write_text(json.dumps(out,indent=2)+'\n')
print(checks,out.get('error'))
sys.exit(int(not out['pass']))
