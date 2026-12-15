"""Offline, no ROS master. Compare stamped estimates on common acquisition time."""
import csv
import io
import json
from pathlib import Path
import sys
import numpy as np
import rosbag
from tf.transformations import quaternion_matrix

run=Path(sys.argv[1])
def load(name):
    return json.loads((run/name).read_text())

def wire(p):
    b=io.BytesIO()
    p.serialize(b)
    return b.getvalue()

def xyz(p):
    return np.array([p.x,p.y,p.z])

def interpolate(t,series):
    a=np.asarray(series)
    assert np.all(np.diff(a[:,0])>0)
    return np.stack([np.interp(t,a[:,0],x) for x in a[:,1:].T],axis=1)

res=load('result.json')
manifest=load('manifest.json')
assert manifest['type']=='controller_fusion_diagnostic'
start=manifest['start_s']
goal=res.get('goal_sim_s')
truth,lio,fcu,vision=[],[],[],[]
poses={}
ns='/delivery_sim/'
topics=['/evaluation/truth',ns+'lio/odom',ns+'mavros/local_position/odom',ns+'mavros/vision_pose/pose']
with rosbag.Bag(str(run/'moving.bag')) as bag:
    for topic,m,r in bag.read_messages(topics=topics):
        t=m.header.stamp.to_sec()
        if topic==topics[3]:
            vision.append((t,r.to_sec(),wire(m.pose)))
            continue
        p=m.pose.pose
        x=xyz(p.position)
        if topic==topics[1]:
            poses.setdefault(wire(p),[]).append(t)
            q=p.orientation
            x=x+[0,0,.074]-quaternion_matrix([q.x,q.y,q.z,q.w])[:3,:3]@[0,0,.02]
        elif topic==topics[2]:
            x=x+[0,0,.054]
        (truth,lio,fcu)[topics.index(topic)].append([t,*x])
live=[json.loads(x) for x in (run/'fusion_live.jsonl').read_text().splitlines()]
rows=[json.loads(x) for x in (run/'continuity.jsonl').read_text().splitlines()]
end=rows[-1]['sim_s']
ages=[]
with (run/'bridge_stamps.csv').open('w') as f:
    w=csv.writer(f)
    w.writerow(['source_s','vision_s','receipt_s','source_age_s'])
    for t,r,key in vision:
        src=max((s for s in poses.get(key,[]) if s<=t),default=None)
        if src is not None:
            ages.append(t-src)
        w.writerow([src,t,r,t-src if src is not None else None])
out=dict(stop=res['reason'],flight_start=start,goal=goal,end=end,
         bridge=dict(count=len(vision),matched=len(ages),median_s=np.median(ages),max_s=max(ages)),
         fusion_samples=len(live),flags={k:sum(r[2].get(k)=='True' for r in live)
         for k in ['cs_ev_pos','cs_ev_hgt','cs_gps','cs_gps_hgt','cs_baro_hgt']},
         fused=sum(all(a['fused']=='True' for a in r[-2:]) for r in live),
         online_first_s=next((r['sim_s'] for r in rows if r['delta_m']>=.2),None))
a=np.asarray(lio)
a=a[(a[:,0]>=max(truth[0][0],fcu[0][0]))&(a[:,0]<=min(end,truth[-1][0],fcu[-1][0]))]
t=a[:,0]
l=a[:,1:]
g=interpolate(t,truth)
p=interpolate(t,fcu)
# Also report untransformed controller inputs, without lever-arm correction.
with rosbag.Bag(str(run/'moving.bag')) as bag:
    raw={m.header.stamp.to_sec():xyz(m.pose.pose.position)
         for _,m,_ in bag.read_messages(topics=[topics[1]])}
errors={'lio_truth':l-g,'px4_truth':p-g,'lio_px4':l-p,
        'raw_pair':np.stack([raw[s] for s in t])-(p-[0,0,.054])}
actual=np.loadtxt(run/'actual.csv',delimiter=',',skiprows=1,ndmin=2)
if actual.size:
    out['actual_min_including_trigger_m']=float(actual[:,-1].min())
    out['last_actual_elapsed_s']=float(actual[-1,0])
    out['clearance_stop']=bool(actual[-1,-1]<load('thresholds.json')['clearance_m'])
out['missing_bridge_stamps_s']=[t for t,r,k in vision if not any(s<=t for s in poses.get(k,[]))]
out['controller_start_s']=start
out['first_metre_s']=res.get('first_metre_s')
out['convergence']='unassessed'
assert np.isfinite([g,l,p]).all()
with (run/'errors.csv').open('w') as f:
    w=csv.writer(f)
    w.writerow(['sim_s','phase']+[k+'_'+j for k in ['truth','lio','px4'] for j in 'xyz']+
               [k+'_'+j for k in errors for j in ['dx','dy','dz','norm']])
    for i,s in enumerate(t):
        phase='stationary' if s<start else 'takeoff_wait' if not goal or s<goal else 'tracking'
        w.writerow([s,phase,*g[i],*l[i],*p[i],*[v for e in errors.values() for v in [*e[i],np.linalg.norm(e[i])]]])

def segment(lo,hi):
    mask=(t>=lo)&(t<hi)
    z=t[mask]
    d=dict(bounds=[lo,hi],n=len(z),complete=False)
    if len(z)<2:
        return d
    d['complete']=bool(max(z[0]-lo,hi-z[-1],max(np.diff(z)))<.16)
    for k,e in errors.items():
        y=np.linalg.norm(e[mask],axis=1)
        d[k]=dict(mean=y.mean(),std=y.std(),peak=y.max(),rmse=np.sqrt(np.mean(y*y)),
                  slope_mps=np.polyfit(z-z[0],y,1)[0],mean_xyz=e[mask].mean(axis=0).tolist(),
                  first_ge_020_s=next((s for s,v in zip(z,y) if v>=.20),None))
    return d

out['segments']=dict(all=segment(t[0],end),stationary=segment(t[0],start),
                     takeoff_wait=segment(start,goal or end))
if goal:
    out['segments'].update(tracking=segment(goal,end),late1=segment(goal+5,goal+10),late2=segment(goal+10,goal+15))
out['late_coverage']=bool(goal and all(out['segments'][k]['complete'] for k in ('late1','late2')))
(run/'diagnosis.json').write_text(json.dumps(out,allow_nan=False,indent=2)+'\n')
print({k:v for k,v in out.items() if k!='segments'})
for k,d in out['segments'].items():
    print(k,d['n'],d['complete'],[[round(d[j][v],4) for v in ('rmse','std','slope_mps')] for j in errors if j in d])
