"""Read-only ROS bag analysis, with outputs confined to the selected run."""
import csv
import json
import math
from pathlib import Path
import sys
from collections import defaultdict

import numpy as np
import rosbag
import yaml
from ray_grid import grid
from tf.transformations import quaternion_matrix, euler_from_quaternion

NS='/delivery_sim/'
TOPICS={'clock':'/clock','truth':'/evaluation/truth','nav':NS+'truth','fcu':NS+'mavros/local_position/pose',
        'odom':NS+'lio/odom','cloud':NS+'lio/cloud','imu':NS+'sensors/imu','timed':NS+'sensors/timed',
        'raw':NS+'sensors/raw/cloud','raw_imu':NS+'sensors/raw/imu'}
FRAMES=dict(truth='world',nav='world',odom='camera_init',cloud='camera_init',
            imu='imu_link',raw_imu='imu_link',timed='lidar_link',raw='lidar_link')


def vec(p):
    return [p.x,p.y,p.z]


def pose(msg):
    q=vec(msg.orientation)+[msg.orientation.w]
    if not abs(np.linalg.norm(q)-1)<.001:
        raise ValueError('invalid quaternion')
    return vec(msg.position),quaternion_matrix(q)[:3,:3],euler_from_quaternion(q)[2]


def rms(a):
    return float(np.sqrt(np.mean(np.square(a))))


def norm(a):
    return np.linalg.norm(a,axis=1)


def metrics(x):
    return dict(rmse=rms(x),peak=float(np.max(abs(x))),mean=float(np.mean(x)))


def interp(t,times,x):
    return np.stack([np.interp(t,times,col) for col in np.array(x).T],axis=1)


def resources(run,start,end):
    samples=defaultdict(list)
    with (run/'resources.csv').open() as f:
        for row in csv.DictReader(f):
            if start<=float(row['sim_s'])<=end:
                samples[row['pid']].append(row)
    scores={}
    for rows in samples.values():
        if len(rows)<3:
            continue
        a,b=rows[0],rows[-1]
        duration=float(b['wall_s'])-float(a['wall_s'])
        scores[a['name']+'_'+a['pid']]=dict(
            cores=(float(b['cpu_s'])-float(a['cpu_s']))/duration,
            rss_peak_mb=max(float(r['rss_mb']) for r in rows))
        if a['name']=='gzserver':
            scores['rtf']=(float(b['sim_s'])-float(a['sim_s']))/duration
            scores['available_min_mb']=min(float(r['available_mb']) for r in rows)
    return scores


def score(run,out):
    def load(name):
        return json.loads((run/name).read_text())
    lim=load('shadow_limits.json')
    manifest=load('manifest.json')
    result=load('result.json')
    if result.get('elapsed_s') is None:
        raise ValueError(result.get('reason','missing flight duration'))
    start=manifest['start_s']
    end=start+result['elapsed_s']
    graph=load('graph.json')
    checks=out['checks']
    pubs,subs=graph['publishers'],graph['subscribers']
    inputs=[('/sensor_lio',['clock','timed','imu']),('/timed_sensors',['clock','raw','raw_imu'])]
    scans={'raw':{},'grid':{}}
    if NS+'sensors/ray_grid' in pubs:
        FRAMES['grid']='lidar_link'
        lim['max_gap_s']['grid']=lim['max_gap_s']['raw']
        unit,_=grid(run/'assembled.world')
        TOPICS['grid']=NS+'sensors/ray_grid'
        inputs=[inputs[0],('/timed_sensors',['clock','grid','raw_imu']),('/ray_grid',['clock','raw'])]
        checks['grid_owner']=pubs[TOPICS['grid']]==['/ray_grid']
    for node,keys in inputs:
        observed=sorted(k for k,v in subs.items() if node in v)
        out[node]=observed
        checks[node]=observed==sorted(TOPICS[k] for k in keys)
    protected={NS+n for n in ['offb_NAV','cxr_egoctrl_v1','ego','trajectory','mavros']}
    shadow_topics=[k for k,v in pubs.items() if '/sensor_lio' in v and k!='/rosout']
    out['shadow_topics']=shadow_topics
    checks['isolated']=all(not protected.intersection(subs.get(k,[])) for k in shadow_topics)
    checks['isolated_tf']='/sensor_lio' not in pubs.get('/tf',[]) and NS+'lio/tf' in shadow_topics
    checks['truth_navigation']=all(NS+'ego' in subs[NS+k] for k in ['truth','obstacle']) and NS+'cxr_egoctrl_v1' in subs[NS+'truth']
    checks['sources']=all(pubs.get(TOPICS[k])==[node] for k,node in (
        ('clock','/gazebo'),('raw','/gazebo'),('raw_imu','/gazebo'),('truth','/gazebo'),
        ('timed','/timed_sensors'),('imu','/timed_sensors'),('odom','/sensor_lio'),('cloud','/sensor_lio')))
    data=defaultdict(list)
    times=defaultdict(list)
    age=defaultdict(list)
    fields={}
    mounts={}
    invalid=set()
    lookup={v:k for k,v in TOPICS.items()}
    with rosbag.Bag(str(run/'shadow.bag')) as bag:
        for topic,msg,receipt in bag.read_messages():
            if topic==NS+'lio/tf_static':
                for tf in msg.transforms:
                    rot=tf.transform.rotation
                    mounts[tf.child_frame_id]=[tf.header.frame_id,vec(tf.transform.translation),vec(rot)+[rot.w]]
            if topic not in lookup:
                continue
            k=lookup[topic]
            t=(msg.clock if k=='clock' else msg.header.stamp).to_sec()
            if k!='clock':
                fields[k]=msg.header.frame_id
                if k in FRAMES and fields[k]!=FRAMES[k]:
                    invalid.add(k+' frame')
            times[k].append(t)
            age[k].append(receipt.to_sec()-t)
            if k in ('truth','nav','odom','fcu'):
                p,r,yaw=pose(msg.pose if k=='fcu' else msg.pose.pose)
                if k=='odom':
                    if msg.child_frame_id!='body':
                        invalid.add('body')
                    p=np.array(lim['base_rest_world_m'])+lim['base_to_imu_m']+p-r@lim['base_to_imu_m']
                    data['native'].append(vec(msg.twist.twist.linear))
                if k=='nav':
                    data['velocity'].append(r@vec(msg.twist.twist.linear))
                data[k].append([*p,yaw])
            elif k in ('cloud','timed'):
                offsets=[next(f.offset for f in msg.fields if f.name==name) for name in ('x','y','z')]
                if offsets!=[0,4,8] or msg.is_bigendian or not msg.width:
                    invalid.add(k+' schema')
                    continue
                points=np.ndarray((msg.width,3),dtype='<f4',buffer=msg.data,strides=(msg.point_step,4))
                if not np.isfinite(points).all():
                    invalid.add(k+' nonfinite')
                data[k].append(msg.width)
                if k=='timed':
                    offset=next(f.offset for f in msg.fields if f.name=='time')
                    dt=np.ndarray((msg.width,),dtype='<f4',buffer=msg.data,offset=offset,strides=(msg.point_step,))
                    if not (dt.min()==0 and .045<=dt.max()<=.055):
                        invalid.add('scan duration')
                    data['second'].append(t+float(dt.max()))
            elif k in ('imu','raw_imu'):
                if not np.isfinite(vec(msg.linear_acceleration)+vec(msg.angular_velocity)).all():
                    invalid.add(k+' nonfinite')
                if k=='imu' and msg.orientation_covariance[0]!=-1:
                    invalid.add('imu attitude')
            elif k in scans:
                xyz=np.array([(p.x,p.y,p.z) for p in msg.points])
                if not len(xyz) or not np.isfinite(xyz).all():
                    invalid.add(k+' nonfinite')
                if start<=t<=end and 'grid' in TOPICS:
                    r=norm(xyz)
                    scans[k][msg.header.stamp.to_nsec()]=r
                    if k=='grid' and np.max(abs(xyz/r[:,None]-unit))>1e-5:
                        invalid.add('ray direction')
                if start-1<t<start and k+'_rest_floor_m' not in out:
                    out[k+'_rest_floor_m']=float(np.median(xyz[:180,2])+
                        lim['base_rest_world_m'][2]+lim['base_to_lidar_m'][2])
    if 'grid' in TOPICS:
        raw,corrected=scans.values()
        common=set(raw)&set(corrected)
        out['range_pairs']=len(common)
        out['range_max_delta_m']=float(max(np.max(abs(raw[t]-corrected[t])) for t in common))
        checks['grid_stamps_and_ranges']=set(raw)==set(corrected) and out['range_max_delta_m']<1e-5
    if (run/'lio_mapping.yaml').exists():
        config=yaml.safe_load((run/'lio_mapping.yaml').read_text())
        checks['mapping']=bool(not config['extrinsic_est_en'] and
            np.allclose(config['extrinsic_T'],np.subtract(lim['base_to_lidar_m'],lim['base_to_imu_m'])) and
            np.allclose(config['extrinsic_R'],np.eye(3).ravel()))
    out['mounts']=mounts
    checks['extrinsics']=all(mounts.get(k+'_link')==['base_link',lim['base_to_'+k+'_m'],[0.,0.,0.,1.]]
                             for k in ('imu','lidar'))
    out['resources']=resources(run,start,end)
    checks['rtf']=out['resources']['rtf']>=lim['min_realtime_factor']
    out.update(fields=fields,invalid=sorted(invalid),streams={})
    checks['data']=not invalid and all(np.isfinite(data[k]).all() for k in data)
    for k,maxgap in lim['max_gap_s'].items():
        ts=np.array(times[k])
        ix=(ts>=start)&(ts<=end)
        vals=ts[ix]
        if len(vals)<2:
            raise ValueError('missing flight samples '+k)
        gaps=np.diff(vals)
        a=np.array(age[k])[ix]
        out['streams'][k]=dict(n=len(vals),first_s=vals[0],last_s=vals[-1],max_gap_s=gaps.max(),
                               min_age_s=a.min(),max_age_s=a.max(),p95_age_s=np.percentile(a,95))
        checks[k]=bool(gaps.min()>0 and max(vals[0]-start,end-vals[-1],gaps.max())<=maxgap+1e-8
                       and a.min()>=-lim['max_clock_lead_s']-1e-8)
    checks['lio_age']=bool(out['streams']['odom']['max_age_s']<=lim['max_lio_age_s'])
    all_t=np.array(times['odom'])
    use=(all_t>=start)&(all_t<=end)
    t=all_t[use]
    def nearest_delta(x,y):
        y=np.sort(y)
        i=np.searchsorted(y,x).clip(1,len(y)-1)
        return np.minimum(abs(x-y[i]),abs(x-y[i-1]))
    for k,y in [('registered',times['cloud']),('timed_end',data['second']),('raw_exposure',times['raw'])]:
        err=nearest_delta(t,y)
        out[k+'_max_offset_s']=float(max(err))
        checks[k]=max(err)<1e-5
    checks['paired_cloud']=out['streams']['odom']['n']==out['streams']['cloud']['n']
    raw=np.array(times['raw'])
    timed=np.array(times['timed'])
    checks['original_stamps']=bool(max(nearest_delta(timed[(timed>=start)&(timed<=end)],raw))<1e-5 and
                                   max(nearest_delta(np.array(times['imu'])[(np.array(times['imu'])>=start)&(np.array(times['imu'])<=end)],times['raw_imu']))<1e-5)
    truth=np.array(data['truth'])
    truth[:,3]=np.unwrap(truth[:,3])
    rest=truth[(np.array(times['truth'])>start-1)&(np.array(times['truth'])<start)]
    out['rest_mean_xyz_yaw_rad']=rest.mean(axis=0).tolist()
    checks['initial']=bool(max(norm(rest[:,:3]-lim['base_rest_world_m']))<=lim['initial_position_tolerance_m']
                           and max(abs(np.degrees(rest[:,3])))<=lim['initial_yaw_tolerance_deg'])
    actual=interp(t,times['truth'],truth)
    estimated=np.array(data['odom'])[use]
    diff=estimated[:,:3]-actual[:,:3]
    dyaw=np.degrees(np.angle(np.exp(1j*(estimated[:,3]-actual[:,3]))))
    fcu=interp(t,times['fcu'],data['fcu'])
    out['fcu_minus_base_mean_m']=(fcu[:,:3]-actual[:,:3]).mean(axis=0).tolist()
    out['fcu_minus_base_initial_m']=(fcu[0,:3]-actual[0,:3]).tolist()
    out['native_twist_peak_mps']=float(max(norm(np.array(data['native'])[use])))
    out['native_velocity_supported']=False
    # Causal finite differences over the preceding scan pair, compared at the actual midpoint.
    vel=np.diff(estimated[:,:3],axis=0)/np.diff(t)[:,None]
    ref=interp((t[:-1]+t[1:])/2,times['nav'],data['velocity'])
    dv=norm(vel-ref)
    out['speed_peak_mps']=float(max(norm(ref)))
    out['velocity']=metrics(dv)
    out['velocity_diagnostic_pass']=bool(rms(dv)<=lim['velocity_rmse_mps'] and max(dv)<=lim['velocity_peak_mps'])
    out['segments']={}
    out['cloud_min_points']=int(min(data['cloud']))
    out['cloud_max_points']=int(max(data['cloud']))
    out['fcu_minus_base_last_m']=(fcu[-1,:3]-actual[-1,:3]).tolist()
    out['sim_duration_s']=end-start
    dispatch=result['goal_sim_s']
    for key,mask in [('flight',t>=start),('takeoff_and_wait',t<dispatch),('tracking',t>=dispatch),
                     ('final_hold',t>=end-1)]:
        out['segments'][key]=dict(samples=int(mask.sum()),position=metrics(norm(diff[mask])),
            z=metrics(diff[mask,2]),yaw_deg=metrics(dyaw[mask]),velocity=metrics(dv[mask[1:]]))
    checks['position']=bool(rms(norm(diff))<=lim['position_rmse_m'] and max(norm(diff))<=lim['position_peak_m']
                            and rms(diff[:,2])<=lim['height_rmse_m'])
    checks['yaw']=bool(rms(dyaw)<=lim['yaw_rmse_deg'] and max(abs(dyaw))<=lim['yaw_peak_deg'])
    with (run/'shadow_aligned.csv').open('w') as f:
        w=csv.writer(f)
        w.writerow('sim_s,gx,gy,gz,ex,ey,ez,position_error_m,z_error_m,yaw_error_deg,velocity_mid_s,velocity_error_mps'.split(','))
        for i,stamp in enumerate(t):
            w.writerow([stamp,*actual[i,:3],*estimated[i,:3],np.linalg.norm(diff[i]),diff[i,2],dyaw[i],
                        (stamp+t[i-1])/2 if i else '',dv[i-1] if i else ''])
    out['pose_stream_pass']=all(checks.values())
    out['controller_pass']=result['pass']
    out['switch_ready']=False


if __name__=='__main__':
    run=Path(sys.argv[1])
    out={'checks':{},'pose_stream_pass':False,'switch_ready':False}
    try:
        score(run,out)
    except Exception as error:
        out['error']=repr(error)
    out['failed_checks']=[k for k,v in out['checks'].items() if not v]
    (run/'shadow_result.json').write_text(json.dumps(out,indent=2,allow_nan=False,default=lambda v:v.item())+'\n')
    print('shadow',out.get('error'),out['failed_checks'],out.get('segments',{}).get('flight'))
    sys.exit(0 if out['pose_stream_pass'] else 1)
