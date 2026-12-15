"""Read-only ground evidence. No published messages or flight services."""
from pathlib import Path
import json
import math
import sys
import socket
import time

NS='/delivery_sim/'
allowed=['sys_status','sys_time','local_position','vision_pose_estimate']


def check(ok,reason):
    if not ok: raise RuntimeError(reason)


def graph(label):
    import rosgraph
    check(socket.if_nameindex()==[(1,'lo')],'network not isolated')
    master=rosgraph.Master('/ground_check')
    raw=master.getSystemState()
    Path(label+'.json').write_text(json.dumps(raw,indent=2))
    pubs,subs,services=map(dict,raw)
    check(master.getParam(NS+'mavros/plugin_whitelist')==allowed,'MAVROS allowlist')
    check(not any('/cmd/arming' in s or '/cmd/takeoff' in s for s in services),'command service')
    check(not any('/setpoint' in s or '/goal' in s or '/truth' in s for s in [*pubs,*subs]),'unsafe topics')
    check(not any('offb_NAV' in n or 'ego' in n or 'cxr_ego' in n for group in raw for _,nodes in group for n in nodes),'controller')
    check(len(master.getParam('/waypoints'))==7,'route parameters')
    if label=='graph_before':
        check(NS+'mavros/state' in pubs and NS+'mavros/vision_pose/pose' in subs,'MAVROS plugins')
        return
    for name,owner,user in [
        ('sensors/raw/cloud','/gazebo','/ray_grid'),('sensors/raw/imu','/gazebo','/timed_sensors'),
        ('sensors/ray_grid','/ray_grid','/timed_sensors'),('sensors/timed','/timed_sensors','/sensor_lio'),
        ('sensors/imu','/timed_sensors','/sensor_lio'),('lio/odom','/sensor_lio',NS+'bridge'),
        ('mavros/vision_pose/pose',NS+'bridge',NS+'mavros')]:
        check(pubs.get(NS+name)==[owner] and user in subs.get(NS+name,[]),'topic '+name)
    for node,inputs in [('/sensor_lio',{'sensors/imu','sensors/timed'}),
                        (NS+'bridge',{'lio/odom','mavros/local_position/pose'}),
                        ('/ray_grid',{'sensors/raw/cloud'}),('/timed_sensors',{'sensors/ray_grid','sensors/raw/imu'})]:
        check({t for t,ns in subs.items() if node in ns}=={'/clock'}|{NS+k for k in inputs},'inputs '+node)


def offline():
    import rosbag
    import numpy as np
    import pyulog
    check(not Path('ground.json').exists() or Path('ground.json').is_file(),'bad output')
    u=pyulog.ULog(str(next(Path('sitl/log').glob('*/*.ulg'))))
    d={x.name:x.data for x in u.data_list if x.multi_id==0}
    out={'flight_ready':False,'dropouts':len(u.dropouts),'checks':{}}
    checks=out['checks']
    def save():
        Path('ground.json').write_text(json.dumps(out,indent=2,allow_nan=False))
    cmds=sorted(set(int(c) for c in d.get('vehicle_command',{}).get('command',[])))
    out['command_ids']=cmds
    out['arming_states']=sorted(set(int(n) for n in d['vehicle_status']['arming_state']))
    out['nav_states']=sorted(set(int(n) for n in d['vehicle_status']['nav_state']))
    checks['disarmed_log']=bool(not u.dropouts and not np.any(d['actuator_armed']['armed'])
               and out['arming_states']==[1] and out['nav_states']==[4])
    # Preserve the conservative first-run allowlist verdict. Cross-check 1001
    # separately: PX4 v1.15.2 VehicleCommand.msg = internal gimbal configuration.
    checks['original_command_allowlist']=bool(set(cmds)<={512,519,520} and 'vehicle_command' in d)
    commands=d['vehicle_command']
    out['external_command_count']=int(np.count_nonzero(commands['from_external']))
    checks['no_flight_request_logged']=bool(out['external_command_count']==0 and set(cmds)<={1001})
    out['disarmed_samples']=len(d['actuator_armed']['armed'])
    out['log_interval_us']=[int(u.start_timestamp),int(u.last_timestamp)]
    flags=d['estimator_status_flags']
    out['status_flag_counts']={key:int(np.count_nonzero(flags[key]))
                for key in ('cs_yaw_align','cs_ev_pos','cs_ev_hgt','cs_baro_hgt','cs_gps')}
    checks['baro_observed']=out['status_flag_counts']['cs_baro_hgt']>0
    out['observed_ekf_parameter_changes']=[(str(k),float(v)) for _,k,v in u.changed_parameters
                                           if k.startswith('EKF2_')]
    h=d['estimator_aid_src_ev_pos']
    out['ev_xy_fused_all_records']=[int(h['fused'].sum()),len(h['timestamp'])]
    out['ev_xy_finite_observation_pairs']=int(np.count_nonzero(
                            np.isfinite(h['observation[0]'])&np.isfinite(h['observation[1]'])))
    out['ev_xy_last_fusion_us']=int(h['time_last_fuse'][-1])
    expected={'EKF2_GPS_CTRL':0,'EKF2_HGT_REF':3,'EKF2_EV_CTRL':3,'EKF2_BARO_CTRL':1,'SYS_AUTOSTART':19991}
    out['params']={k:u.initial_parameters.get(k) for k in expected}
    checks['params']=out['params']==expected
    save()
    checks['primary']=bool(np.all(d['estimator_selector_status']['primary_instance']==0))
    for k in ('ev_pos','ev_hgt','gnss_pos','gnss_hgt','gnss_vel'):
        a=d.get('estimator_aid_src_'+k)
        if k.startswith('gnss'):
            checks[k]=a is None or not bool(np.any(a['fused']))
        elif a is None:
            checks[k]=False
        else:
            sel=a['timestamp']>=u.last_timestamp-5000000
            out[k]=[int(sel.sum()),int(a['fused'][sel].sum()),int(a['innovation_rejected'][sel].sum())]
            checks[k]=bool(sel.sum()>30 and np.all(a['fused'][sel]) and not np.any(a['innovation_rejected'][sel]))
    save()
    v=d['vehicle_visual_odometry']
    check(len([x for x in u.data_list if x.name=='vehicle_visual_odometry'])==1,'multiple EV streams')
    f={'vision':NS+'mavros/vision_pose/pose','lio':NS+'lio/odom','local':NS+'mavros/local_position/odom',
       'state':NS+'mavros/state','model':'/gazebo/model_states'}
    data={k:[] for k in f}
    def vec(p): return [p.x,p.y,p.z]
    with rosbag.Bag('ground.bag') as bag:
        for topic,m,stamp in bag.read_messages(topics=list(f.values())):
            k=next(k for k,t in f.items() if t==topic)
            t=stamp.to_sec()
            if k=='model':
                if 'delivery_quad' not in m.name: continue
                i=m.name.index('delivery_quad')
                data[k].append([t,*vec(m.pose[i].position),math.hypot(*vec(m.twist[i].linear))])
            elif k=='state':
                data[k].append([t,int(m.connected),int(m.armed)])
            else:
                pose=m.pose if k=='vision' else m.pose.pose
                data[k].append([t,*vec(pose.position),m.header.stamp.to_sec()])
    out['counts']={k:len(a) for k,a in data.items()}
    save()
    end=data['vision'][-1][0]
    windows={}
    for k,rows in data.items():
        a=np.array([r for r in rows if r[0]>=end-5 and r[0]<=end])
        check(len(a)>=3,'no data '+k)
        windows[k]=a
        if k!='state':
            checks[k+'_window']=bool(np.isfinite(a).all() and np.ptp(a[:,0])>4.5 and np.diff(a[:,0]).max()<.25)
        if k in ('local','vision','lio'):
            checks[k+'_stamp']=bool(np.diff(a[:,4]).min()>0 and (a[:,0]-a[:,4]).max()<.35)
    checks['state']=not any(r[2] for r in data['state']) and bool(np.all(windows['state'][:,1]))
    model=windows['model']
    out['truth_xyz_span_m']=np.ptp(model[:,1:4],axis=0).tolist()
    out['base_rest_median_m']=float(np.median(model[:,3]))
    out['truth_speed_peak_mps']=float(model[:,4].max())
    checks['stationary']=out['truth_speed_peak_mps']<=.05 and abs(out['base_rest_median_m']-.0775)<.015
    for k in ('local','vision','lio'):
        out[k+'_xyz_last_m']=windows[k][-1,1:4].tolist()
        out[k+'_z_abs_max_m']=float(np.max(np.abs(windows[k][:,3])))
        checks[k+'_relative_height']=out[k+'_z_abs_max_m']<=.10
    # Check each recent bridge position against its source sample and the
    # observed NED visual input against the original bridge's full position set.
    origins=np.array(data['lio'])
    check(len(origins)>0,'missing source')
    checks['bridge_copy']=all(bool(np.any((np.max(abs(origins[:,1:4]-p[1:4]),axis=1)<1e-8)&
              (origins[:,4]<=p[4])&(p[4]-origins[:,4]<.35))) for p in windows['vision'])
    xyz=np.column_stack([v['position[1]'],v['position[0]'],-v['position[2]']])
    vis=np.array(data['vision'])[:,1:4]
    out['ev_count']=len(xyz)
    out['ev_position_matches']=sum(float(np.min(np.linalg.norm(vis-r,axis=1)))<.0001 for r in xyz)
    checks['ev_matches']=len(xyz)>30 and out['ev_position_matches']>=len(xyz)-1
    out['ground_only_pass']=all(checks.values())
    save()
    print(json.dumps(out,indent=2))
    check(out['ground_only_pass'],'ground checks failed')


if __name__=='__main__':
    if sys.argv[1:] in (['graph_before'],['graph_after']): graph(sys.argv[1])
    elif sys.argv[1:]==['offline']: offline()
    else: raise SystemExit(2)
