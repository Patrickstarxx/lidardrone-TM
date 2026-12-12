"""Publish Gazebo observations and the known map only. Observe the original ROS chain."""
import csv
import os
import json
import math
from pathlib import Path
import socket
import sys
import time
import threading
from start_sitl import request
from collections import Counter

import rospy
from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import PoseStamped, TwistStamped
from mavros_msgs.msg import State, PositionTarget
from nav_msgs.msg import Odometry
from msg.msg import NAV_WYPT_MODE
from quadrotor_msgs.msg import PositionCommand
from sensor_msgs import point_cloud2
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Header
from tf.transformations import quaternion_matrix
from traj_utils.msg import Bspline

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'avoidance'))
multi=Path('manifest.json').is_file()
if multi:
    import run_scene as scene
    from run_scene import centers, GOAL, MARGIN, TOL, LIMIT, clearance, cloud_points, finished
else:
    from scene import CENTER, GOAL, MARGIN, TOL, LIMIT, clearance, cloud_points, finished
    centers={'parcel_block':CENTER}

moving=os.environ.get('D_MOVE')=='1'
if moving:
    import fusion_watch as watch
clock = time.monotonic
ns = '/delivery_sim/'
latest = {}
counts = Counter()
report = {'pass':False, 'inputs':'gazebo_truth+known_box', 'arrival_error_m':None,
          'min_clearance_m':None, 'planned_min_clearance_m':None, 'elapsed_s':None}
if multi:
    report.update(inputs='gazebo_truth+known_geometry',geometry=scene.stats)
owners = {'nav_mode':'offb_NAV','goal':'offb_NAV','planned':'trajectory','ego/planning/bspline':'ego',
          'mavros/setpoint_raw/local':'cxr_egoctrl_v1','mavros/state':'mavros'}


def require(ok, reason):
    if not ok:
        raise RuntimeError(reason)


def xyz(v):
    return v.x,v.y,v.z


def receive(msg, key):
    caller = msg._connection_header['callerid']
    counts[key+' from '+caller] += 1
    latest[key] = clock(),msg,caller


def truth(msg):
    if 'iris' not in msg.name:
        return
    observed={}
    for name,center in centers.items():
        if name not in msg.name:
            return
        p=msg.pose[msg.name.index(name)]
        observed[name]=xyz(p.position)
        if not math.dist(observed[name],center)<.001 or abs(p.orientation.w)<.999999:
            return
    report['checked_models']=observed
    i=msg.name.index('iris')
    latest['model'] = clock(),(msg.pose[i],msg.twist[i]),msg._connection_header['callerid']


def fresh(key,age):
    return key in latest and clock()-latest[key][0] < age


def graph():
    code,_,state = rospy.get_master().getSystemState()
    require(code==1,'ROS graph unavailable')
    pubs,subs = map(dict,state[:2])
    nodes={}
    for line in Path('binaries.sha256').read_text().splitlines():
        sha,exe=line.split(None,1)
        nodes[ns+Path(exe).name]=dict(exe=exe,sha256=sha)
    Path('graph.json').write_text(json.dumps(dict(publishers=pubs,subscribers=subs,nodes=nodes),indent=2))
    for key,owner in owners.items():
        require(pubs.get(ns+key)==[ns+owner], 'unexpected publisher for '+key)
    for topic,actor in [('nav_mode','cxr_egoctrl_v1'),('goal','ego'),('planned','cxr_egoctrl_v1'),('truth','cxr_egoctrl_v1'),
                        ('truth','ego'),('truth_pose','offb_NAV'),('mavros/setpoint_raw/local','mavros')]:
        if moving:
            topic={('truth','ego'):'lio/odom',('truth','cxr_egoctrl_v1'):'mavros/local_position/odom',
                   ('truth_pose','offb_NAV'):'mavros/local_position/pose'}.get((topic,actor),topic)
        require(ns+actor in subs.get(ns+topic,[]),'missing subscriber '+actor+' on '+topic)


def main(tracks,events):
    require(socket.if_nameindex()==[(1,'lo')] and b'run_original.sh\0--inside\0' in
            Path('/proc/1/cmdline').read_bytes(), 'requires run_original.sh')
    rospy.init_node('observe')
    require(rospy.get_namespace()==ns and rospy.get_param('/use_sim_time'), 'not simulation')
    rospy.Subscriber('/gazebo/model_states',ModelStates,truth,queue_size=1)
    opt_in=sys.argv[1:]==['--script-start']
    outcome={}
    report.update(script_start=opt_in,startup=outcome,actual_samples=0,planned_samples=0)
    worker=None
    raw = 'mavros/setpoint_raw/local'
    grid = 'ego/grid_map/occupancy_inflate'
    for topic,cls in [('mavros/state',State),('mavros/local_position/pose',PoseStamped),(raw,PositionTarget),('goal',PoseStamped),('nav_mode',NAV_WYPT_MODE),
                      ('planned',PositionCommand),('ego/planning/bspline',Bspline),(grid,PointCloud2)]:
        rospy.Subscriber(topic,cls,receive,topic,queue_size=1,buff_size=16777216 if topic==grid else 65536)
    if moving:
        report.update(inputs='FAST-LIO+registered_cloud+PX4_EV')
        watch.start(report)
    else:
        odom = rospy.Publisher('truth',Odometry,queue_size=1)
        pose = rospy.Publisher('truth_pose',PoseStamped,queue_size=1)
        vel = rospy.Publisher('truth_velocity',TwistStamped,queue_size=1)
        obstacle = rospy.Publisher('obstacle',PointCloud2,queue_size=1)
        cache_start=clock()
        cloud = point_cloud2.create_cloud_xyz32(Header(frame_id='world'),list(cloud_points()))
        if multi:
            require(cloud.width==sum(scene.manifest['cloud_counts'].values()),'wrong cloud size')
        report.update(cloud_points=cloud.width,cache_s=clock()-cache_start)
    start = clock()
    ready = flight = hold = None
    last_cloud = last_cmd = last_stamp = 0
    advanced = start
    while not rospy.is_shutdown():
        time.sleep(.025)
        now = clock()
        stamp = rospy.Time.now()
        if stamp.to_sec()>last_stamp:
            advanced,last_stamp = now,stamp.to_sec()
        if ready is None:
            require(now-start<35, 'readiness timeout, received '+str(sorted(latest)))
        if not fresh('model',.5) or not last_stamp:
            require(ready is None,'stale Gazebo truth')
            continue
        _,(p,v),publisher = latest['model']
        require(publisher=='/gazebo','truth source '+publisher)
        report['truth_source']=publisher
        point = xyz(p.position)
        require(all(map(math.isfinite,point+xyz(v.linear)+xyz(v.angular))), 'invalid truth')
        if moving:
            if grid in latest and now-last_cloud>.25:
                scene.inspect_map(latest[grid],stamp.to_sec(),point,last_cloud)
                last_cloud=now
            watch.check(latest,stamp.to_sec(),ready,worker,scene.stats)
        else:
            h = Header(frame_id='world',stamp=stamp)
            o = Odometry(header=h,child_frame_id='base_link')
            o.pose.pose = p
            q = p.orientation
            rot = quaternion_matrix([q.x,q.y,q.z,q.w])[:3,:3].T
            for src,dst in [(v.linear,o.twist.twist.linear),(v.angular,o.twist.twist.angular)]:
                dst.x,dst.y,dst.z = rot.dot(xyz(src))
            odom.publish(o)
            pose.publish(PoseStamped(header=h,pose=p))
            vel.publish(TwistStamped(header=h,twist=v))
            if now-last_cloud>(.5 if multi else .25):
                if multi and grid in latest:
                    scene.inspect_map(latest[grid],stamp.to_sec(),point,last_cloud)
                send=clock()
                cloud.header.stamp=stamp
                obstacle.publish(cloud)
                if multi:
                    scene.stats['cloud_sent']+=1
                    scene.stats['max_publish_s']=max(clock()-send,scene.stats.get('max_publish_s',0))
                last_cloud=now
        ok = (fresh('mavros/state',3) and latest['mavros/state'][1].connected and
              fresh(raw,.5) and fresh(grid,2) and latest[grid][1].width and now-advanced<.5)
        if moving and ready is None and not watch.available(latest):
            continue
        if not ok:
            if ready is not None:
                report['age_s']={k:now-latest[k][0] for k in ('mavros/state',raw,grid)}
                report['age_s']['clock']=now-advanced
                raise RuntimeError('stale clock, state, map or tracking command')
            continue
        state = latest['mavros/state'][1]
        if ready is None:
            graph()
            ready=now
            report['ready']=True
        for key,owner in owners.items():
            if key in latest:
                require(latest[key][2]==ns+owner, 'unexpected message source '+key)
        cmd=latest[raw][1]
        report.update(mode=state.mode,armed=state.armed,connected=state.connected,
                      map_points=latest[grid][1].width,operator_wait_s=(flight or now)-ready)
        nav=latest['nav_mode'][1].nav_mode if 'nav_mode' in latest else -1
        if nav==NAV_WYPT_MODE.TAKEOFF:
            report['takeoff_mode']=True
        events.writerow((stamp.to_sec(),state.mode,state.armed,latest[raw][2],cmd.type_mask,*xyz(cmd.velocity),nav))
        if flight is None:
            if opt_in and worker is None and now-ready>=4:
                require(not state.armed and math.dist(point[:2],scene.scene['spawn_xyz_m'][:2] if multi else (0,0))<.15,'invalid initial state')
                graph()
                if moving:
                    watch.authorize(scene.stats,stamp.to_sec())
                worker=threading.Thread(target=request,args=(latest,fresh,outcome),daemon=True)
                worker.start()
            require('error' not in outcome,outcome.get('error'))
            require(opt_in or not state.armed,'unexpected arm in default preflight')
            if outcome.get('confirmed') and state.armed and state.mode=='OFFBOARD':
                flight=now
                if multi:
                    scene.begin(stamp.to_sec())
            else:
                require(now-ready<(19 if opt_in else 15),'operator start missing: original nodes require OFFBOARD and armed')
        t=now-(flight or ready)
        if multi and flight:
            t=stamp.to_sec()-scene.manifest['start_s']
            if report['elapsed_s'] is not None and t<=report['elapsed_s']:
                continue
            scene.capture(t,latest)
        d=clearance(point,'actual') if multi and flight else clearance(point)
        tracks['actual' if flight else 'preflight'].writerow((t,*point,d))
        if not flight:
            continue
        require(report['elapsed_s'] is None or t-report['elapsed_s']<=.5,'truth sampling gap')
        report['actual_samples']+=1
        require(state.armed and state.mode=='OFFBOARD','lost flight state')
        if moving:
            require(t<=32, "moving probe time limit")
        require(t<=LIMIT and d>=MARGIN,'time or clearance limit')
        report.update(elapsed_s=t,arrival_error_m=math.dist(point,GOAL))
        report['min_clearance_m']=min(d,report['min_clearance_m'] if report['min_clearance_m'] is not None else d)
        if not all(k in latest for k in ('goal','planned','ego/planning/bspline')):
            require(t<25,'dispatch or planning timeout')
            continue
        require(math.dist(xyz(latest['goal'][1].pose.position),GOAL)<.001,'unexpected dispatch')
        report['goal']=xyz(latest['goal'][1].pose.position)
        report['goal_source']=latest['goal'][2]
        report['goal_sim_s']=latest['goal'][1].header.stamp.to_sec()
        sample,plan,_=latest['planned']
        target=xyz(plan.position)
        require(all(map(math.isfinite,target)), 'nonfinite plan')
        if sample!=last_cmd:
            report['planned_samples']+=1
            last_cmd=sample
            c=clearance(target,'planned') if multi else clearance(target)
            tracks['planned'].writerow((t,*target,c))
            require(c>=MARGIN,'planned clearance')
            prev=report['planned_min_clearance_m']
            report['planned_min_clearance_m']=min(c,prev if prev is not None else c)
        if (nav==NAV_WYPT_MODE.TRAJ_TRACK and cmd.type_mask & 0x38 == 0
                and math.hypot(cmd.velocity.x,cmd.velocity.y)>.05 and latest[raw][0]>=latest['goal'][0]):
            report['tracking_motion']=True
        if moving and report.get('tracking_motion') and point[0]>=1.0:
            watch.finish(scene.stats,stamp.to_sec(),scene.manifest['start_s'])
            report.update(stage='moving_probe',reason='first metre tracked, route not evaluated')
            report['pass']=True
            return
        spline=latest['ego/planning/bspline'][1]
        end=spline.start_time.to_sec()+spline.knots[-1-spline.order]-spline.knots[spline.order]
        report['end_gap_s']=end-plan.header.stamp.to_sec()
        complete=(spline.traj_id==plan.trajectory_id and finished(stamp.to_sec(),plan.header.stamp.to_sec(),end,target))
        require(complete or fresh('planned',.7),'trajectory interrupted')
        if complete and report['arrival_error_m']<=TOL:
            hold=hold or t
            if t-hold>=(scene.cfg['hold_s'] if multi else 1):
                if multi:
                    require(set(scene.stats['grid_seen'])==set(centers),'incomplete obstacle coverage')
                require(report.get('takeoff_mode'),'missing original TAKEOFF mode')
                require(report.get('tracking_motion'),'no tracking motion')
                graph()
                report.update({'stage':'arrived','pass':True,'reason':'arrived and held'})
                return
        else:
            hold=None
    raise RuntimeError('ROS shutdown')


if __name__=='__main__':
    from contextlib import ExitStack
    try:
        with ExitStack() as files:
            def writer(name,columns):
                out=csv.writer(files.enter_context(open(name+'.csv','w',buffering=1)))
                out.writerow(columns.split(','))
                return out
            main({k:writer(k,'elapsed_s,x,y,z,clearance_m') for k in ['actual','planned','preflight']},
                 writer('commands','sim_s,mode,armed,caller,mask,vx,vy,vz,nav_mode'))
    except Exception as exc:
        report['reason']=str(exc)
    report['messages']=dict(counts)
    data=json.dumps(report,indent=2,allow_nan=False)
    Path('result.json').write_text(data+'\n')
    print(data)
    sys.exit(0 if report['pass'] else 1)
