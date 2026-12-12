import csv
import json
import math
import os
import socket
import time
from pathlib import Path

import rospy as ros
from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, SetMode
from nav_msgs.msg import Odometry
from quadrotor_msgs.msg import PositionCommand
from sensor_msgs import point_cloud2
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Header
from traj_utils.msg import Bspline
from scene import finished, START, GOAL, CENTER, TOL, MARGIN, LIMIT, cloud_points, clearance

clock = time.monotonic
latest = {}
report = dict(elapsed_s=None, min_clearance_m=None, planned_min_clearance_m=None,
              arrival_error_m=None, planned_samples=0, actual_samples=0, stage='init')

def check(ok, reason):
    if not ok:
        raise RuntimeError(reason)

def xyz(p):
    return (p.x,p.y,p.z)

def pose(p):
    msg = PoseStamped(header=Header(frame_id='world', stamp=ros.Time.now()))
    msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = p
    msg.pose.orientation.w = 1
    return msg

def truth(msg):
    if 'iris' in msg.name and 'parcel_block' in msg.name:
        i = msg.name.index('iris')
        if math.dist(xyz(msg.pose[msg.name.index('parcel_block')].position),CENTER) < .001:
            latest['truth'] = clock(), (msg.pose[i],msg.twist[i])

def fresh(key, age):
    return key in latest and clock()-latest[key][0] < age

def run(actual, planned):
    check(socket.if_nameindex() == [(1,'lo')] and os.getuid() == 0
          and b'run_avoidance.sh\0--inside\0' in Path('/proc/1/cmdline').read_bytes()
          and os.environ.get('ROS_MASTER_URI') == 'http://127.0.0.1:11311',
          'requires isolated launcher')
    ros.init_node('mission')
    check(ros.get_namespace() == '/delivery_sim/' and ros.get_param('/use_sim_time')
          and ros.get_param('mavros/fcu_url') == 'udp://127.0.0.1:14540@127.0.0.1:14557'
          and not ros.get_param('mavros/gcs_url'), 'incorrect simulation namespace or transport')
    ros.Subscriber('/gazebo/model_states',ModelStates,truth,queue_size=1)
    for key,topic,cls in [('state','mavros/state',State),('local','mavros/local_position/pose',PoseStamped),
                          ('spline','ego/planning/bspline',Bspline),
                          ('cmd','planned',PositionCommand),('map','ego/grid_map/occupancy_inflate',PointCloud2)]:
        ros.Subscriber(topic,cls,lambda msg,k=key: latest.update({k:(clock(),msg)}),queue_size=1)
    odom = ros.Publisher('truth',Odometry,queue_size=1)
    cloud = ros.Publisher('obstacle',PointCloud2,queue_size=1)
    goal = ros.Publisher('goal',PoseStamped,queue_size=1)
    sp = ros.Publisher('mavros/setpoint_position/local',PoseStamped,queue_size=1)
    arm = ros.ServiceProxy('mavros/cmd/arming',CommandBool)
    mode = ros.ServiceProxy('mavros/set_mode',SetMode)
    points = point_cloud2.create_cloud_xyz32(Header(frame_id='world'),list(cloud_points()))
    start = clock()
    last_cloud = last_request = last_cmd = 0
    ready = flight = sent = settled = None
    target = START
    report['stage'] = 'startup'
    previous = None
    while not ros.is_shutdown():
        time.sleep(.025)
        now = clock()
        if flight is None:
            check(now-start < 55, 'startup timeout, received '+str(sorted(latest)))
        else:
            report['elapsed_s'] = now-flight
            check(now-flight <= LIMIT, 'mission timeout')
        connected = fresh('state',3) and latest['state'][1].connected
        if not (connected and fresh('truth',.6) and fresh('local',.8)):
            check(ready is None, 'disconnected or stale Gazebo/MAVROS data')
            continue
        state = latest['state'][1]
        model,twist = latest['truth'][1]
        p = xyz(model.position)
        local = xyz(latest['local'][1].pose.position)
        check(all(map(math.isfinite,p+local)), 'invalid position')
        if ready is None:
            check(not state.armed and math.dist(p[:2],START[:2]) < .15, 'invalid initial state')
            ready = now
            report['stage'] = 'prestream'
        msg = Odometry(header=Header(frame_id='world',stamp=ros.Time.now()),child_frame_id='iris')
        msg.pose.pose, msg.twist.twist = model,twist
        odom.publish(msg)
        if now-last_cloud > .25:
            points.header.stamp = ros.Time.now()
            cloud.publish(points)
            last_cloud = now
        if flight is None:
            if state.armed and state.mode == 'OFFBOARD':
                flight = now
                report['stage'] = 'takeoff'
            elif now-ready > 3 and now-last_request > 1.5:
                last_request = now
                if state.mode != 'OFFBOARD':
                    mode(0,'OFFBOARD')
                elif fresh('map',2) and latest['map'][1].width and goal.get_num_connections():
                    arm(True)
        if flight is not None:
            check(state.armed and state.mode == 'OFFBOARD', 'unexpected mode or disarm')
            elapsed = now-flight
            check(previous is None or now-previous <= .5, "sampling gap")
            previous = now
            report['elapsed_s'] = elapsed
            d = clearance(p)
            report['arrival_error_m'] = math.dist(p,GOAL)
            report['actual_samples'] += 1
            report['min_clearance_m'] = min(d, report['min_clearance_m'] if report['min_clearance_m'] is not None else d)
            actual.writerow((elapsed,*p,d))
            check(d >= MARGIN, 'actual clearance violation')
            check(-1 < p[0] < 8 and abs(p[1]) < 4 and -.1 < p[2] < 3.5, 'outside test area')
            if sent is None and math.dist(p,START)<.12 and math.dist(xyz(twist.linear),(0,0,0))<.15:
                check(fresh('map',2) and latest['map'][1].width, 'no obstacle map')
                goal.publish(pose(GOAL))
                sent = now
                report['stage'] = 'planning'
            if sent is not None:
                check(fresh('map',2), 'stale map')
                complete = False
                if 'cmd' in latest:
                    stamp,cmd = latest['cmd']
                    if stamp != last_cmd:
                        last_cmd = stamp
                        target = xyz(cmd.position)
                        check(all(map(math.isfinite,target)), 'invalid plan')
                        d = clearance(target)
                        planned.writerow((elapsed,*target,d))
                        report['planned_samples'] += 1
                        prev = report['planned_min_clearance_m']
                        report['planned_min_clearance_m'] = d if prev is None else min(prev,d)
                        check(d >= MARGIN, 'planned clearance violation')
                        report['stage'] = 'tracking'
                    if 'spline' in latest:
                        spline = latest['spline'][1]
                        if spline.traj_id == cmd.trajectory_id:
                            k = spline.order
                            duration = spline.knots[-1-k] - spline.knots[k]
                            end = spline.start_time.to_sec()+duration
                            complete = finished(ros.get_time(),cmd.header.stamp.to_sec(),end,target)
                            report['end_gap_s'] = end-cmd.header.stamp.to_sec()
                    check(fresh('cmd',.7) or complete, 'trajectory interrupted')
                else:
                    check(now-sent < 5, 'no EGO trajectory')
                if complete and report["arrival_error_m"] <= TOL:
                    settled = settled or now
                    if now-settled >= 1:
                        report['stage'] = 'arrived'
                        return
                else:
                    settled = None
        # Translate the Gazebo world error into the current MAVROS local ENU frame.
        sp.publish(pose(tuple(l+t-a for l,t,a in zip(local,target,p))))
    raise RuntimeError('ROS shutdown')

if __name__ == '__main__':
    try:
        with open('actual.csv','w',buffering=1) as a, open('planned.csv','w',buffering=1) as b:
            writers = [csv.writer(f) for f in (a,b)]
            for writer in writers:
                writer.writerow(('elapsed_s','x','y','z','clearance_m'))
            run(*writers)
        report.update({'pass':True,'reason':'arrived and held'})
    except Exception as error:
        report.update({'pass':False,'reason':str(error)})
    finally:
        data = json.dumps(report,indent=2,allow_nan=False)
        Path('result.json').write_text(data+'\n')
        print(data,flush=True)
    raise SystemExit(0 if report['pass'] else 1)
