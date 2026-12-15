"""Bounded local ROS graph. Stub inputs only; launched exclusively by private_node.sh."""
import difflib
import json
import os
from pathlib import Path
import pty
import signal
import socket
import subprocess
import sys
import time

import yaml
from terminal_guard import SOURCE, HERE, ROUTE, pinned, edit, sha


def require(ok, why):
    if not ok:
        raise RuntimeError(why)


def isolated():
    require(os.getppid()==1 and Path.cwd().parent==Path('/tmp') and
            Path.cwd().name.startswith('grid-private.') and
            socket.if_nameindex()==[(1,'lo')] and
            os.environ.get('ROS_MASTER_URI')=='http://127.0.0.1:11311' and
            os.environ.get('ROS_IP')=='127.0.0.1' and
            os.readlink('/proc/self/ns/net') not in Path('parent.ns').read_text() and
            os.readlink('/proc/self/ns/pid') not in Path('parent.ns').read_text(), 'isolation')


def prepare():
    data=SOURCE.read_bytes()
    body=edit(data)
    require(sha(body.encode())=='2905e61bafc1f1fbe81798d7c4ec5f06e6e65f89ed778166916715c724bbb999',
            'copy must equal unit-tested SHA')
    Path('offb_NAV.cpp').write_text(body)
    Path('guard.diff').write_text(''.join(difflib.unified_diff(data.decode().splitlines(True),
         body.splitlines(True),fromfile='original',tofile='simulation-copy')))


def probe(rows):
    import rospy
    from geometry_msgs.msg import PoseStamped
    from rosgraph_msgs.msg import Clock
    from mavros_msgs.msg import State
    ns='/grid_unit'
    owner=ns+'/offb_NAV'
    rospy.init_node('fixture')
    rospy.set_param('/waypoints',rows)
    require(rospy.get_param('/use_sim_time') is True, 'clock mode')
    goals=[]
    def save(m):
        p=m.pose.position
        q=m.pose.orientation
        goals.append(dict(caller=m._connection_header['callerid'],frame=m.header.frame_id,
                          stamp=m.header.stamp.to_nsec(),xyz=[p.x,p.y,p.z],q=[q.x,q.y,q.z,q.w]))
    clock=rospy.Publisher('/clock',Clock,queue_size=10)
    state=rospy.Publisher(ns+'/fixture/state',State,queue_size=10)
    pose=rospy.Publisher(ns+'/fixture/pose',PoseStamped,queue_size=10)
    sub=rospy.Subscriber(ns+'/goal',PoseStamped,save,queue_size=100)
    remaps={'mavros/state':'fixture/state','mavros/local_position/pose':'fixture/pose',
            'mavros/local_position/velocity':'disabled/velocity',
            'mavros/cmd/arming':'disabled/no_arm','mavros/set_mode':'disabled/no_mode',
            '/offb_target_pos/target_pos':'goal','/nav_waypoint/wypt_type':'mode',
            '/mavros/setpoint_raw/local':'disabled/raw','/dog_target':'disabled/other',
            '/aruco_relative_position':'disabled/cam','/aruco_detection/markers':'disabled/images',
            '/delivery/robot_arrived':'disabled/ground','/move_base_simple/goal':'disabled/ui'}
    master,slave=pty.openpty()
    with open('node.log','wb') as log:
        node=subprocess.Popen(['./private_test_node','__ns:='+ns]+
              [k+':='+v for k,v in remaps.items()],stdin=slave,stdout=log,stderr=log)
        os.close(slave)
        try:
            deadline=time.monotonic()+10
            while not all(s.get_num_connections() for s in (state,pose,sub)):
                require(node.poll() is None and time.monotonic()<deadline,'handshake')
                clock.publish(Clock(rospy.Time(1)))
                time.sleep(.03)
            def inspect(name):
                graph=rospy.get_master().getSystemState()[2]
                Path(name+'.json').write_text(json.dumps(graph,indent=2))
                pubs,subs,services=map(dict,graph)
                require(pubs[ns+'/goal']==[owner] and subs[ns+'/goal']==['/fixture'],'goal graph')
                require(not subs.get(ns+'/disabled/raw') and not subs.get(ns+'/disabled/other'),'outlet')
                require(not any(k.startswith(ns+'/disabled/') for k in services),'services')
                require(set(v for group in graph for _,nodes in group for v in nodes)
                        <= {'/fixture','/rosout',owner}, 'unexpected ROS node')
            inspect('graph_before')
            expected=[[row['pose']['position'][k] for k in 'xyz'] for row in rows[:-1]]
            require(len(expected)==6 and rows[-1]['header']['frame_id']=='invalid','case')
            tick=100
            def feed(xyz, count):
                nonlocal tick
                for _ in range(count):
                    require(node.poll() is None and len(goals)<=6,'node exit or extra dispatch')
                    tick+=1
                    stamp=rospy.Time(tick//100,(tick%100)*10000000)
                    clock.publish(Clock(stamp))
                    if tick%5==0:
                        s=State(connected=True,armed=True,mode='OFFBOARD')
                        s.header.stamp=stamp
                        state.publish(s)
                        msg=PoseStamped()
                        msg.header.stamp=stamp
                        msg.header.frame_id='world'
                        msg.pose.orientation.w=1.
                        msg.pose.position.x,msg.pose.position.y,msg.pose.position.z=xyz
                        pose.publish(msg)
                    time.sleep(.006)
            for i,xyz in enumerate([[0.,0.,1.5]]+expected[:-1]):
                deadline_tick=tick+(850 if i==0 else 150)
                while len(goals)<=i:
                    require(tick<deadline_tick,'missing goal '+str(i+1))
                    feed(xyz,5)
                require(len(goals)==i+1 and goals[i]['xyz']==expected[i] and
                        goals[i]['caller']==owner and goals[i]['frame']=='world' and
                        goals[i]['q']==[0.,0.,0.,1.], 'goal mismatch')
            feed(expected[-1],150)
            # Normal repeated pose at the existing invalid marker. No new goals.
            feed([0.,0.,1.5],500)
            inspect('graph_after')
            require(node.poll() is None and len(goals)==6, 'terminal behavior')
        finally:
            if node.poll() is None:
                node.send_signal(signal.SIGINT)
                # Release any simulated Rate::sleep still waiting for a clock.
                for _ in range(50):
                    if node.poll() is not None: break
                    clock.publish(Clock(rospy.Time(100)))
                    time.sleep(.03)
            node.wait(timeout=4)
            os.close(master)
    text=Path('node.log').read_text(errors='replace')
    trace=text.count('frame_id:invalid')
    require(node.returncode==0 and trace>=20 and len(goals)==6 and
            all(a['stamp']<b['stamp'] for a,b in zip(goals,goals[1:])) and
            'runtime error:' not in text and 'No more valid waypoints' not in text, 'terminal audit')
    result=dict(scope='synthetic isolated ROS, full guarded node only',node_exit=node.returncode,
                goals=goals,invalid_reads_logged=trace,terminal_pose_s=1.5,
                marker_pose_s=5,flight_ready=False,pass_node_only=True)
    Path('result.json').write_text(json.dumps(result,indent=2))
    print(json.dumps(result))


if __name__=='__main__':
    isolated()
    rows=yaml.safe_load(pinned((HERE/'wide.yaml').read_bytes(),ROUTE))
    if sys.argv[1:]==['--prepare']: prepare()
    elif sys.argv[1:]==['--probe']: probe(rows)
    else: raise SystemExit(2)
