"""One mode request in a stationary private simulation. No mission worker."""
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import time

import rospy
from mavros_msgs.msg import State, PositionTarget
from mavros_msgs.srv import SetMode
from freeze import checked_server

def require(ok,msg):
    if not ok:
        raise RuntimeError(msg)

def fields(topic):
    text=Path(topic).read_text()
    return dict(re.findall(r'^\s*(\w+):\s*(\S+)',text,re.M))

def snapshot(suffix):
    for k in ('vehicle_status','failsafe_flags','health_report','vehicle_local_position',
              'estimator_status','estimator_status_flags','estimator_selector_status',
              'estimator_aid_src_ev_pos','estimator_aid_src_ev_hgt','offboard_control_mode',
              'vehicle_command_ack','event'):
        with open(k+'.'+suffix,'w') as f:
            subprocess.run([sys.argv[1],k],cwd='sitl',timeout=1,stdout=f,stderr=subprocess.STDOUT)

ns='/delivery_sim/mavros/'
states=[]
points=[]
def state(m):
    states.append([rospy.get_time(),m.connected,m.armed,m.mode,m._connection_header['callerid']])
def point(m):
    points.append([rospy.get_time(),m._connection_header['callerid']])

def check():
    checked_server()
    for k in ('SITL','MAVROS'):
        require(Path('/proc',os.environ[k+'_PID'],'exe').resolve()==Path(os.environ[k+'_EXE']).resolve(),k)
    require(os.environ['D_STATIC']==os.environ['D_MODE_ONLY']==os.environ['D_NOGNSS']=='1'
            and b'--script-start' not in Path('/proc/1/cmdline').read_bytes(),'stationary only')
    require(os.environ['ROS_MASTER_URI']=='http://127.0.0.1:11311' and rospy.get_param('/use_sim_time')
            and rospy.get_param(ns+'fcu_url')=='udp://127.0.0.1:14540@127.0.0.1:14557'
            and not rospy.get_param(ns+'gcs_url'),'transport')
    now=rospy.get_time()
    require(states and now-states[-1][0]<2 and all(c and not a and who=='/delivery_sim/mavros' for _,c,a,_,who in states),'state')
    require(len(points)>30 and points[-1][0]-points[0][0]>1 and now-points[-1][0]<.25 and
            all(who=='/delivery_sim/cxr_egoctrl_v1' for _,who in points) and
            max(b[0]-a[0] for a,b in zip(points,points[1:]))<.25,'setpoint stream')

before=json.loads(Path('no_gnss.json').read_text())
require(all(v for k,v in before['checks'].items() if not k.startswith('pre_flight_checks_pass')),'local admission')
rospy.init_node('mode_only')
sub=rospy.Subscriber(ns+'state',State,state)
raw=rospy.Subscriber(ns+'setpoint_raw/local',PositionTarget,point)
time.sleep(2.6)
snapshot('before')
check()
require(states[-1][3]=='AUTO.LOITER' and fields('vehicle_status.before')['arming_state']=='1','unexpected initial state')
out={'request_s':rospy.get_time(),'initial':states[-1]}
try:
    out['mode_sent']=rospy.ServiceProxy(ns+'set_mode',SetMode)(0,'OFFBOARD').mode_sent
except rospy.ServiceException as exc:
    out['error']=str(exc)
Path('mode_request.json').write_text(json.dumps(out))
results=[]
for i in range(3):
    time.sleep(1.25)
    suffix='after'+str(i)
    snapshot(suffix)
    vs=fields('vehicle_status.'+suffix)
    loc=fields('vehicle_local_position.'+suffix)
    flags=fields('estimator_status_flags.'+suffix)
    results.append(vs.get('nav_state')=='14' and vs.get('arming_state')=='1'
                   and vs.get('pre_flight_checks_pass')=='True'
                   and all(loc.get(k)=='True' for k in ('xy_valid','z_valid','v_xy_valid','v_z_valid'))
                   and flags.get('cs_yaw_align')=='True' and flags.get('cs_gps')=='False')
out.update(states=states.copy(),points=len(points),native_checks=results)
Path('mode_stream.json').write_text(json.dumps(dict(points=points,states=states)))
check()
out['pass']=bool(out.get('mode_sent') and all(results) and states[-1][3]=='OFFBOARD')
Path('result.json').write_text(json.dumps(out,indent=2))
print(out)
sys.exit(int(not out['pass']))
