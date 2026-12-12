"""One opt-in simulated operator action. No publishers or flight control loop."""
import os
from pathlib import Path
import socket
import time

import rospy
from mavros_msgs.srv import CommandBool, SetMode


def guard(condition, reason):
    if not condition:
        raise RuntimeError(reason)


def isolate():
    cmd = Path('/proc/1/cmdline').read_bytes().split(b'\0')
    guard(cmd[-2] == b'--script-start' and cmd[-4].endswith(b'--inside')
          and cmd[-5].endswith(b'/run_original.sh'), 'explicit isolated launch required')
    guard(socket.if_nameindex() == [(1, 'lo')] and os.getuid() == 0
          and Path('/proc/self/uid_map').read_text().split()[-1] == '1', 'private namespace required')
    guard(os.environ['ROS_MASTER_URI'] == 'http://127.0.0.1:11311'
          and rospy.get_namespace() == '/delivery_sim/' and rospy.get_param('/use_sim_time')
          and rospy.get_param('mavros/fcu_url') == 'udp://127.0.0.1:14540@127.0.0.1:14557'
          and not rospy.get_param('mavros/gcs_url'), 'wrong transport')
    for var in ('SITL','GZ','MAVROS'):
        proc = Path('/proc') / os.environ[var+'_PID']
        guard((proc/'exe').resolve() == Path(os.environ[var+'_EXE']).resolve(), var+' unavailable')


def request(latest, fresh, outcome):
    """The observer starts this worker after graph validation, keeping truth updates live."""
    try:
        outcome['requests']=[]
        deadline = time.monotonic()+13
        for srv in ('mavros/set_mode','mavros/cmd/arming'):
            rospy.wait_for_service(srv,timeout=3)
        mode = rospy.ServiceProxy('mavros/set_mode',SetMode)
        arm = rospy.ServiceProxy('mavros/cmd/arming',CommandBool)
        last = 0
        sent = accepted = False
        while time.monotonic()<deadline and not rospy.is_shutdown():
            time.sleep(.1)
            isolate()
            guard(fresh('model',.5) and fresh('mavros/state',2.5)
                  and fresh('mavros/setpoint_raw/local',.25)
                  and fresh('ego/grid_map/occupancy_inflate',1.5), 'stale readiness')
            state = latest['mavros/state'][1]
            guard(state.connected, 'disconnected')
            if state.armed:
                guard(accepted and state.mode=='OFFBOARD', 'unexpected arm state')
                outcome['confirmed']=True
                print('confirmed OFFBOARD armed',flush=True)
                return
            if accepted or time.monotonic()-last<1.5 or not fresh('mavros/local_position/pose',.7):
                continue
            last=time.monotonic()
            if state.mode!='OFFBOARD':
                sent=mode(0,'OFFBOARD').mode_sent
                outcome['requests'].append(dict(sim_s=rospy.get_time(),mode_sent=sent))
                print('OFFBOARD mode_sent', sent, flush=True)
            elif sent:
                response=arm(True)
                accepted=response.success and response.result==0
                outcome['requests'].append(dict(sim_s=rospy.get_time(),observed_mode=state.mode,
                                                arm_success=response.success,result=response.result))
                print('arm success/result',response.success,response.result,flush=True)
        raise RuntimeError('operator request or state confirmation timed out')
    except Exception as exc:
        outcome['error']=str(exc)
