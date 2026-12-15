#!/usr/bin/env python3
"""Exit 0 for requested checks passed, 1 for failure, 77 for unavailable runtime."""
import argparse
import math
import os
from pathlib import Path
import re
import shutil
import signal
import socket
import struct
import subprocess
import sys
import tempfile
import time
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parent
MODEL = ROOT/'models/lite3'
LEGS = ('FL','FR','HL','HR')
def require(condition, explanation):
    if not condition:
        raise RuntimeError(explanation)

def static():
    model = ET.parse(MODEL/ET.parse(MODEL/'model.config').findtext('sdf')).getroot().find('model')
    joints = {j.get('name'):j for j in model.findall("joint[@type='revolute']")}
    expected = {leg+'_'+axis+'_joint' for leg in LEGS for axis in ('HipX','HipY','Knee')}
    require(set(joints)==expected, str(sorted(joints)))
    torso_mass = 0
    for link in model.findall('link'):
        mass = float(link.findtext('inertial/mass'))
        inertia = [float(link.findtext('inertial/inertia/'+k)) for k in ('ixx','iyy','izz')]
        require(mass>0 and min(inertia)>0 and 2*max(inertia)<=sum(inertia),link.get('name'))
        torso_mass += mass
    for j in joints.values():
        require(float(j.findtext('axis/limit/lower'))<0<float(j.findtext('axis/limit/upper')),j.get('name'))
    uris = set(e.text for e in model.iter('uri'))
    for uri in sorted(uris):
        require(uri.startswith('model://lite3/meshes/'),uri)
        data = (MODEL/'meshes'/Path(uri).name).read_bytes()
        count, = struct.unpack_from('<I',data,80)
        require(count>0 and len(data)==84+count*50,uri)
        print(Path(uri).name,count,'triangles')
    require(len(uris)==4,'mesh count')
    for leg in LEGS:
        foot=model.find("link[@name='%s_FOOT']"%leg)
        r=float(foot.findtext('collision/geometry/sphere/radius'))
        height=.352+float(foot.findtext('pose').split()[2])-r
        require(0<=height<.01,str(height))
    print('STATIC PASS:',len(joints),'revolute; mass',round(torso_mass,5),'kg; initial sole clearance',round(height,5),'m',flush=True)

def port():
    with socket.socket() as sock:
        sock.bind(('127.0.0.1',0))
        return sock.getsockname()[1]
def dynamic():
    if not all(shutil.which(c) for c in ('gzserver','roscore')):
        print('SKIP: requires Gazebo Classic 11 and sourced ROS 1 gazebo_ros')
        return 77
    probe=subprocess.run(['gzserver','--version'],stdout=subprocess.PIPE,
                         stderr=subprocess.STDOUT,text=True,timeout=8)
    print('version probe:',probe.returncode,probe.stdout.strip(),flush=True)
    require(re.search(r'(?i)version\s+11\.\d+',probe.stdout),probe.stdout)
    from std_srvs.srv import Empty
    from gazebo_msgs.srv import GetModelProperties, GetLinkState, ApplyJointEffort, GetJointProperties
    import rospy
    gzport,rosport=port(),port()
    while gzport==rosport:
        rosport=port()
    with tempfile.TemporaryDirectory() as tmp:
        os.environ.update(GAZEBO_MASTER_URI=f'http://127.0.0.1:{gzport}',ROS_MASTER_URI=f'http://127.0.0.1:{rosport}',ROS_IP='127.0.0.1',GAZEBO_MODEL_DATABASE_URI='',GAZEBO_MODEL_PATH=str(args.models.resolve()),ROS_HOME=tmp)
        processes=[]
        try:
            processes.append(subprocess.Popen(['roscore','-p',str(rosport)],start_new_session=True))
            import xmlrpc.client
            for _ in range(100):
                require(processes[0].poll() is None,'private roscore exited')
                try:
                    pid=xmlrpc.client.ServerProxy(os.environ['ROS_MASTER_URI']).getPid('/check')[2]
                    if pid: break
                except OSError: pass
                time.sleep(.1)
            else: raise RuntimeError('private ROS master unavailable')
            processes.append(subprocess.Popen(['gzserver','-u','--verbose','-s','libgazebo_ros_api_plugin.so',str(ROOT/'stand.world')],start_new_session=True))
            rospy.set_param('/use_sim_time',True)
            rospy.init_node('lite3_check',anonymous=True,disable_signals=True)
            def service(name,typ):
                path='/gazebo/'+name
                rospy.wait_for_service(path,timeout=30)
                return rospy.ServiceProxy(path,typ)
            props=service('get_model_properties',GetModelProperties)('lite3')
            require(props.success and not props.is_static,str(props))
            require(all(leg+'_'+axis+'_joint' in props.joint_names for leg in LEGS for axis in ('HipX','HipY','Knee')),str(props.joint_names))
            state=service('get_link_state',GetLinkState)
            def pose(name):
                res=state('lite3::'+name,'world')
                require(res.success,res.status_message)
                return res.link_state.pose
            require(shutil.which('gz'),'Gazebo Classic CLI required for contact evidence')
            listing=subprocess.check_output(['gz','topic','-l'],text=True,timeout=10)
            require('/gazebo/stand/physics/contacts' in listing,listing)
            print('confirmed topic /gazebo/stand/physics/contacts',flush=True)
            path=Path(tmp)/'contacts.txt'
            with path.open('w') as log:
                monitor=subprocess.Popen(['gz','topic','-e','/gazebo/stand/physics/contacts'],
                                         stdout=log,start_new_session=True)
            processes.append(monitor)
            # CLI diagnostics inherit stderr and are captured in the run log.
            time.sleep(.5)
            service('unpause_physics',Empty)()
            heights=[]
            xs=[]
            drift_ok=True
            start=rospy.Time.now().to_sec()
            for _ in range(100):
                p=pose('TORSO')
                xs.append(abs(p.position.x))
                heights.append(p.position.z)
                feet={leg:pose(leg+'_FOOT').position for leg in LEGS}
                print('sample',round(rospy.Time.now().to_sec(),3),
                      'torso',p.position.x,p.position.y,p.position.z,
                      'orientation',p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w,
                      'feet_xyz',[(leg,pt.x,pt.y,pt.z) for leg,pt in feet.items()],flush=True)
                drift_ok &= abs(p.position.x)<.15 and abs(p.position.y)<.15
                require(.20<p.position.z<.46 and abs(p.orientation.w)>.94,str(p))
                for leg in LEGS:
                    z=feet[leg].z
                    require(.015<z<.065,f'{leg} foot z={z}')
                time.sleep(.1)
            elapsed=rospy.Time.now().to_sec()-start
            require(elapsed>=8,'insufficient simulated time')
            print('gravity test:',elapsed,'sim seconds; torso z range',min(heights),max(heights))
            require(monitor.poll() is None,f'contact monitor exit={monitor.returncode}')
            contact_text=path.read_text(errors='replace')
            pairs=re.findall(r'collision1:\s*"([^"]+)"\s+collision2:\s*"([^"]+)"',contact_text)
            grounded={leg for leg in LEGS for a,b in pairs
                      if any(leg+'_FOOT' in foot and 'floor::' in floor
                             for foot,floor in ((a,b),(b,a)))}
            print('observed floor contact:',sorted(grounded),flush=True)
            require(grounded==set(LEGS),'missing foot-floor contact evidence')
            print('max abs x',max(xs),flush=True)
            require(drift_ok,'horizontal drift exceeded original 0.15 m threshold')
            joint='lite3::FL_HipX_joint'
            get=service('get_joint_properties',GetJointProperties)
            initial=get(joint).position[0]
            effort=service('apply_joint_effort',ApplyJointEffort)
            result=effort(joint,4.,rospy.Time(0),rospy.Duration(.4))
            require(result.success,result.status_message)
            delta=max(abs(get(joint).position[0]-initial) for _ in sampled_times())
            require(.002<delta<.3,str(delta))
            print('DYNAMIC PASS: FL_HipX_joint displacement',delta,'rad')
        finally:
            for proc in reversed(processes):
                if proc.poll() is None:
                    os.killpg(proc.pid,signal.SIGTERM)
                    try: proc.wait(timeout=5)
                    except subprocess.TimeoutExpired:
                        os.killpg(proc.pid,signal.SIGKILL)
                        proc.wait()
                print('child return',proc.args[0],proc.returncode,flush=True)
    return 0
def sampled_times():
    for i in range(20):
        time.sleep(.025)
        yield i
if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--static',action='store_true')
    parser.add_argument('--models',type=Path,default=ROOT/'models',help='runtime model directory for baseline A/B runs')
    args=parser.parse_args()
    static()
    sys.exit(0 if args.static else dynamic())
