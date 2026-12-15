"""Freeze only this PID-1 launcher's direct, private gzserver child."""
import json
import os
from pathlib import Path
import signal
import socket
import time


def checked_server():
    pid=int(os.environ['GZ_PID'])
    proc=Path('/proc')/str(pid)
    cmd=Path('/proc/1/cmdline').read_bytes().split(b'\0')
    if not (pid>1 and socket.if_nameindex()==[(1,'lo')] and
            Path('/proc/self/uid_map').read_text().split()[-1]=='1' and
            any(v.endswith((b'/run_original.sh',b'/check_freeze.sh')) for v in cmd)
            and b'--inside' in cmd and (proc/'exe').resolve()==Path(os.environ['GZ_EXE']).resolve()
            and Path(os.environ['GZ_EXE'])==Path('/usr/bin/gzserver') and (proc/'cwd').resolve()==Path.cwd()
            and (proc/'stat').read_text().split()[3]=='1'):
        raise RuntimeError('private gzserver identity not established')
    return pid


def freeze(reason):
    import rospy
    start=time.monotonic()
    trigger=rospy.get_time()
    pid=checked_server()
    os.kill(pid,signal.SIGSTOP)
    stat=Path('/proc')/str(pid)/'stat'
    while stat.read_text().split()[2]!='T':
        if time.monotonic()-start>.1:
            raise RuntimeError('freeze timeout')
    elapsed=time.monotonic()-start
    info=dict(reason=reason,pid=pid,trigger_sim_s=trigger,trigger_monotonic_s=start,
              stopped_wall_s=elapsed,state='T')
    path=Path('freeze.json')
    path.write_text(json.dumps(info,indent=2))
    time.sleep(.08)
    settled=rospy.get_time()
    time.sleep(.25)
    info.update(settled_sim_s=settled,clock_tail_s=settled-trigger,
                still_stopped=stat.read_text().split()[2]=='T' and rospy.get_time()==settled)
    path.write_text(json.dumps(info,indent=2))
    return info


if __name__=='__main__':
    import rospy
    from gazebo_msgs.msg import ModelStates
    rospy.init_node('freeze_test')
    points=[]
    def sample(msg):
        if 'probe' in msg.name:
            i=msg.name.index('probe')
            points.append([rospy.get_time(),msg.pose[i].position.z])
    sub=rospy.Subscriber('/gazebo/model_states',ModelStates,sample)
    until=time.monotonic()+8
    while len(points)<30 or points[-1][0]<=0 or points[0][1]-points[-1][1]<.05:
        if time.monotonic()>until:
            raise RuntimeError('no falling test body')
        time.sleep(.002)
    before=points[-1]
    result=freeze('falling sphere displacement threshold')
    Path('samples.json').write_text(json.dumps(points))
    result.update(trigger_z=before[1],last_z=points[-1][1])
    print(result)
    if not (result['still_stopped'] and result['stopped_wall_s']<.05 and
            0<=result['clock_tail_s']<.05 and abs(before[1]-points[-1][1])<.1):
        raise SystemExit(1)
