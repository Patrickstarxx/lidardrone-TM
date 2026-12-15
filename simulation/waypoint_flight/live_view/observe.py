#!/usr/bin/env python3
"""Observe this run's gzclient only. No ROS, PX4 or Gazebo publishing APIs."""
import csv
import hashlib
import json
import os
from pathlib import Path
import socket
import subprocess
import sys
import time

HERE = Path.cwd()
LIVE = HERE / 'live'
CLIENT = int(os.environ['CLIENT_PID'])
SERVER = int(os.environ['GZ_PID'])
ACTION = sys.argv[1]

def check(value, reason):
    if not value:
        raise RuntimeError(reason)

def record(path, data):
    tmp = path.with_suffix('.tmp')
    tmp.write_text(json.dumps(data, indent=2, allow_nan=False)+'\n')
    tmp.replace(path)

def identity():
    private = (HERE/'private.ns').read_text().splitlines()
    check(set(private).isdisjoint((HERE/'parent.ns').read_text().splitlines()), 'not private')
    check(socket.if_nameindex()==[(1,'lo')], 'not loopback only')
    check(os.environ['GAZEBO_MASTER_URI']=='http://127.0.0.1:11345', 'wrong master')
    check(not any(Path('/dev').glob('tty?*')) and not Path('/dev/bus').exists(), 'device exposure')
    info = dict(master=os.environ['GAZEBO_MASTER_URI'], namespaces=private, display=os.environ['DISPLAY'],
                run=HERE.name, action=ACTION)
    for pid, exe in [(SERVER,'gzserver'),(CLIENT,'gzclient')]:
        proc=Path('/proc',str(pid))
        argv=(proc/'cmdline').read_bytes().rstrip(b'\0').decode().split('\0')
        ns=[os.readlink(proc/'ns'/name) for name in ('net','pid','mnt','user')]
        check((proc/'exe').resolve()==Path('/usr/bin',exe).resolve() and ns==private and
              (proc/'cwd').resolve()==HERE and (proc/'stat').read_text().split()[3]=='1',exe+' identity')
        check(str(HERE/'transport/libgazebo_transport.so.11') in (proc/'maps').read_text(),exe+' transport')
        check(str(HERE/('assembled.world' if exe=='gzserver' else 'live/park_view.so')) in argv,
              exe+' arguments')
        info[exe]=dict(pid=pid,argv=argv)
    # Confirm the local master socket belongs to this server. A moving scene in the
    # same private namespace and a GUI trace attest the client subscription.
    sockets=subprocess.check_output(['ss','-antp'],text=True,timeout=4)
    check(any(':11345 ' in l and 'LISTEN' in l and 'pid='+str(SERVER)+',' in l
              for l in sockets.splitlines()),'wrong server')
    check(any('ESTAB' in l and '127.0.0.1:' in l and 'pid='+str(CLIENT)+',' in l
              for l in sockets.splitlines()),'client does not have a loopback connection')
    return info,sockets

def latest():
    path=LIVE/'frames.csv'
    if not path.exists():
        return None
    lines=path.read_bytes().split(b'\n')
    if len(lines)<3:
        return None
    return next(csv.DictReader([lines[0].decode(),lines[-2].decode()]))

def capture(name, trigger=None):
    info,sockets=identity()
    before=latest()
    check(before['world']=='industrial_park' and before['visual'] in
          ('delivery_quad','delivery_quad::base_link') and int(before['client_pid'])==CLIENT,
          'camera does not belong to this client and scene')
    check(abs(time.time()-int(before['wall_ms'])/1000)<3, 'stale camera')
    window=before['window']
    (LIVE/(name+'-sockets.log')).write_text(sockets)
    tmp=LIVE/(name+'.part.png')
    now=time.time()
    result=subprocess.check_output([str(LIVE/'window'),window,str(CLIENT),str(tmp)],
                                   text=True,timeout=10)
    png=tmp.read_bytes()
    check(png.startswith(b'\x89PNG\r\n\x1a\n'), 'invalid PNG')
    info.update(wall_start_s=now,wall_end_s=time.time(),scene_before=before,scene_after=latest(),
                trigger=trigger,bytes=len(png),sha256=hashlib.sha256(png).hexdigest(),
                capture=result.strip())
    tmp.replace(LIVE/(name+'.png'))
    record(LIVE/(name+'.json'),info)
    print(name, result.strip(),info['sha256'],flush=True)

def main():
    check(ACTION in ('--check','--script-start'), 'action')
    end=time.monotonic()+55
    first=None
    while time.monotonic()<end:
        os.kill(CLIENT,0)
        frame=latest()
        if frame:
            t=float(frame['scene_s'])
            if first is None:
                first=t
            if int(frame['frame'])>=16 and t>first:
                capture('preview')
                break
        time.sleep(.15)
    else:
        raise RuntimeError('no active rendered delivery_quad in this client')
    if ACTION=='--check':
        return
    # The original controller signals takeoff. No pose threshold, mode request or setpoint.
    armed=False
    offboard=False
    log=HERE/'gate.log'
    while not log.is_file():
        time.sleep(.1)
    with log.open() as f:
        while not (HERE/'gate-exit.log').exists():
            line=f.readline()
            if not line:
                time.sleep(.06)
                continue
            if not line.startswith('{'):
                continue
            evt=json.loads(line)
            if evt['event']=='offboard_confirmed':
                offboard=True
            if evt['event']=='armed_confirmed':
                armed=True
            if evt['event']=='controller' and evt.get('text')=='TAKEOFF DONE!':
                check(armed and offboard, 'missing confirmation')
                wait=time.monotonic()+6
                while time.monotonic()<wait and float(latest()['scene_s'])<evt['stamp_s']:
                    time.sleep(.05)
                time.sleep(.25)
                capture('airborne',evt)
                return
    print('no controller takeoff event',flush=True)

if __name__=='__main__':
    main()
