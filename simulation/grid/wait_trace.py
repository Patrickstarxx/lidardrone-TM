"""Opt-in read-only wait sampling in the preflight process namespace."""
import csv
import json
import os
from pathlib import Path
import random
import socket
import sys
import time
from collections import Counter

import rospy

NS = 10**9

def need(ok, message):
    if not ok:
        raise RuntimeError(message)

def identity(pid, program):
    proc = Path('/proc') / str(pid)
    actual = (proc/'exe').resolve()
    permitted = actual == Path('/usr/bin/gzserver').resolve() if program == 'gzserver' else (
        actual.name == 'px4' and actual.parts[-4:] == ('build','px4_sitl_default','bin','px4'))
    need(pid > 1 and permitted and
         (proc/'stat').read_text().rsplit(')', 1)[1].split()[1] == '1' and
         (proc/'cwd').resolve() == (Path.cwd() / ('sitl' if program == 'px4' else '.')),
         'unexpected process identity')
    return proc

def markers(gpid):
    try:
        with Path('updates.csv').open() as f:
            rs = [r for r in csv.DictReader(f) if None not in r.values()]
        need(all(int(r['pid']) == gpid for r in rs),'marker PID mismatch')
        ids = {int(r['tid']) for r in rs}
        need(len(ids) <= 1, 'multiple Gazebo update threads')
        return ids
    except FileNotFoundError:
        return set()

def state(path):
    try:
        w = (path/'wchan').read_text().strip()
        if w == '0' and (path/'stat').read_text().rsplit(')',1)[1].split()[0] == 'R':
            return 'running'
        return w or 'missing'
    except (FileNotFoundError, PermissionError):
        return 'missing'

def main():
    need(len(sys.argv)==3, 'usage: wait_trace.py gz_pid px4_pid')
    need(os.getppid()==1 and Path.cwd().parent==Path('/tmp') and
         Path.cwd().name.startswith('delivery-check.') and socket.if_nameindex()==[(1,'lo')] and
         all(os.readlink('/proc/self/ns/'+x) not in Path('parent.ns').read_text() for x in ('net','pid')),
         'private preflight namespace required')
    gz, px = map(int,sys.argv[1:])
    g, p = identity(gz,'gzserver'),identity(px,'px4')
    ids = markers(gz)
    need(len(ids)==1,'no trusted update marker')
    tid=ids.pop()
    update=g/'task'/str(tid)
    need(update.is_dir(), 'update thread no longer present')
    rospy.init_node('wait_channel_observer',anonymous=True)
    rng=random.Random(42)
    groups=[]
    origin=time.monotonic_ns()
    for i in range(10):
        threads={}
        for q in (p/'task').iterdir():
            try:
                name=(q/'comm').read_text().strip()
                if name in ('sim_send','sim_rcv'):
                    need(name not in threads,'duplicate PX4 role')
                    threads[name]=q
            except FileNotFoundError:
                continue
        begin=time.monotonic_ns()
        cpu=time.process_time_ns()
        sim=rospy.Time.now().to_nsec()
        samples={n:Counter() for n in ('gazebo_update','sim_send','sim_rcv')}
        costs=[]
        while time.monotonic_ns()-begin < int(3.25*NS):
            start=time.monotonic_ns()
            samples['gazebo_update'][state(update)] += 1
            for n in ('sim_send','sim_rcv'):
                samples[n][state(threads[n]) if n in threads else 'missing']+=1
            costs.append(time.monotonic_ns()-start)
            time.sleep(rng.uniform(.015,.025))
        finish=time.monotonic_ns()
        wall=(finish-begin)/NS
        end_sim=rospy.Time.now().to_nsec()
        p95=sorted(costs)[int(.95*(len(costs)-1))]/1e6
        row=dict(window=i, start_wall_s=(begin-origin)/NS, duration_wall_s=wall,
                 start_sim_s=sim/NS,end_sim_s=end_sim/NS,rtf=(end_sim-sim)/NS/wall,
                 count=len(costs), cpu_one_core_pct=(time.process_time_ns()-cpu)/NS/wall*100,
                 p95_sample_ms=p95, channels=samples)
        q=samples['gazebo_update']
        coverage=1-(q['missing']+q['0'])/len(costs)
        row.update(update_coverage=coverage,valid_slow=(0<row['rtf']<=.1 and
                wall>=3 and len(costs)>=100 and coverage>=.95 and p95<2 and row['cpu_one_core_pct']<5))
        groups.append(row)
        Path('wait_trace.json').write_text(json.dumps(dict(gz_pid=gz,update_tid=tid,
             px4_pid=px,windows=groups,note='Wait channels do not identify lockstep call sites.'),indent=2))
    need(markers(gz)=={tid}, 'update marker changed')

if __name__=='__main__':
    main()
