"""One private empty world, two pause/run pairs. Only the owned child is observed."""
import csv
import json
import os
from pathlib import Path
import socket
import subprocess
import time


def need(ok,reason):
    if not ok: raise RuntimeError(reason)


def proc(pid):
    root=Path('/proc')/str(pid)
    need((root/'exe').resolve()==Path('/usr/bin/gzserver').resolve() and
         (root/'cwd').resolve()==Path.cwd() and (root/'stat').read_text().split()[3]==str(os.getpid()),'identity')
    rows=[]
    for task in (root/'task').iterdir():
        try:
            cols=(task/'stat').read_text().rsplit(')',1)[1].split()
            rows.append([int(task.name),(task/'comm').read_text().strip(),int(cols[19]),
                         (task/'wchan').read_text().strip(),cols[0],
                         int((task/'schedstat').read_text().split()[0])])
        except (FileNotFoundError,ProcessLookupError):
            pass
    return rows


def main():
    need(os.getppid()==1 and Path.cwd().parent==Path('/tmp') and Path.cwd().name.startswith('grid-empty.')
         and socket.if_nameindex()==[(1,'lo')] and
         os.environ['GAZEBO_MASTER_URI']=='http://127.0.0.1:11345' and
         all(os.readlink('/proc/self/ns/'+x) not in Path('parent.ns').read_text() for x in ['net','pid']),
         'not private')
    stages=[]
    with open('server.log','w') as log,open('threads.jsonl','w') as stream:
        server=subprocess.Popen(['/usr/bin/gzserver','-u','--verbose','empty.world'],stdout=log,stderr=log)
        try:
            limit=time.monotonic()+4
            while not Path('updates.csv').exists():
                need(server.poll() is None and time.monotonic()<limit,'startup')
                time.sleep(.03)
            for phase in ['pause1','run1','pause2','run2']:
                if phase!='pause1':
                    subprocess.run(['gz','world','-w','thread_check','-p','1' if phase=='pause2' else '0'],
                                   check=True,timeout=2)
                time.sleep(.18)
                start=time.monotonic_ns()
                while time.monotonic_ns()-start<1800000000:
                    t=time.monotonic_ns()
                    stream.write(json.dumps([phase,t,proc(server.pid)])+'\n')
                    time.sleep(.021)
                stages.append([phase,start,time.monotonic_ns()])
        finally:
            if server.poll() is None: server.terminate()
            server.wait(timeout=2)
    ticks=list(csv.DictReader(open('updates.csv')))
    ids={int(r['tid']) for r in ticks}
    need(len(ids)==1 and all(int(r['pid'])==server.pid for r in ticks),'no unique ID')
    worker=next(iter(ids))
    samples=list(map(json.loads,Path('threads.jsonl').read_text().splitlines()))
    out=dict(pid=server.pid,exit=server.returncode,update_tid=worker,phases=[])
    for phase,start,end in stages:
        selected=[r for r in ticks if start<=int(r['mono_ns'])<end]
        signal=[row for p,t,rows in samples if p==phase for row in rows if row[0]==worker]
        need(bool(signal),'no update thread during '+phase)
        names={s[1] for s in signal}
        others={row[0] for p,t,rows in samples if p==phase for row in rows if row[1] in names and row[0]!=worker}
        out['phases'].append(dict(name=phase,marks=len(selected),samples=len(signal),
            sim_s_range=[int(selected[i]['sim_ns'])/1e9 for i in [0,-1]] if selected else [],
            comm=sorted(names),other_tids_with_matching_comm=len(others),
            cpu_ms=(signal[-1][5]-signal[0][5])/1e6,
            wchan={k:sum(x[3]==k for x in signal) for k in set(x[3] for x in signal)}))
    Path('result.json').write_text(json.dumps(out,indent=2))
    print(json.dumps(out))
    need(all((p['marks']==0) if 'pause' in p['name'] else p['marks']>5 for p in out['phases']),'phase')


if __name__=='__main__': main()
