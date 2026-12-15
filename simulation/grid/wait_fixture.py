"""Read only the synthetic sibling process in our private test namespace."""
import collections
import json
import os
from pathlib import Path
import random
import socket
import statistics
import time


def require(ok,why):
    if not ok: raise SystemExit(why)


def classify(w):
    if 'poll' in w: return 'poll'
    if 'futex' in w: return 'futex'
    return 'unknown'


def observe(phase,fd,roles):
    rng=random.Random(137+phase)
    begin=time.monotonic()
    used=time.process_time()
    sweeps=[]
    counts={tid:collections.Counter() for tid in roles}
    while time.monotonic()-begin<3.05:
        t=time.monotonic()
        for tid,handle in fd.items():
            try: s=os.pread(handle,128,0).decode().strip()
            except OSError as e: s='error:'+str(e.errno)
            counts[tid][s]+=1
        sweeps.append(time.monotonic()-t)
        time.sleep(max(0,rng.uniform(.015,.025)-sweeps[-1]))
    cpu=time.process_time()-used
    wall=time.monotonic()-begin
    expected={'sim_rcv':'poll','sim_send':'futex','bench_poll':'poll','bench_cv':'futex',
              'bench_step':'poll' if phase==1 else 'futex'}
    stats={}
    for tid,name in roles.items():
        rec=stats.setdefault(name,collections.Counter())
        rec.update(counts[tid])
    rates={name:sum(cnt for w,cnt in rec.items() if classify(w)==expected[name])/sum(rec.values())
           for name,rec in stats.items()}
    return dict(phase=phase,wall_s=wall,cpu_s=cpu,one_core_pct=100*cpu/wall,
                sweeps=len(sweeps),sweep_median_ms=statistics.median(sweeps)*1e3,
                sweep_p95_ms=sorted(sweeps)[int(.95*len(sweeps))]*1e3,
                correct_rates=rates,channels=stats)


if __name__=='__main__':
    cwd=Path.cwd()
    require(cwd.parent==Path('/tmp') and cwd.name.startswith('grid-wchan.') and
            os.getppid()==1 and socket.if_nameindex()==[(1,'lo')] and
            os.readlink('/proc/self/ns/pid') not in Path('parent.ns').read_text() and
            os.readlink('/proc/self/ns/net') not in Path('parent.ns').read_text(),'scope')
    def wait(key):
        limit=time.monotonic()+5
        while not Path(key).is_file():
            require(time.monotonic()<limit,'deadline')
            time.sleep(.01)
    wait('ready')
    pid=int(Path('ready').read_text())
    base=Path('/proc')/str(pid)
    require((base/'exe').resolve()==cwd/'fixture' and (base/'cwd').resolve()==cwd and
            (base/'stat').read_text().split()[3]=='1','not our fixture')
    roles={int(t):k for t,k in (s.split() for s in Path('fixture.tsv').read_text().splitlines())}
    require(len(roles)==72,'fixture count')
    fd={}
    for tid,role in roles.items():
        d=base/'task'/str(tid)
        require((d/'comm').read_text().strip()==role,'label mismatch')
        fd[tid]=os.open(d/'wchan',os.O_RDONLY)
    rows=[]
    for phase in (1,2):
        wait('phase'+str(phase))
        time.sleep(.14)
        rows.append(observe(phase,fd,roles))
    for handle in fd.values(): os.close(handle)
    wait('count2')
    output=dict(scope='synthetic sibling only',cycles=[int(Path('count'+str(i)).read_text()) for i in range(3)],
                windows=rows)
    Path('wait.json').write_text(json.dumps(output,indent=2))
    print(json.dumps(output))
