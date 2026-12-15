"""Optional 1 Hz sampler. Self-test never contacts ROS. Not linked to any launcher."""
import argparse
import json
import os
from pathlib import Path
import re
import socket
import sys
import time

NS=10**9
HZ=os.sysconf('SC_CLK_TCK')
PAGE=os.sysconf('SC_PAGE_SIZE')
CPU=Path('/sys/devices/system/cpu')
PROC=Path('/proc')
SCOPE='disarmed_grid_only'


def require(ok,reason):
    if not ok:
        raise ValueError(reason)


def read(path):
    return path.read_text().strip()


def optional(dst,key,fn,missing):
    try:
        dst[key]=fn()
    except (OSError,IndexError,ValueError,KeyError,StopIteration) as e:
        dst[key]=None
        missing.append(key+':'+type(e).__name__)


def fields(path):
    return {r.split()[0].rstrip(':'):int(r.split()[1]) for r in read(path).splitlines()}


def task(path):
    # Strip PID and parenthesized comm (can contain spaces).
    f=read(path/'stat').rsplit(')',1)[1].split()
    return dict(start_ticks=int(f[19]),cpu_ticks=int(f[11])+int(f[12]),rss_bytes=int(f[21])*PAGE,
                threads=int(f[17]),majflt=int(f[9]))


def process(base):
    row=task(base)
    pid=int(base.name)
    miss=[]
    main=base/'task'/base.name
    row['pid']=pid
    optional(row,'main_cpu_ticks',lambda:task(main)['cpu_ticks'],miss)
    optional(row,'main_schedstat_ns',lambda:[int(x) for x in read(main/'schedstat').split()[:2]],miss)
    optional(row,'io',lambda:fields(base/'io'),miss)
    row['missing']=miss
    if task(base)['start_ticks']!=row['start_ticks']:
        raise ValueError('PID changed')
    return row


def cpu_cgroup():
    rows=[x.split(':',2) for x in read(PROC/'self/cgroup').splitlines()]
    for v,controllers,group in rows:
        if 'cpu' in controllers.split(','):
            return Path('/sys/fs/cgroup/cpu')/group.lstrip('/')/'cpu.stat'
    return Path('/sys/fs/cgroup')/next(r[2] for r in rows if r[0]=='0').lstrip('/')/'cpu.stat'


def averages():
    temps=[p/'temp' for p in Path('/sys/class/thermal').glob('thermal_zone*')
           if read(p/'type') in ('x86_pkg_temp','cpu-thermal','cpu_thermal')]
    return max(int(read(x)) for x in temps)/1000


def system(thermal):
    miss=[]
    row={}
    optional(row,'cpu_stat_ticks',lambda:list(map(int,read(PROC/'stat').splitlines()[0].split()[1:9])),miss)
    optional(row,'available_kb',lambda:int(read(PROC/'meminfo').split('MemAvailable:')[1].split()[0]),miss)
    for kind in ('cpu','io','memory'):
        optional(row,kind+'_psi_us',lambda:{x.split()[0]:int(x.split('total=')[1])
                 for x in read(PROC/'pressure'/kind).splitlines()},miss)
    optional(row,'cgroup_cpu',lambda:fields(cpu_cgroup()),miss)
    row['slow_fields_sampled']=thermal
    if not thermal:
        row['missing']=miss
        return row
    optional(row,'package_celsius',averages,miss)
    optional(row,'package_throttle_count_cpu0',lambda:int(read(CPU/'cpu0/thermal_throttle/package_throttle_count')),miss)
    optional(row,'package_throttle_ms_cpu0',lambda:int(read(CPU/'cpu0/thermal_throttle/package_throttle_total_time_ms')),miss)
    def clocks():
        values=[int(read(x)) for x in CPU.glob('cpufreq/policy*/scaling_cur_freq')]
        return dict(policy_count=len(values),min=min(values),mean=sum(values)/len(values),max=max(values))
    optional(row,'freq_khz',clocks,miss)
    row['missing']=miss
    return row


def scope(ws):
    # Fail before touching ROS on a host or on a non-private master.
    run=Path.cwd()
    require(re.fullmatch('/tmp/delivery-check[.][A-Za-z0-9]{8}',str(run)) and
            socket.if_nameindex()==[(1,'lo')] and os.environ.get('ROS_IP')=='127.0.0.1'
            and os.environ.get('ROS_MASTER_URI')=='http://127.0.0.1:11311','private loopback only')
    require(re.fullmatch('/tmp/lidardrone-catkin[.][A-Za-z0-9]{8}',str(ws)), 'workspace')
    ns=[os.readlink('/proc/self/ns/'+k) for k in ('net','pid')]
    require(read(run/'private.ns').splitlines()==ns and all(x not in read(run/'parent.ns') for x in ns),
            'wrong PID/net namespace')
    parent=(PROC/'1/cmdline').read_bytes().split(b'\0')
    compare=(len(parent)==10 and parent[2:4]==[b'--inside',os.fsencode(ws)]
             and parent[5:7]==[b'--stationary-45',b'--transport-compare']
             and re.fullmatch(rb'/tmp/gz-local-rebuild[.][A-Za-z0-9]+',parent[7])
             and parent[8] in (b'original',b'patched') and parent[9]==b'')
    require(b'--perf' in parent or compare,'no opt-in')
    require(any(p.endswith(b'/grid/preflight.sh') for p in parent) and b'--inside' in parent and
            (b'--disarmed-check' in parent or b'--stationary-45' in parent),'not a ground check')
    spec=json.loads(read(run/'spec.json'))
    require(spec['armed_allowed'] is False and spec['control_nodes']==[] and spec['serial'] is False
            and spec['flight_ready'] is False and spec['model']=='delivery_quad','invalid scope')
    graph=json.loads(read(run/'graph_before.json'))
    require(not any('/setpoint' in k or '/cmd/arming' in k for group in graph for k,_ in group),
            'control interfaces present')
    paths={'gzserver':'/usr/bin/gzserver','px4':'/home/xxx/PX4-Autopilot/build/px4_sitl_default/bin/px4',
           'mavros':'/home/xxx/.local/share/lidardrone/noetic-mavros/root/opt/ros/noetic/lib/mavros/mavros_node',
           'fast_lio':str(ws/'devel/lib/fast_lio/fastlio_mapping'),'rosbag':'/opt/ros/noetic/lib/rosbag/record'}
    return {name:str(Path(path).resolve(strict=True)) for name,path in paths.items()}


def sample(allow,fixture):
    targets={p:k for k,p in allow.items()}
    found={}
    missing=[]
    # A host self-test reads ONLY our own process, never a host process table.
    bases=[PROC/str(os.getpid())] if fixture else PROC.glob('[0-9]*')
    for base in bases:
        try:
            exe=os.readlink(base/'exe')
        except OSError:
            continue
        if exe not in targets: continue
        name=targets[exe]
        try:
            item=process(base)
            if os.readlink(base/'exe')!=exe: raise ValueError('executable changed')
            found.setdefault(name,[]).append(item)
        except (OSError,ValueError,IndexError) as e:
            missing.append(name+':'+type(e).__name__)
    for key in allow:
        if len(found.get(key,[]))!=1: missing.append(key+':absent_or_multiple')
    return found,missing


def observe(folder,seconds,allow,clock,fixture):
    folder.mkdir(mode=0o700,exist_ok=False)
    begin=time.monotonic_ns()
    end=begin+seconds*NS
    meta=dict(scope='self_test_not_ros' if fixture else SCOPE,exe_allowlist=allow,
              start_mono_ns=begin,deadline_mono_ns=end,wall_limit_s=seconds,
              every_s=1,thermal_frequency_every_s=5,clk_tck=HZ,page_size=PAGE,clock='synthetic' if fixture else 'rospy /clock cache',
              cpu_pct_unit='one logical CPU = 100%',flight_ready=False)
    (folder/'meta.json').write_text(json.dumps(meta,indent=2))
    next_due=next_slow=begin
    with (folder/'sample.jsonl').open('x',buffering=1) as f:
        while time.monotonic_ns()<end:
            if not fixture and Path('sample_end').exists(): break
            before=time.monotonic_ns()
            if before<next_due:
                time.sleep((min(next_due,end)-before)/NS)
                continue
            cpu=time.process_time_ns()
            sim=clock()
            ts=time.monotonic_ns()
            procs,lost=sample(allow,fixture)
            row=dict(mono_ns=ts,sim_ns=sim,wall_ns=time.time_ns(),clock_read_ns=ts-before,
                     system=system(ts>=next_slow),processes=procs,missing=lost,
                     sampler_cpu_ns=time.process_time_ns(),sweep_cpu_ns=time.process_time_ns()-cpu,
                     sweep_wall_ns=time.monotonic_ns()-before)
            if ts>=next_slow: next_slow=ts+5*NS
            f.write(json.dumps(row,separators=(',',':'))+'\n')
            # Never catch up with a burst after an overrun.
            next_due+=NS
            if next_due<time.monotonic_ns(): next_due=time.monotonic_ns()+NS


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    mode=parser.add_mutually_exclusive_group(required=True)
    mode.add_argument('--self-test',action='store_true')
    mode.add_argument('--observe',type=Path,metavar='WORKSPACE')
    parser.add_argument('--wall-s',type=int,default=4)
    args=parser.parse_args()
    require(2<=args.wall_s<=180,'wall limit outside 2..180')
    if args.self_test:
        import tempfile
        dest=Path(tempfile.mkdtemp(dir='/tmp',prefix='grid-watch-test.'))/'perf'
        print(dest,flush=True)
        epoch=time.monotonic_ns()
        observe(dest,min(args.wall_s,6),{'self':os.readlink('/proc/self/exe')},
                lambda:(time.monotonic_ns()-epoch)//2+NS,True)
    else:
        allow=scope(args.observe)
        import signal
        signal.alarm(args.wall_s+5)  # Covers init stalls as well as read stalls.
        import rospy
        # The private parent must additionally enforce a process-level wall timeout.
        rospy.init_node('passive_perf',disable_rosout=True,disable_signals=True)
        require(rospy.get_param('/use_sim_time') is True,'missing simulation clock')
        observe(Path('perf'),args.wall_s,allow,lambda:rospy.Time.now().to_nsec(),False)
