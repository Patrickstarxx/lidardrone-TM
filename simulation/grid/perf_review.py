"""Pure offline reduction: no simulation launch and no inferred historical CPU data."""
import argparse
from collections import Counter
import json
from pathlib import Path


def read(path):
    return json.loads(path.read_text())


def delta(left,right,*keys):
    try:
        for key in keys:
            left,right=left[key],right[key]
        return right-left if right>=left else None
    except (KeyError,TypeError,IndexError):
        return None


def rate(x,dt,factor=1):
    return None if x is None else round(x*factor/dt,6)


def interval(a,b,hz):
    dt=(b['mono_ns']-a['mono_ns'])*1e-9
    if dt<=0:
        raise ValueError('nonpositive monotonic interval')
    ds=delta(a,b,'sim_ns')
    d=dict(wall_s=dt,sim_s=b['sim_ns']*1e-9,rtf=rate(ds,dt,1e-9),
           clock_reversed=ds is None,clock_uninitialized=a['sim_ns']==0,
           sampler_one_core_pct=rate(delta(a,b,'sampler_cpu_ns'),dt,1e-7),
           process={},missing=[])
    x,y=a['system'],b['system']
    for k in ('cpu','io','memory'):
        d[k+'_psi_some_pct']=rate(delta(x,y,k+'_psi_us','some'),dt,.0001)
    d['throttled_periods']=delta(x,y,'cgroup_cpu','nr_throttled')
    # Do not mix counters across restarts, PID reuse or ambiguous instances.
    for key in set(a['processes'])|set(b['processes']):
        aa=a['processes'].get(key,[])
        bb=b['processes'].get(key,[])
        if len(aa)!=1 or len(bb)!=1 or any(aa[0][k]!=bb[0][k] for k in ['pid','start_ticks']):
            d['missing'].append(key+':noncontinuous')
            continue
        i,j=aa[0],bb[0]
        d['process'][key]=dict(cpu_pct=rate(delta(i,j,'cpu_ticks'),dt,100/hz),
            main_pct=rate(delta(i,j,'main_cpu_ticks'),dt,100/hz),
            main_wait_ms_s=rate(delta(i,j,'main_schedstat_ns',1),dt,1e-6),
            rss_mib=round(j['rss_bytes']/1048576,2),
            read_bytes_s=rate(delta(i,j,'io','read_bytes'),dt),
            write_bytes_s=rate(delta(i,j,'io','write_bytes'),dt),
            major_faults=delta(i,j,'majflt'))
    return d


def summarize(folder):
    m=read(folder/'meta.json')
    data=[json.loads(s) for s in (folder/'sample.jsonl').read_text().splitlines()]
    if len(data)<2: raise ValueError('insufficient evidence')
    miss=Counter()
    for a in data:
        miss.update(a['missing']+a['system']['missing'])
        for k,items in a['processes'].items():
            for x in items: miss.update(k+':'+s for s in x['missing'])
    intervals=[interval(a,b,m['clk_tck']) for a,b in zip(data,data[1:])]
    return dict(scope=m['scope'],samples=len(data),missing=dict(miss),intervals=intervals,
                below_deadline=all(d['mono_ns']<m['deadline_mono_ns'] for d in data),
                sweep_cpu_ms=[round(d['sweep_cpu_ns']/1e6,3) for d in data],
                sweep_wall_ms=[round(d['sweep_wall_ns']/1e6,3) for d in data],
                thermal_samples=[dict(mono_ns=d['mono_ns'],system=d['system']) for d in data
                                 if d['system']['slow_fields_sampled']],
                flight_ready=False)


def history(path):
    report={}
    for k,row in read(path).items():
        rtf=row.get('observed_rtf_per_adjacent_timeout',[])
        report[k]=dict(early_rtf=row['sampled_early']['rtf'],
                       late_rtf=row.get('between_timeout_log_endpoints_rtf'),
                       below_point_one_intervals=sum(x<.1 for x in rtf),
                       timeout_count=len(row['timeout_log_s']),bag_outages=len(row['bag_outages']),
                       host_resources=None,attribution='not measured')
    return report


if __name__=='__main__':
    p=argparse.ArgumentParser()
    g=p.add_mutually_exclusive_group(required=True)
    g.add_argument('--history',type=Path)
    g.add_argument('--samples',type=Path)
    args=p.parse_args()
    print(json.dumps(history(args.history) if args.history else summarize(args.samples),
                     indent=2,allow_nan=False))
