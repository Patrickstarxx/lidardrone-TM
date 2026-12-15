"""Summarize existing paired snapshots. No live process or network reads."""
import json
from pathlib import Path
from statistics import median
import sys

from perf_review import summarize,delta


def stats(xs):
    values=[v for v in xs if v is not None]
    if not values: return None
    return dict(n=len(values),lo=round(min(values),5),median=round(median(values),5),hi=round(max(values),5))


def reduce(folder):
    review=summarize(folder)
    meta=json.loads((folder/'meta.json').read_text())
    samples=[json.loads(x) for x in (folder/'sample.jsonl').read_text().splitlines()]
    keys=meta['exe_allowlist']
    out=dict(scope=review['scope'],samples=review['samples'],missing=review['missing'],
             below_deadline=review['below_deadline'],sweep_cpu_ms=stats(review['sweep_cpu_ms']),
             sweep_wall_ms=stats(review['sweep_wall_ms']),groups={})
    values=review['intervals']
    for i,d in enumerate(values):
        a,b=samples[i:i+2]
        cpu0,cpu1=[x['system']['cpu_stat_ticks'] for x in (a,b)]
        if cpu0 and cpu1 and sum(cpu1)>sum(cpu0):
            change=[y-x for x,y in zip(cpu0,cpu1)]
            d['busy_pct']=100*(1-(change[3]+change[4])/sum(change))
        for k,p in d['process'].items():
            p['threads']=b['processes'][k][0]['threads']
    for name,lo,hi in [('slow',0.,.1),('mid',.1,.5),('normal',.5,100.)]:
        ids=[i for i,d in enumerate(values) if not d['clock_uninitialized'] and d['rtf'] is not None and lo<=d['rtf']<hi]
        if not ids: continue
        rows=[values[i] for i in ids]
        s=out['groups'][name]=dict(n=len(ids),wall_s=sum(r['wall_s'] for r in rows),process={})
        s['sim_span_s']=stats(r['sim_s'] for r in rows)
        for key in ['rtf','sampler_one_core_pct','cpu_psi_some_pct','io_psi_some_pct',
                    'memory_psi_some_pct','throttled_periods','busy_pct']:
            s[key]=stats(r.get(key) for r in rows)
        for k in keys:
            procs=[r['process'][k] for r in rows if k in r['process']]
            if procs:
                s['process'][k]={field:stats(p[field] for p in procs) for field in procs[0]}
        slow=[samples[i+1]['system'] for i in ids if samples[i+1]['system']['slow_fields_sampled']]
        s['temperature_c']=stats(z['package_celsius'] for z in slow)
        s['mean_freq_khz']=stats(z['freq_khz']['mean'] for z in slow if z['freq_khz'])
    slow=review['thermal_samples']
    if len(slow)>=2:
        for k in ['package_throttle_count_cpu0','package_throttle_ms_cpu0']:
            out[k+'_delta']=delta(slow[0]['system'],slow[-1]['system'],k)
    out['sampler_mean_pct']=100*(samples[-1]['sampler_cpu_ns']-samples[0]['sampler_cpu_ns'])/(samples[-1]['mono_ns']-samples[0]['mono_ns'])
    return out


if __name__=='__main__':
    print(json.dumps(reduce(Path(sys.argv[1])),indent=2,allow_nan=False))
