"""Compare recorded timestamps for the same disarmed simulated IMU sample."""
import csv
import json
from pathlib import Path
import statistics as stats
import sys

NS=10**9
MS=10**6

def rows(path):
    with path.open(newline='') as f:
        for row in csv.DictReader(f):
            try:
                v={k:int(x) for k,x in row.items()}
            except (ValueError,TypeError):
                continue
            yield v

def stats_ms(samples):
    if not samples:
        return None
    s=sorted(x/MS for x in samples)
    return dict(n=len(s),median=stats.median(s),p95=s[int(.95*(len(s)-1))],max=s[-1])

def review(d):
    src={}
    for x in rows(d/'imu_publish.csv'):
        if x['imu_seq'] in src or not x['entry_ns']<=x['publish_begin_ns']<=x['publish_end_ns']:
            raise ValueError('bad producer evidence')
        src[x['imu_seq']]=x
    rs=list(rows(d/'imu_timing.csv'))
    v=[(x,src[x['imu_seq']]) for x in rs if x['imu_seq'] in src
         and x['imu_finish_ns']>0 and x['imu_enter_ns']>0]
    def section(items):
        n=len(items)
        return dict(n=n, producer_computation_ms=stats_ms([p['publish_begin_ns']-p['entry_ns'] for x,p in items]),
           publish_call_ms=stats_ms([p['publish_end_ns']-p['publish_begin_ns'] for x,p in items]),
           submit_to_callback_ms=stats_ms([x['imu_enter_ns']-p['publish_begin_ns'] for x,p in items]),
           publish_return_to_callback_ms=stats_ms([x['imu_enter_ns']-p['publish_end_ns'] for x,p in items]),
           callback_ms=stats_ms([x['imu_finish_ns']-x['imu_enter_ns'] for x,p in items]),
           submit_to_wait_start_ms=stats_ms([x['lock_ns']-p['publish_begin_ns'] for x,p in items]),
           wait_ms=stats_ms([x['ready_ns']-x['lock_ns'] for x,p in items]),
           wake_after_callback_ms=stats_ms([x['ready_ns']-x['imu_finish_ns'] for x,p in items]),
           published_prior_to_wait=sum(p['publish_begin_ns']<=x['lock_ns'] for x,p in items),
           callback_returned_during_wait=sum(x['lock_ns']<=x['imu_finish_ns']<=x['ready_ns'] for x,p in items),
           publish_returned_before_rx_callback=sum(p['publish_end_ns']<=x['imu_enter_ns'] for x,p in items))
    slow=[(x,p) for x,p in v if x['ready_ns']-x['lock_ns']>=10*MS]
    slow_pre=[(x,p) for x,p in slow if p['publish_end_ns']<=x['lock_ns'] and
               x['lock_ns']<=x['imu_enter_ns']<=x['imu_finish_ns']<=x['ready_ns']]
    fast=[(x,p) for x,p in v if x['waits']==0]
    return dict(produced=len(src),update_rows=len(rs),paired=len(v),
                fast_no_wait=section(fast),long_wait=section(slow),
                long_wait_published_already_and_rx_in_wait=section(slow_pre),
                monotonic_note='one host; match message sequence, not nearest wall stamp; callback measures earliest entry into typed Gazebo callback, not socket arrival')
if __name__=='__main__':
 print(json.dumps(review(Path(sys.argv[1])),indent=2))
