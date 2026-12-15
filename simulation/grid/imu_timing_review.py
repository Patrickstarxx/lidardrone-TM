"""Review only the recorded timestamps from the disarmed Gazebo timing variant."""
import csv
import json
import statistics as stats
import sys

SECOND=10**9
MILLI=10**6

def review(path):
    records=[]
    with open(path,newline='') as f:
        for row in csv.DictReader(f):
            try:
                r={k:int(v) for k,v in row.items()}
            except (ValueError,TypeError):
                # A final unflushed record contributes no measurement.
                continue
            if not (r['tick_ns']<=r['lock_ns']<=r['ready_ns']<=r['poll_done_ns']):
                raise ValueError('timestamps not monotonic within update')
            if records and (r['tick_ns']<=records[-1]['tick_ns'] or r['sim_ns']<=records[-1]['sim_ns']):
                raise ValueError('update stream not strictly increasing')
            records.append(r)
    if len(records)<2:
        raise ValueError('insufficient updates')
    windows={}
    for a,b in zip(records,records[1:]):
        windows.setdefault(int(a['sim_ns']//(2*SECOND))*2,[]).append((a,b))
    out=[]
    for t,seq in windows.items():
        if len(seq)<50: continue
        wall=seq[-1][1]['tick_ns']-seq[0][0]['tick_ns']
        sim=seq[-1][1]['sim_ns']-seq[0][0]['sim_ns']
        wait=sum(a['ready_ns']-a['lock_ns'] for a,_ in seq)
        poll=sum(a['poll_done_ns']-a['ready_ns'] for a,_ in seq)
        w=[a for a,_ in seq if a['waits']>0]
        before_wake=[(a['ready_ns']-a['imu_finish_ns'])/MILLI for a in w
            if a['lock_ns']<=a['imu_finish_ns']<=a['ready_ns']]
        inside=[(a['imu_finish_ns']-a['imu_enter_ns'])/MILLI for a in w
            if a['lock_ns']<=a['imu_enter_ns']<=a['imu_finish_ns']<=a['ready_ns']]
        out.append(dict(start_sim_s=t,samples=len(seq),sim_s=sim/SECOND,wall_s=wall/SECOND,
            rtf=sim/wall,condition_wait_wall_share=wait/wall,
            poll_path_wall_share=poll/wall,condition_wait_updates=len(w),
            median_wait_ms=stats.median((a['ready_ns']-a['lock_ns'])/MILLI for a,_ in seq),
            callback_completed_inside_wait_n=len(before_wake),
            callback_finish_to_wake_ms_med=stats.median(before_wake) if before_wake else None,
            callback_enter_to_finish_ms_med=stats.median(inside) if inside else None,
            callback_enter_to_finish_samples=len(inside),
            imu_sequence_nonunit_steps=sum(b['imu_seq']-a['imu_seq']!=1 for a,b in seq)))
    return dict(scope='disarmed_gazebo_mavlink_timing',flight_ready=False,
                trace_rows=len(records),windows=out)

if __name__=='__main__':
    print(json.dumps(review(sys.argv[1]),indent=2))
