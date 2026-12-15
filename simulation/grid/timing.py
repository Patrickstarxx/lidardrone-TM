"""Offline correlation of wall-stamped log lines, simulated-time bag and PX4 ULog."""
import json
from pathlib import Path
import re
import sys

import numpy as np
from pyulog import ULog
import rosbag


def series(path):
    return [(float(w),float(s),text) for w,s,text in re.findall(
        r'\[(\d{10}\.\d+), ([0-9.]+)\]: (.*)',path.read_text(errors='replace'))]


def span(values):
    return [float(min(values)),float(max(values))] if len(values) else None


def rtf(a,b):
    return round((b[1]-a[1])/(b[0]-a[0]),5)


def audit(folder):
    lines=series(folder/'mavros.log')
    bag=series(folder/'bag.log')[0]
    timeouts=[row for row in lines if 'HEARTBEAT timed out' in row[2]]
    jumps=[s for _,s,text in lines if 'Time jump detected' in text]
    ver=[row for row in lines if 'VER: command plugin service call failed' in row[2]]
    rosout=(folder/'log/latest/rosout.log').read_text()
    connects=[float(x) for x in re.findall(r'^(\d+\.\d+) INFO .*?CON: Got HEARTBEAT',rosout,re.M)]
    with rosbag.Bag(str(folder/'ground.bag')) as data:
        topics={'/clock':'clock','/delivery_sim/mavros/state':'state',
                '/delivery_sim/mavros/local_position/odom':'local',
                '/delivery_sim/mavros/vision_pose/pose':'bridge','/delivery_sim/lio/odom':'lio'}
        streams={key:[] for key in topics.values()}
        for name,m,t in data.read_messages(topics=list(topics)):
            k=topics[name]
            if k=='clock': streams[k].append(m.clock.to_nsec()*1e-9)
            elif k=='state': streams[k].append((round(t.to_sec(),6),m.connected))
            else: streams[k].append(t.to_sec())
    states=streams.pop('state')
    u=ULog(str(next((folder/'sitl/log').glob('*/*.ulg'))))
    tele=[d for d in u.data_list if d.name=='telemetry_status' and d.data['rx_message_count'][-1]>0]
    if len(tele)!=1: raise ValueError('ambiguous active telemetry instance')
    a=tele[0].data
    streams['ev_px4']=u.get_dataset('vehicle_visual_odometry').data['timestamp']*1e-6
    streams['ekf_px4']=u.get_dataset('estimator_status').data['timestamp']*1e-6
    good=[s for s,ok in states if ok]
    outages=[]
    for j,(start,ok) in enumerate(states):
        if ok or not j: continue
        recovered=next((s for s,ok in states[j+1:] if ok),None)
        record={'loss_s':start,'reconnect_s':recovered,
                'timeout_logged':any(abs(second-start)<.001 for _,second,_ in timeouts)}
        if recovered is not None:
            record['gap_sim_s']=round(recovered-start,6)
            record['inside']={}
            for k,tt in streams.items():
                t=np.asarray(tt)
                record['inside'][k]=int(((t>start)&(t<recovered)).sum())
        outages.append(record)
    output=dict(log_dropouts=len(u.dropouts),clock_span=span(streams['clock']),
                sim_positive_state_gap=span(np.diff(good)),positive_states=len(good),
                timeout_log_s=[x[1] for x in timeouts],rosout_reconnections=connects,
                after_bag_timeouts=[s for _,s,_ in timeouts if s>streams['clock'][-1]],
                sim_timesync_reset_s=jumps,bag_outages=outages,
                outage_intervals_with_samples={k:sum(r.get('inside',{}).get(k,0)>0 for r in outages) for k in streams},
                sim_max_gap_s={k:round(float(max(np.diff(t))),6) for k,t in streams.items()},
                active_telemetry_instance=tele[0].multi_id,
                telemetry_counters={k:int(np.max(a[k])) for k in ('rx_message_count','tx_message_count',
                    'rx_message_lost_count','rx_buffer_overruns','rx_parse_errors','rx_packet_drop_count','tx_buffer_overruns')},
                telemetry_rx_increases=bool(np.all(np.diff(a['rx_message_count'].astype(float))>0)),
                sampled_early=dict(from_sim=bag[1],to_sim=ver[6][1],rtf=rtf(bag,ver[6])),
                queue_warning_count=(folder/'.gazebo/server-11345/default.log').read_text().count('Queue limit reached'))
    if timeouts:
        output['last_early_to_first_timeout_rtf']=rtf(ver[6],timeouts[0])
        output['between_timeout_log_endpoints_rtf']=rtf(timeouts[0],timeouts[-1])
        output['wall_timeout_deltas_s']=np.diff([r[0] for r in timeouts]).round(4).tolist()
        output['observed_rtf_per_adjacent_timeout']=[rtf(x,y) for x,y in zip(timeouts,timeouts[1:])]
        # Independent pairs of wall/sim timestamps from retry logs, not a
        # measurement of actual heartbeat send/receive wall clocks.
        blocks=[]
        for start,end in zip(timeouts,timeouts[1:]):
            vals=[z for z in ver if start[0]<z[0]<end[0]]
            if not vals: continue
            blocks.append(dict(interval_s=[vals[0][1],vals[-1][1]],rtf=rtf(vals[0],vals[-1]),
                          wall_s_first_retry_to_next_timeout=round(end[0]-vals[0][0],5)))
        output['retry_log_anchor_blocks']=blocks
    return output


if __name__=='__main__':
    print(json.dumps({Path(p).name:audit(Path(p)) for p in sys.argv[1:]},indent=2,allow_nan=False))
