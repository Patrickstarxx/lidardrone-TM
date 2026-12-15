#!/usr/bin/env python3
"""Describe measured MID-360 returns near P5. The archived scene's 3 cm bin is diagnostic only."""
from argparse import ArgumentParser
from pathlib import Path
import json
import struct

import numpy as np
import rosbag
from genpy import Time
from audit_timed import TIMED, timed_points
from baro_audit import LIO, dump
from park_compare import save


LINK = '/gazebo/link_states'


def sample(run, out):
    out.mkdir(exist_ok=True, parents=True)
    review = json.loads((run/'review.json').read_text())
    if len(review['arrivals']) < 5:
        raise ValueError('no original P5 arrival')
    hit = review['arrivals'][4]['reached_s']
    scans, odom, mount = [], [], []
    sig = None
    # The transforms use simulation-time receipts for the headerless LinkStates.
    with rosbag.Bag(str(run/'flight.bag')) as bag:
        for topic, raw, receipt in bag.read_messages(topics=[LINK,TIMED,LIO],raw=True,
                start_time=Time.from_sec(hit-2.),end_time=Time.from_sec(hit+.1)):
            data, t = raw[1], receipt.to_sec()
            if topic==LINK:
                if sig is None:
                    names=raw[-1]().deserialize(data).name
                    pos=8+sum(4+len(k.encode()) for k in names)
                    sig=data[:pos]
                    offset=pos+56*names.index('delivery_quad::lidar_mount')
                if not data.startswith(sig):
                    raise ValueError('link inventory changed')
                mount.append([t,*struct.unpack_from('<7d',data,offset)])
            elif topic==TIMED and t<=hit:
                msg=raw[-1]().deserialize(data)
                scans.append((msg.header.stamp.to_sec(), t, timed_points(msg)))
            elif topic==LIO and t<=hit:
                msg=raw[-1]().deserialize(data)
                odom.append((msg.header.stamp.to_sec(),t,msg.pose.pose.position.z))
    if not odom or not scans or not mount:
        raise ValueError('missing source for P5 comparison')
    logged=np.asarray(mount)
    rows=[]
    for stamp, receipt, cloud in scans:
        offsets=np.unique(cloud['dt'])
        if len(offsets)!=2:
            raise ValueError('expected the two original exposures')
        end=stamp+float(offsets[-1])
        if not hit-1. <= end <= hit:
            continue
        heights=[]
        for delay in offsets:
            t=stamp+float(delay)
            pose=np.array([np.interp(t,logged[:,0],logged[:,j]) for j in range(1,8)])
            x,y,z,w=pose[3:]/np.linalg.norm(pose[3:])
            vertical=np.array([2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)])
            heights.extend(cloud['xyz'][cloud['dt']==delay] @ vertical + pose[2])
        h=np.asarray(heights)
        rows.append(dict(start_s=stamp,end_s=end,receipt_s=receipt,points=h.size,min_world_z_m=h.min(),
                         max_world_z_m=h.max(),within_3cm_ground=int(np.sum(abs(h)<=.03))))
    if not rows:
        raise ValueError('no recent measurements')
    last=min(rows, key=lambda x:abs(x['end_s']-odom[-1][0]))
    result=dict(run=run.name, hit_s=hit, last_odom_stamp_s=odom[-1][0], last_odom_received_s=odom[-1][1],
                last_odom_z_m=odom[-1][2], closest_scan=last, stamp_delta_s=last['end_s']-odom[-1][0],
                frames=len(rows), total_points=sum(r['points'] for r in rows),
                points_in_previous_ground_bin=sum(r['within_3cm_ground'] for r in rows),
                frames_with_points_in_bin=sum(r['within_3cm_ground']>0 for r in rows))
    save(out/'p5-returns.csv',rows)
    dump(out/'p5-returns.json',result)
    print(run.name,'frames',result['frames'],'near ground', result['points_in_previous_ground_bin'],
          'of',result['total_points'],'closest',last['within_3cm_ground'],'of',last['points'],
          'offset',result['stamp_delta_s'])


if __name__=='__main__':
    p=ArgumentParser(description=__doc__)
    p.add_argument('run',type=Path)
    p.add_argument('out',type=Path)
    args=p.parse_args()
    sample(args.run,args.out)
