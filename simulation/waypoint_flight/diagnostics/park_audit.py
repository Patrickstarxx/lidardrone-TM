#!/usr/bin/env python3
"""Independent, offline checks of the park layout, logs and flight envelope. No ROS node."""
import argparse
from pathlib import Path
import json
import math
from xml.etree import ElementTree as ET

import numpy as np
import rosbag
from genpy import Time

from baro_audit import dump, write_csv


def xyz(p):
    return [p.x, p.y, p.z]


def sample(bag, sec):
    # ModelStates and LinkStates have no header. Find the closest logged receipts.
    messages = {}
    for topic, msg, t in bag.read_messages(topics=['/gazebo/model_states','/gazebo/link_states'],
                                            start_time=Time.from_sec(max(0, sec-.03)),
                                            end_time=Time.from_sec(sec+.03)):
        if topic not in messages or abs(t.to_sec()-sec) < abs(messages[topic][0]-sec):
            messages[topic] = (t.to_sec(), msg)
    return messages


def check(run, out):
    out.mkdir(exist_ok=True, parents=True)
    review = json.loads((run/'review.json').read_text())
    scene = json.loads((run/'scene.json').read_text())
    limits = json.loads((run/'clearance.json').read_text())
    world = ET.parse(run/'assembled.world').find('world')
    park = {inc.findtext('name'): list(map(float, inc.findtext('pose', '0 0 0').split()[:3]))
            for inc in world.findall('include')}
    if sorted(park) != sorted(scene['static_instances']) or len(park) != 98:
        raise ValueError('inconsistent park inventory')
    times = [('ready', review['ready']['sim_s'])]
    if 'mode' in review:
        times += [('offboard', review['mode']['entry_us']/1e6),
                  ('armed', review['mode']['armed_us']/1e6)]
    if review.get('takeoff_done_truth'):
        times.append(('takeoff', review['takeoff_done_truth'][0]))
    times += [('P'+str(a['index']), a['reached_s']) for a in review['arrivals']]
    rows = []
    captures = []
    with rosbag.Bag(str(run/'flight.bag'), 'r') as bag:
        counts = {k:bag.get_message_count([k]) for k in ('/gazebo/model_states','/gazebo/link_states','/clock')}
        for label, t in times:
            selection = sample(bag, t)
            if len(selection) < 2:
                captures.append(dict(label=label, event_s=t, present=list(selection)))
                continue
            stamp, states = selection['/gazebo/model_states']
            lt, links = selection['/gazebo/link_states']
            models = {k: xyz(p.position) for k, p in zip(states.name, states.pose)}
            matches = sorted(states.name) == sorted([*park, 'delivery_quad'])
            delta = max(math.dist(models[k], park[k]) for k in park if k in models)
            body = xyz(links.pose[links.name.index('delivery_quad::base_link')].position)
            lidar = xyz(links.pose[links.name.index('delivery_quad::lidar_mount')].position)
            rows.append([label,t,stamp,*models['delivery_quad'],lt,*body,*lidar,math.dist(body,lidar),delta])
            captures.append(dict(label=label, event_s=t, model_s=stamp, link_s=lt,
                                 matches_inventory=matches, static_position_max_difference_m=delta,
                                 body_to_lidar_m=math.dist(body,lidar), world_body_m=body))
    write_csv(out/'park-samples.csv',
              'event event_s model_s model_x model_y model_z link_s body_x body_y body_z '
              'lidar_x lidar_y lidar_z body_to_lidar_m static_position_max_difference_m', rows)
    truth = np.loadtxt(str(run/'gazebo.csv'), delimiter=',', skiprows=1)
    result = dict(run=run.name, counts=counts, events=captures, pad_m=limits['checked_pad_m'],
                  review_result=review['result'], review_stage=review['stage'])
    if review.get('takeoff_done_truth'):
        start = next(t for t, text, _ in review['controller_log'] if text == 'TAKEOFF DONE!')
        end = review['mode']['endpoint_us']/1e6
        seg = truth[(truth[:,0]>=start) & (truth[:,0]<=end)]
        if len(seg):
            lo, hi = seg[:,1:4].min(0), seg[:,1:4].max(0)
            r = max(item['radius_upper_m'] for item in limits['body'].values())
            left, right, bottom, top, height = limits['checked_pad_m']
            result['after_takeoff'] = dict(from_s=start, through_s=end, samples=len(seg),
                minimum_xyz_m=lo, maximum_xyz_m=hi, radius_bound_m=r,
                remaining_side_m=min(lo[0]-left, right-hi[0], lo[1]-bottom, top-hi[1])-r,
                remaining_floor_m=lo[2]-r, remaining_above_m=height-hi[2]-r)
    dump(out/'park-audit.json', result)
    print(run.name, counts, 'sampled', len(rows), 'events', len(times))
    if 'after_takeoff' in result:
        print(result['after_takeoff'])


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('out', type=Path)
    args = parser.parse_args()
    check(args.run, args.out)
