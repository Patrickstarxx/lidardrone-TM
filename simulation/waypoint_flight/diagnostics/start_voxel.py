"""Read EGO's own published inflated voxels. No ROS graph or publishers."""
import argparse
from collections import Counter
import csv
import json
from pathlib import Path
from xml.etree import ElementTree as ET
import numpy as np
import rosbag
import yaml

NS = '/delivery_sim/'
ODOM = NS + 'lio/odom'
MAP = NS + 'ego/grid_map/occupancy_inflate'
SPLINE = NS + 'ego/planning/bspline'
EGO = NS + 'ego'


def point(p):
    return np.array([p.x, p.y, p.z])


def xyz_data(msg):
    if (msg.is_bigendian or msg.height != 1 or msg.row_step != len(msg.data)
            or msg.row_step != msg.point_step*msg.width
            or [(f.name, f.offset, f.datatype) for f in msg.fields[:3]] !=
            [('x', 0, 7), ('y', 4, 7), ('z', 8, 7)]):
        raise ValueError('unexpected inflated-map PointCloud2 schema')
    return np.ndarray((msg.width, 3), '<f4', msg.data, strides=(msg.point_step, 4))


def initial_position(spline):
    # The original trajectory server evaluates a uniform cubic B-spline.
    intervals = np.diff(spline.knots)
    if spline.order != 3 or len(spline.pos_pts) < 4 or not np.allclose(intervals[:6], intervals[0]):
        raise ValueError('unsupported B-spline input')
    a, b, c = map(point, spline.pos_pts[:3])
    return (a+4*b+c)/6.


class Grid:
    def __init__(self, cfg):
        self.size = np.array([cfg['map_size_'+k] for k in 'xyz'])
        self.origin = np.array([-self.size[0]/2, -self.size[1]/2, cfg['ground_height']])
        self.inv = 1./cfg['resolution']
        self.top = cfg['visualization_truncate_height']
        self.frame = cfg['frame_id']

    def index(self, pos):
        return np.floor((pos-self.origin)*self.inv).astype(np.int32)

    def classify(self, ix, pos):
        if pos is None:
            return 'no_pose'
        # grid_map.h: GridMap::isInMap, posToIndex and getInflateOccupancy.
        if np.any(pos < self.origin+1e-4) or np.any(pos > self.origin+self.size-1e-4):
            return 'outside_map'
        cell = self.index(pos)
        if (cell[2]+.5)/self.inv+self.origin[2] > self.top:
            return 'above_display'
        return 'occupied' if np.any(np.all(ix == cell, axis=1)) else 'clear'


def audit(run, out):
    run = run.resolve()
    out.mkdir(exist_ok=True, parents=True)
    review = json.loads((run/'review.json').read_text())
    launch = ET.parse(run/'planner.launch')
    planner = launch.find(".//node[@type='ego_planner_node']")
    cfg = yaml.safe_load(planner.findtext('rosparam'))['grid_map']
    grid = Grid(cfg)
    remaps = {k.get('from'): k.get('to') for k in planner.findall('remap')}
    graphs = {}
    for p in sorted(run.glob('graph-*.json')):
        g = json.loads(p.read_text())
        pubs, subs = g['publishers'], g['subscribers']
        graphs[p.stem] = (pubs.get(NS+'lio/cloud') == ['/sensor_lio'] and
                            EGO in subs.get(NS+'lio/cloud', []) and EGO in subs.get(ODOM, [])
                            and pubs.get(MAP) == [EGO]
                            and all('/planner_self_filter' not in nodes
                                    for d in (pubs, subs, g['services']) for nodes in d.values())
                            and not pubs.get(NS+'planner/cloud') and not subs.get(NS+'planner/cloud'))
    scene = json.loads((run/'scene.json').read_text())
    if scene.get('name') == 'industrial_park':
        clearance = json.loads((run/'clearance.json').read_text())
        nominal = np.array(clearance['nominal_takeoff_and_goals_m'][0])
    else:
        nominal = np.array(scene['start_xyz_m'])
    first_goal = review['dispatches'][0][0] if review['dispatches'] else None
    reference = first_goal if first_goal is not None else (review['ready'] or {}).get('sim_s')
    if reference is None:
        raise ValueError('no ready or first goal in this recording')
    notes, rows = [], []
    first = first_t = spline_stamp = None
    odom = None
    odom_time = None
    dropped_empty = 0
    with rosbag.Bag(str(run/'flight.bag')) as bag:
        for _, m, t in bag.read_messages(topics=[SPLINE]):
            first, first_t, spline_stamp = initial_position(m), t.to_sec(), m.start_time.to_sec()
            break
        filter_messages = bag.get_message_count(topic_filters=[NS+'planner/cloud'])
        for topic, m, t, header in bag.read_messages(topics=[ODOM, MAP, '/rosout'], return_connection_header=True):
            sec = t.to_sec()
            caller = header['callerid']
            if isinstance(caller, bytes):
                caller = caller.decode()
            if topic == ODOM:
                if caller != '/sensor_lio':
                    raise ValueError('unexpected odometry producer')
                odom, odom_time = point(m.pose.pose.position), sec
            elif topic == '/rosout':
                if caller == EGO and any(s in m.msg for s in
                        ('drone is in obstacle', 'First 3 control points in obstacles')):
                    notes.append([sec, m.msg.strip()])
            elif m.width == 0:
                dropped_empty += 1
            else:
                if caller != EGO or m.header.frame_id != grid.frame:
                    raise ValueError('unexpected occupancy source')
                ix = grid.index(xyz_data(m))
                rows.append(dict(bag_s=sec, cells=m.width, odom_bag_s=odom_time,
                                 **dict(zip(('odom_x','odom_y','odom_z'),odom if odom is not None else [None]*3)),
                                 live=grid.classify(ix, odom), nominal=grid.classify(ix, nominal),
                                 first_spline=grid.classify(ix, first)))
    if not rows:
        raise ValueError('no populated occupancy maps')
    with (out/'ego-voxels.csv').open('w') as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    def totals(seq):
        return {k: dict(Counter(row[k] for row in seq)) for k in ['live','nominal','first_spline']}
    before = [r for r in rows if r['bag_s'] <= reference]
    after = [r for r in rows if r['bag_s'] > reference]
    details = dict(run=run.name, source=MAP, map_params=cfg,
                   direct_input=(bool(graphs) and all(graphs.values()) and not filter_messages
                     and remaps['~grid_map/cloud']=='lio/cloud' and remaps['~grid_map/odom']=='lio/odom'
                     and not (run/'body-cloud.csv').exists()), graph_checks=graphs, filter_messages=filter_messages,
                   odom_reference='last received FAST-LIO odometry at each map receipt, not truth',
                   nominal_start_m=nominal.tolist(), reference_s=reference,
                   reference_kind='first_goal' if first_goal is not None else 'ready',
                   first_spline_start_m=first.tolist() if first is not None else None,
                   first_spline_start_s=spline_stamp, first_spline_bag_s=first_t,
                   nonempty_maps=len(rows), empty_maps_skipped=dropped_empty,
                   first_map_s=rows[0]['bag_s'], last_map_s=rows[-1]['bag_s'],
                   all_maps=totals(rows), thru_reference=totals(before),
                   preceding=before[-1] if before else None, following=after[0] if after else None,
                   obstacle_log_count=len(notes), first_obstacle_logs=notes[:4])
    (out/'start-voxel.json').write_text(json.dumps(details,indent=2,allow_nan=False)+'\n')
    print(json.dumps({k:v for k,v in details.items() if k!='map_params'},indent=2))
    return details


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('out', type=Path)
    args = parser.parse_args()
    audit(args.run, args.out)
