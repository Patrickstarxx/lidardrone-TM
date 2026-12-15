#!/usr/bin/env python3
"""Read-only leg and spline timeline. Keep planned positions separate from vehicle poses."""
import argparse
import json
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np
import rosbag
import yaml

from start_voxel import MAP, SPLINE, EGO, Grid, point, xyz_data
from park_compare import save


def read(path):
    return np.loadtxt(str(path), delimiter=',', skiprows=1, ndmin=2)


def row_for_time(data, t):
    return data[np.argmin(abs(data[:,0]-t))]


def add_xyz(row, key, coords):
    row.update({key+'_'+name:v for name,v in zip('xyz',coords)})


def evaluate(msg, elapsed):
    """Sample recorded knots with de Boor's algorithm for an offline cross-check."""
    p = msg.order
    knots = np.asarray(msg.knots)
    control = np.asarray([point(v) for v in msg.pos_pts])
    if p != 3 or len(knots) != len(control)+p+1 or np.any(np.diff(knots) <= 0):
        raise ValueError('unexpected spline definition')
    u = np.clip(knots[p]+np.asarray(elapsed), knots[p], knots[-p-1])
    k = np.searchsorted(knots, u, side='left').clip(p+1,len(control))-1
    slots = k[:,None]+np.arange(-p,1)
    d = control[slots]
    for depth in range(1,p+1):
        for j in range(p,depth-1,-1):
            left = knots[slots[:,j]]
            right = knots[k+j-depth+1]
            weight = ((u-left)/(right-left))[:,None]
            d[:,j] = (1.-weight)*d[:,j-1]+weight*d[:,j]
    return d[:,-1]


def analyze(run, out):
    out.mkdir(exist_ok=True, parents=True)
    review = json.loads((run/'review.json').read_text())
    if not review.get('dispatches') or 'mode' not in review:
        raise ValueError('need a recorded flight with at least one original goal')
    stop = review['mode']['endpoint_us']/1e6
    goals = np.array([d[:4] for d in review['dispatches']])
    l = read(run/'local-pose.csv')
    g = read(run/'gazebo.csv')
    p = read(run/'planned.csv')
    v = read(run/'commands.csv')
    grid_cfg = ET.parse(run/'planner.launch').find(".//node[@type='ego_planner_node']")
    grid = Grid(yaml.safe_load(grid_cfg.findtext('rosparam'))['grid_map'])
    segments, splines = [], []
    with rosbag.Bag(str(run/'flight.bag')) as bag:
        for _, m, t, h in bag.read_messages(topics=[SPLINE],return_connection_header=True):
            if h['callerid'] not in (EGO, EGO.encode()):
                raise ValueError('unexpected spline source')
            start = m.start_time.to_sec()
            leg = np.searchsorted(goals[:,0],start,side='right')
            if leg == 0 or start > stop:
                continue
            goal = goals[leg-1,1:]
            commands = p[(p[:,1]==m.traj_id)&(p[:,0]<=stop)]
            if not len(commands):
                continue
            last = commands[-1,0]
            r = dict(leg=leg, id=m.traj_id, start_s=start, recorded_s=t.to_sec(), last_command_s=last,
                     command_count=len(commands))
            add_xyz(r,'goal',goal)
            duration = m.knots[-m.order-1]-m.knots[m.order]
            evals = evaluate(m, np.r_[0.,duration,commands[:,0]-start])
            r['duration_s'] = duration
            r['max_deboor_vs_plan_m'] = np.max(np.linalg.norm(evals[2:]-commands[:,2:5],axis=1))
            add_xyz(r,'spline_start',evals[0])
            add_xyz(r,'spline_end',evals[1])
            add_xyz(r,'last_planned',commands[-1,2:5])
            add_xyz(r,'local',row_for_time(l, last)[1:4])
            add_xyz(r,'gz',row_for_time(g, last)[1:4])
            splines.append(r)
        for i, dispatch in enumerate(goals):
            start, goal = dispatch[0],dispatch[1:]
            reached = i<len(review['arrivals'])
            end = review['arrivals'][i]['reached_s'] if reached else stop
            r = dict(leg=i+1, sent_s=start, end_s=end, native_reached=reached,
                     spline_count=sum(a['leg']==i+1 for a in splines))
            add_xyz(r,'goal',goal)
            for key, data, offset in [('plan',p,2),('local',l,1),('gz',g,1),('velocity',v,5)]:
                subset = data[(data[:,0] >= start) & (data[:,0] < end)]
                if key == 'velocity':
                    subset = subset[subset[:,1]==3015]
                if not len(subset):
                    continue
                coords = subset[:,offset:offset+3]
                r[key+'_n'] = len(subset)
                add_xyz(r,key+'_low',np.min(coords, axis=0))
                add_xyz(r,key+'_high',np.max(coords, axis=0))
                add_xyz(r,key+'_final',coords[-1])
                if key!='velocity':
                    dist = np.linalg.norm(coords-goal,axis=1)
                    j = np.argmin(dist)
                    r[key+'_closest_s'] = subset[j,0]
                    r[key+'_min_dist'] = dist[j]
                    r[key+'_min_z_s'] = subset[np.argmin(coords[:,2]),0]
            segments.append(r)
        checks = []
        # Inspect the last published non-empty inflated map before each spline.
        i = 0
        last_map = None
        for _, msg, t in bag.read_messages(topics=[MAP]):
            when = t.to_sec()
            while i<len(splines) and when>splines[i]['recorded_s']:
                s = splines[i]
                if last_map is not None:
                    map_time, cloud = last_map
                    ix = grid.index(xyz_data(cloud))
                    rec = dict(id=s['id'],leg=s['leg'],start_s=s['start_s'],map_s=map_time)
                    for k in ('goal','spline_start','spline_end','last_planned'):
                        pos = np.array([s[k+'_'+name] for name in 'xyz'])
                        rec[k] = grid.classify(ix,pos)
                    checks.append(rec)
                i += 1
            if i==len(splines):
                break
            if msg.width:
                last_map=when,msg
    save(out/'segments.csv',segments)
    save(out/'spline-positions.csv',splines)
    save(out/'spline-grid.csv',checks)
    for s in segments:
        print(s['leg'],s['native_reached'],s['spline_count'],
              *(round(s.get(k, float('nan')),4) for k in
                ('plan_low_z','gz_low_z','local_min_dist','gz_final_z')))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('run',type=Path)
    p.add_argument('out',type=Path)
    args=p.parse_args()
    analyze(args.run,args.out)
