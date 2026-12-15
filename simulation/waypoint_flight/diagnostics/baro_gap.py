#!/usr/bin/env python3
"""Find the largest ROS FAST-LIO gap and inspect the actual recorded inputs, offline."""
import argparse
import json
from pathlib import Path

import rosbag
import numpy as np
from audit_timed import GRID, TIMED, snapshot
from baro_audit import dump, write_csv


def inspect(run, out):
    lio, bridge = [np.loadtxt(str(out/(k+'.csv')), delimiter=',', skiprows=1) for k in ('lio','bridge')]
    truth = np.loadtxt(str(run/'gazebo.csv'), delimiter=',', skiprows=1)
    cells, frames = [], []
    with rosbag.Bag(str(run/'flight.bag')) as bag:
        for topic, raw, t in bag.read_messages(topics=[GRID, TIMED], raw=True):
            if topic == GRID:
                stamp, pts = snapshot(raw)
                # Match the original timed.py sector() range and half-planes.
                xyz = pts.astype(float)
                dist = np.linalg.norm(xyz, axis=1)
                valid = (.101 < dist) & (dist < 19.99)
                n = int(np.sum(valid & (xyz[:, 1] < 0)))
                cells.append([t.to_sec(), stamp/1e9, n, int(valid.sum())-n])
            else:
                msg = raw[-1]().deserialize(raw[1])
                frames.append([t.to_sec(), msg.header.stamp.to_sec(), msg.width])
    g, f = np.array(cells), np.array(frames)
    review = json.loads((run/'review.json').read_text())
    start, end = (review['mode'][k]/1e6 for k in ('entry_us','endpoint_us'))
    # Include a final outage even if the stream never comes back.
    def interval(z):
        stamps = z[:,0]
        idx = np.flatnonzero((stamps >= start) & (stamps <= end))
        length = np.diff(np.r_[stamps[idx], end])
        k = int(np.argmax(length))
        return idx[k], dict(start_s=stamps[idx[k]], end_s=stamps[idx[k]]+length[k],
                            duration_s=length[k], resumed=k+1 < len(idx))
    i, odom_gap = interval(lio)
    left, right = odom_gap['start_s'], odom_gap['end_s']
    rows = (g[:,0] > left) & (g[:,0] < right)
    received = (bridge[:, 0] > left) & (bridge[:, 0] < right)
    timed = (f[:, 0] > left) & (f[:, 0] < right)
    stale = np.all(bridge[:, 2:] == lio[i, 2:], axis=1) & received
    write_csv(out/'rays.csv', 'receipt_s stamp_s first_half_valid second_half_valid', cells)
    write_csv(out/'timed-frames.csv', 'receipt_s stamp_s width', frames)
    empty = np.flatnonzero(np.sum(g[:,2:], axis=1) == 0)
    blocks = np.split(empty, np.flatnonzero(np.diff(empty)>1)+1)
    longest = max(blocks, key=len)
    def pos(s):
        return [np.interp(s, truth[:,0], truth[:,j]) for j in range(1,4)]
    summary = dict(run=run.name, grid=interval(g)[1], timed=interval(f)[1], lio=odom_gap, bridge=interval(bridge)[1],
                   lio_before=lio[i], lio_after=lio[i+1] if odom_gap['resumed'] else None,
                   truth_before=pos(left), truth_after=pos(right),
                   grid_count=rows.sum(), no_admitted_rays=int(np.sum(g[rows,2:].sum(axis=1)==0)),
                   timed_count=timed.sum(), bridge_count=received.sum(), matches_last_lio=stale.sum(),
                   bridge_unique_poses=len(np.unique(bridge[received,2:], axis=0)),
                   longest_empty=dict(n=len(longest), start_stamp_s=g[longest[0],1], end_stamp_s=g[longest[-1],1])
                   if len(longest) else None)
    dump(out/'gap.json', summary)
    print(run.name, summary['lio'], summary['longest_empty'], summary['matches_last_lio'])


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('out', type=Path, help='Same directory as baro_audit.py output')
    args = parser.parse_args()
    inspect(args.run, args.out)
