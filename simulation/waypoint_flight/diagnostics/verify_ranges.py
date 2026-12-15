"""Compare all ROS1 raw / corrected PointCloud beams using their original sensor stamps."""
import argparse
import json
import struct
from pathlib import Path
import numpy as np
import rosbag

RAW = '/delivery_sim/sensors/raw/cloud'
GRID = '/delivery_sim/sensors/ray_grid'


def ranges(m):
    # sensor_msgs/PointCloud wire layout: header, Point32[], channel array.
    kind, payload = m[:2]
    assert kind == 'sensor_msgs/PointCloud'
    seq, sec, nsec, n = struct.unpack_from('<IIII',payload)
    count, = struct.unpack_from('<I',payload,16+n)
    assert payload[16:16+n] == b'lidar_link' and count == 5940
    points = np.frombuffer(payload,dtype='<f4',offset=20+n,count=3*count).reshape((-1,3))
    r=np.linalg.norm(points.astype(np.float64),axis=1)
    assert np.isfinite(r).all()
    return 1_000_000_000*sec+nsec, r


def compare(run, geometry):
    mode = json.loads((run/'review.json').read_text()).get('mode')
    geom = json.loads((geometry/'geometry.json').read_text())
    predict = geom['actual_grid_box_indices']
    angles = np.linspace(*geom['vertical_deg'], 33)
    horizontal = np.flatnonzero(np.isclose(angles, 0.)).tolist()
    t0, t1 = (mode['entry_us']*1000,mode['endpoint_us']*1000) if mode else (0,2**63-1)
    unpaired = {}
    pairs, exact, common, bad, zero_row = 0,0,0,0,0
    max_delta = 0.
    per_row = {}
    by_id = np.zeros(5940, dtype=int)
    total = np.zeros(5940,dtype=np.float64)
    with rosbag.Bag(str(run/'flight.bag')) as b:
        for topic, message, t in b.read_messages(topics=[RAW,GRID],raw=True):
            stamp, r = ranges(message)
            if not t0<=stamp<=t1:
                continue
            if stamp not in unpaired:
                unpaired[stamp] = (topic,r)
                continue
            other, previous = unpaired.pop(stamp)
            assert other != topic
            raw, grid = (r,previous) if topic==RAW else (previous,r)
            pairs += 1
            max_delta=max(max_delta,float(np.abs(grid-raw).max()))
            mask = raw<.25
            bad += int(not np.array_equal(mask,grid<.25))
            ix = np.flatnonzero(mask)
            by_id[ix] += 1
            total[ix] += raw[ix]
            exact += int(ix.tolist() == predict)
            common += int(bool(predict) and mask[predict].all())
            for row in np.unique(ix//180):
                d=per_row.setdefault(int(row),{'frames':0,'returns':0})
                d['frames']+=1
                d['returns']+=int(np.sum(ix//180==row))
            zero_row += int(any(np.any(ix//180==j) for j in horizontal))
    return dict(window='mission by sensor header stamps' if mode else 'whole bag',window_ns=[t0,t1] if mode else None,matched_scans=pairs,
                paired_ranges=pairs*5940,unpaired_stamps=len(unpaired),
                max_abs_range_delta_m=max_delta,near_bin_m=.25,near_index_disagreements=bad,
                exact_box_index_sets=exact,all_nominal_box_rays_present=common if predict else None,
                horizontal_rows=horizontal,frames_with_zero_elevation_returns=zero_row if horizontal else None,
                near_returns_by_row=per_row,
                common_indices=np.flatnonzero(by_id==pairs).tolist() if pairs else [],
                by_ray={int(i):dict(frames=int(by_id[i]),mean_range_m=float(total[i]/by_id[i]))
                    for i in np.flatnonzero(by_id)})


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run',type=Path)
    parser.add_argument('geometry',type=Path)
    args=parser.parse_args()
    d=compare(args.run,args.geometry)
    (args.geometry/'range-pairs.json').write_text(json.dumps(d,indent=2)+'\n')
    print({k:v for k,v in d.items() if k!='by_ray'})
