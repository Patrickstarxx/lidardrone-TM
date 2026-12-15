"""Independently pair recorded timed sectors with the actual 180 x 33 Gazebo grid.

The SDF row of each admitted Point32 provides the reference, independent of the
angular rounding in timed.py. These are offline diagnostics only.
"""
import argparse
import csv
import json
from pathlib import Path
import struct
from xml.etree import ElementTree as ET
import numpy as np
import rosbag

GRID = '/delivery_sim/sensors/ray_grid'
TIMED = '/delivery_sim/sensors/timed'


def snapshot(raw):
    data = raw[1]
    _, sec, ns, length = struct.unpack_from('<IIII',data)
    n, = struct.unpack_from('<I',data,16+length)
    if raw[0]!='sensor_msgs/PointCloud' or data[16:16+length]!=b'lidar_link' or n!=5940:
        raise ValueError('unexpected projected cloud')
    points = np.frombuffer(data, dtype='<f4', count=3*n, offset=20+length).reshape(-1,3)
    return sec*1000000000+ns, points


def timed_points(msg):
    if (msg.point_step!=22 or msg.height!=1 or msg.is_bigendian or msg.header.frame_id!='lidar_link'
            or [(f.name,f.offset,f.datatype) for f in msg.fields] !=
            [(k,i*4,7) for i,k in enumerate(['x','y','z','intensity','time'])]+[('ring',20,4)]):
        raise ValueError('unexpected timed schema')
    return np.frombuffer(msg.data, dtype=[('xyz','<f4',3),('i','<f4'),('dt','<f4'),('r','<u2')])


def verify(run, out):
    scan=ET.parse(run/'assembled.world').find(
        "world/model[@name='delivery_quad']/link[@name='lidar_mount']/sensor[@type='ray']/ray/scan")
    lo,hi=[np.degrees(float(scan.findtext('vertical/'+key+'_angle'))) for key in ('min','max')]
    nrow=int(scan.findtext('vertical/samples'))
    ncol=int(scan.findtext('horizontal/samples'))
    if (lo,hi,nrow,ncol)!=(-7.,52.,33,180):
        raise ValueError('unexpected scan profile')
    row_ids=np.repeat(np.arange(nrow),ncol)
    angles=np.linspace(lo,hi,nrow)
    counts=np.zeros(nrow,dtype=int)
    beam_frames, grid_times, scans = {}, [], []
    mismatches=dict(points=0,ring=0,sector_time=0)
    starts=[]
    n=0
    with rosbag.Bag(str(run/'flight.bag')) as b:
        for topic,raw,_ in b.read_messages(topics=[GRID,TIMED],raw=True):
            if topic==GRID:
                t,pts=snapshot(raw)
                if t in beam_frames:
                    raise ValueError('duplicate sensor time')
                beam_frames[t]=pts
                grid_times.append(t)
            else:
                scans.append(raw[-1]().deserialize(raw[1]))
    grid_times.sort()
    times=np.array(grid_times,dtype=np.int64)
    if not len(times) or not scans:
        raise ValueError('no timed or source data')
    for scan in scans:
        t=scan.header.stamp.to_nsec()
        p=timed_points(scan)
        i=int(np.searchsorted(times,t))
        if i+1>=len(times) or times[i]!=t:
            raise ValueError('missing first or second recorded exposure')
        dt=np.float32((times[i+1]-t)*1e-9)
        offset=0
        for j in (0,1):
            pts=beam_frames[times[i+j]]
            r=np.linalg.norm(pts.astype(float),axis=1)
            mask=((pts[:,1]>=0)==bool(j))&(r>.101)&(r<19.99)
            size=int(mask.sum())
            got=p[offset:offset+size]
            if len(got)!=size:
                raise ValueError('sector count differs from the two source scans')
            mismatches['points']+=int(np.any(got['xyz']!=pts[mask],axis=1).sum())
            mismatches['ring']+=int(np.count_nonzero(got['r']!=row_ids[mask]))
            mismatches['sector_time']+=int(np.count_nonzero(got['dt']!=(dt if j else 0.)))
            counts+=np.bincount(got['r'],minlength=nrow)
            offset+=size
        if offset!=len(p):
            raise ValueError('additional output points')
        starts.append(t)
        n+=len(p)
    out.mkdir(exist_ok=True,parents=True)
    report=dict(run=run.resolve().name,vertical_deg=[lo,hi],row_step_deg=float(angles[1]-angles[0]),
                corrected_frames=len(grid_times),timed_frames=len(starts),timed_points=n,
                populated_rows=np.flatnonzero(counts).tolist(),mismatches=mismatches)
    (out/'timed.json').write_text(json.dumps(report,indent=2)+'\n')
    with (out/'rings.csv').open('w') as f:
        w=csv.writer(f)
        w.writerow(['ring','nominal_deg','recorded_points'])
        w.writerows(zip(range(nrow),angles,counts))
    print(json.dumps(report))
    return report


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run',type=Path)
    parser.add_argument('out',type=Path)
    args=parser.parse_args()
    verify(args.run,args.out)
