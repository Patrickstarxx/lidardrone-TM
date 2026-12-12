"""Per-run geometry and evidence. This module has no ROS publishers."""
import json
import itertools
from prepare_scene import sample_indices
import math
from pathlib import Path
import sys
import time
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from known_obstacles import load_boxes, iter_xyz

manifest=json.loads(Path('manifest.json').read_text())
scene=json.loads(Path('scene.json').read_text())
cfg=json.loads(Path('thresholds.json').read_text())
boxes=load_boxes(scene)
GOAL=scene['goal_xyz_m']
MARGIN,TOL,LIMIT=cfg['clearance_m'],cfg['arrival_m'],cfg['limit_s']
centers={b.name:b.center for b in boxes}
stats={'actual':{},'planned':{},'cloud_sent':0,'grid_seen':{},'map_samples':0}
stream=open('events.jsonl','w',buffering=1)
maps=open('map.jsonl','w',buffering=1)
previous={}


def cloud_points():
    if manifest['stride']==[1,1,1]:
        yield from iter_xyz(boxes)
        return
    for box in boxes:
        indices=sample_indices(box,manifest['stride'])
        axes=[[c-d/2+(i+.5)*d/n for i in ids]
              for c,d,n,ids in zip(box.center,box.size,box.counts(.1),indices)]
        yield from itertools.product(*axes)


def clearance(p,kind=None):
    values={}
    for box in boxes:
        q=[abs(x-y)-s/2 for x,y,s in zip(p,box.center,box.size)]
        d=math.sqrt(sum(max(0,v)**2 for v in q))+min(0,max(q))-cfg['radius_m']
        values[box.name]=d
        if kind:
            stats[kind][box.name]=min(stats[kind].get(box.name,d),d)
    return min(values.values())


def finished(now,cmd,end,p):
    return now>=end and 0<=end-cmd<=.15 and math.dist(p,GOAL)<=TOL/2


def begin(stamp):
    manifest['start_s']=stamp
    Path('manifest.json').write_text(json.dumps(manifest,indent=2))


def capture(t,latest):
    for key in ('goal','ego/planning/bspline','planned','mavros/setpoint_raw/local'):
        if key not in latest:
            continue
        received,msg,caller=latest[key]
        if previous.get(key)==received:
            continue
        previous[key]=received
        event=dict(elapsed_s=t,topic='/delivery_sim/'+key,callerid=caller)
        if key=='ego/planning/bspline':
            event.update(source_s=msg.start_time.to_sec(),traj_id=msg.traj_id,order=msg.order,
                         knots=list(msg.knots),points=[[v.x,v.y,v.z] for v in msg.pos_pts])
        else:
            event.update(source_s=msg.header.stamp.to_sec(),frame=msg.header.frame_id)
            pos=msg.pose.position if key=='goal' else msg.position
            event.update(value=[pos.x,pos.y,pos.z])
            if key=='mavros/setpoint_raw/local':
                event.update(mask=msg.type_mask,velocity=[msg.velocity.x,msg.velocity.y,msg.velocity.z])
        stream.write(json.dumps(event,allow_nan=False)+'\n')


def inspect_map(grid,stamp,point,sent):
    received,msg,_=grid
    if received==previous.get('grid') or msg.width==0:
        return
    previous['grid']=received
    # Inspect one sample per cloud cycle, preserving PointCloud2 record padding.
    xyz=np.ndarray((msg.width,3),dtype='<f4',buffer=msg.data,strides=(msg.point_step,4))
    visible=[]
    for b in boxes:
        # Look for a flight-height occupied voxel inside each horizontal footprint.
        x,y,z=b.center
        dx,dy,_=b.size
        if np.any((abs(xyz[:,0]-x)<=dx/2)&(abs(xyz[:,1]-y)<=dy/2)&(abs(xyz[:,2]-scene['start_xyz_m'][2])<.11)):
            visible.append(b.name)
            stats['grid_seen'][b.name]=stamp
    stats['map_samples']+=1
    maps.write(json.dumps(dict(sim_s=stamp,xyz=point,grid_points=msg.width,seen=visible,
                              received_after_previous_send_s=received-sent,
                              age_s=time.monotonic()-received))+'\n')
