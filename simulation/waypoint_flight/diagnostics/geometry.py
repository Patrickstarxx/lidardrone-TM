"""Inspect delivery_quad flight sensors and the original scan geometry, without ROS control."""
import argparse
from collections import Counter
import csv
import hashlib
import json
import math
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np
import rosbag
from tf.transformations import quaternion_matrix, euler_from_matrix

BASE = 'delivery_quad::base_link'
MOUNTS = ('lidar_mount','camera_mount','imu_link')
TF = '/delivery_sim/lio/tf_static'
LINK = '/gazebo/link_states'
RAW = '/delivery_sim/sensors/raw/cloud'
GRID = '/delivery_sim/sensors/ray_grid'
TIMED = '/delivery_sim/sensors/timed'


def pose(p):
    v, q = p.position, p.orientation
    return np.array([v.x,v.y,v.z]), quaternion_matrix([q.x,q.y,q.z,q.w])[:3,:3]


def vals(tag, key='pose'):
    return np.fromstring(tag.findtext(key,'0 0 0 0 0 0'), sep=' ')


def shape(vis, meshes):
    uri = vis.findtext('geometry/mesh/uri')
    path = meshes/Path(uri).name
    offset = vals(vis)
    if np.any(offset[3:] != 0) or vis.find('geometry/mesh/scale') is not None:
        raise ValueError('Expected unscaled, axis-aligned flight STL')
    count = int(np.fromfile(str(path), offset=80, dtype='<u4', count=1)[0])
    dtype = [('data','<f4',(4,3)),('tag','<u2')]
    if path.stat().st_size != 84 + count*50:
        raise ValueError('Expected binary STL')
    return np.fromfile(str(path), offset=84, dtype=dtype, count=count)['data'][:,1:,:] + offset[:3]


def directions(ray, limits=None):
    axes = []
    for name in ('horizontal','vertical'):
        config = ray.find('ray/scan/'+name)
        if float(config.findtext('resolution')) != 1:
            raise ValueError('Requires one sample per ray')
        bounds = [float(config.findtext(k+'_angle')) for k in ('min','max')]
        if name == 'vertical' and limits:
            bounds = np.radians(limits)
        axes.append(np.linspace(bounds[0], bounds[1], int(config.findtext('samples'))))
    az, el = np.meshgrid(*axes)
    d = np.stack([np.cos(el)*np.cos(az), np.cos(el)*np.sin(az), np.sin(el)], -1)
    return d.reshape(-1,3),np.degrees(az.ravel()),np.degrees(el.ravel())


def box_ranges(lo, hi, d, rmin):
    # Slab intersection, from the beam origin. Handle parallel rays explicitly.
    a = np.divide(lo,d,where=d!=0,out=np.full_like(d,-np.inf))
    b = np.divide(hi,d,where=d!=0,out=np.full_like(d,np.inf))
    disjoint = ((d==0)&((lo>0)|(hi<0))).any(1)
    near = np.minimum(a,b).max(axis=1)
    far = np.maximum(a,b).min(axis=1)
    return np.where((~disjoint)&(near>=rmin)&(near<=far), near, np.inf)


def triangle_ranges(tri, d, rmin):
    # Möller–Trumbore; both sides. Visual mesh provides a geometric comparison.
    edge1, edge2 = tri[:,1]-tri[:,0],tri[:,2]-tri[:,0]
    s = -tri[:,0]
    q = np.cross(s,edge1)
    num = np.sum(edge2*q,axis=1)
    results = np.full(len(d),np.inf)
    for i, v in enumerate(d):
        h = np.cross(v,edge2)
        det = np.sum(edge1*h,axis=1)
        inv = np.divide(1.,det,where=np.abs(det)>1e-14,out=np.zeros_like(det))
        u = np.sum(s*h,axis=1)*inv
        w = np.sum(v*q,axis=1)*inv
        t = num*inv
        valid = (u>=0)&(w>=0)&(u+w<=1)&(t>=rmin)
        if valid.any():
            results[i] = np.min(t[valid])
    return results


def static(run, meshes, out):
    model = ET.parse(run/'assembled.world').find("world/model[@name='delivery_quad']")
    base = model.find("link[@name='base_link']")
    mount = model.find("link[@name='lidar_mount']")
    camera = model.find("link[@name='camera_mount']")
    imu = model.find("link[@name='imu_link']")
    ray = mount.find("sensor[@type='ray']")
    col = base.find("collision[@name='d435_mount']")
    geom = vals(col, 'geometry/box/size')
    if np.any(vals(base)) or np.any(vals(mount)[3:]) or np.any(vals(ray)) or np.any(vals(col)[3:]):
        raise ValueError('Unexpected sensor, base or box transform')
    origin = vals(mount)[:3]
    lo = vals(col)[:3]-geom/2
    hi = lo+geom
    bracket = shape(base.find("visual[@name='D435_mount']"),meshes)
    scanmesh = np.concatenate([shape(x,meshes) for x in base.findall('visual')
                               if x.get('name').startswith('lidar_')])
    rmin = float(ray.findtext('ray/range/min'))
    d, az, el = directions(ray)
    box = box_ranges(lo-origin,hi-origin,d,rmin)
    mesh = triangle_ranges(bracket-origin,d,rmin)
    alt = directions(ray, (-7,52))[0]
    alternate_box = box_ranges(lo-origin,hi-origin,alt,rmin)
    alternate_mesh = triangle_ranges(bracket-origin,alt,rmin)
    upper = np.array([hi[0],hi[1],hi[2]])-origin
    max_el = np.degrees(np.arctan2(upper[2],np.linalg.norm(upper[:2])))
    with (out/'predicted-rays.csv').open('w') as f:
        w = csv.writer(f)
        w.writerow(['ray_id','azimuth_deg','elevation_deg','box_range_m','visual_mesh_range_m',
                    'box_hit_x_m','box_hit_y_m','box_hit_z_m'])
        for j in np.flatnonzero(np.isfinite(box)|np.isfinite(mesh)):
            w.writerow([int(j),az[j],el[j],box[j],mesh[j] if np.isfinite(mesh[j]) else '',
                        *(origin+d[j]*box[j])])
    def bounds(tri):
        v=tri.reshape((-1,3))
        edge = v-origin
        return dict(min_m=v.min(0).tolist(),max_m=v.max(0).tolist(),triangles=len(tri),
                    max_vertex_elevation_deg=float(np.degrees(np.arctan2(
                        edge[:,2],np.linalg.norm(edge[:,:2],axis=1))).max()))
    details = dict(world_hash=hashlib.sha256((run/'assembled.world').read_bytes()).hexdigest(),
          lidar_mount_pose=vals(mount).tolist(), ray_relative_pose=vals(ray).tolist(),
          lidar_imu_relative_pose=vals(mount.find("sensor[@type='imu']")).tolist(),
          camera_mount_pose=vals(camera).tolist(), camera_sensors=len(model.findall(".//sensor[@type='camera']")),
          px4_imu_link_pose=vals(imu).tolist(), scanner_visual=bounds(scanmesh),
          bracket_collision=dict(min_m=lo.tolist(),max_m=hi.tolist(),size_m=geom.tolist(),
             max_elevation_deg=float(max_el),top_drop_m=float(origin[2]-hi[2]),
             max_horizontal_radius_m=float(np.linalg.norm(upper[:2])),
             reach_top_at_lowest_scan_m=float(-upper[2]/math.tan(math.radians(-el.min())))),
          bracket_visual=bounds(bracket), sample_count=len(d), range_min_m=rmin,
          vertical_deg=[el.min(),el.max()], lowest_row_deg=float(el.min()),
          actual_grid_box_indices=np.flatnonzero(np.isfinite(box)).tolist(),
          actual_grid_mesh_indices=np.flatnonzero(np.isfinite(mesh)).tolist(),
          mid360_limits_box_indices=np.flatnonzero(np.isfinite(alternate_box)).tolist(),
          mid360_limits_mesh_indices=np.flatnonzero(np.isfinite(alternate_mesh)).tolist())
    (out/'geometry.json').write_text(json.dumps(details,indent=2)+'\n')
    return details, az, el


def summary(a):
    return dict(min=a.min(0).tolist(), median=np.median(a,axis=0).tolist(),max=a.max(0).tolist())


def measures(run, details, out, az, el):
    # Model link states have no header. Preserve receipt time and derive relative
    # transforms with the base orientation of that very same LinkStates message.
    review = json.loads((run/'review.json').read_text())
    mode = review.get('mode', {})
    lower = mode.get('entry_us',0)/1e6
    upper = mode.get('endpoint_us',int(1e12))/1e6
    indices = np.array(details['actual_grid_box_indices'])
    tfs, frames, near, transforms = {}, [], [], []
    with rosbag.Bag(str(run/'flight.bag')) as bag:
        for topic, m, stamp in bag.read_messages(topics=[LINK,TF,RAW,GRID]):
            t=stamp.to_sec()
            if topic==TF:
                for tr in m.transforms:
                    v, q = tr.transform.translation,tr.transform.rotation
                    tfs[tr.child_frame_id] = dict(parent=tr.header.frame_id,xyz_m=[v.x,v.y,v.z],
                                                orientation_xyzw=[q.x,q.y,q.z,q.w])
                continue
            if not lower<=t<=upper:
                continue
            if topic==LINK:
                if BASE not in m.name:
                    continue
                p,R = pose(m.pose[m.name.index(BASE)])
                frame = [t]
                for name in MOUNTS:
                    p1,R1 = pose(m.pose[m.name.index('delivery_quad::'+name)])
                    frame.extend(1000*(R.T @ (p1-p)))
                    frame.extend(np.degrees(euler_from_matrix(R.T @ R1)))
                transforms.append(frame)
            else:
                if m.header.frame_id!='lidar_link' or len(m.points)!=details['sample_count']:
                    raise ValueError('unexpected cloud source')
                v=np.array([(p.x,p.y,p.z) for p in m.points])
                r=np.linalg.norm(v,axis=1)
                ix=np.flatnonzero(r<.25)
                frames.append([t,topic,m.header.stamp.to_sec(),r.min(),len(ix),
                               np.array_equal(ix,indices),' '.join(map(str,ix))])
                if topic==GRID:
                    for j in ix:
                        angle=np.degrees(np.arctan2(v[j,2],np.linalg.norm(v[j,:2])))
                        near.append([t,m.header.stamp.to_sec(),j,az[j],el[j],angle,
                                     *v[j],r[j],v[j,2]+details['lidar_mount_pose'][2]])
    def table(name,header,data):
        with (out/name).open('w', newline='') as f:
            w=csv.writer(f)
            w.writerow(header)
            w.writerows(data)
    table('mounts.csv',['bag_s']+[m+'_'+key for m in MOUNTS for key in
                  ('x_mm','y_mm','z_mm','roll_deg','pitch_deg','yaw_deg')],transforms)
    table('scan-series.csv',['bag_s','topic','header_s','nearest_m','near_count',
                              'same_as_box_prediction','indices'],frames)
    table('grid-near.csv',['bag_s','header_s','index','azimuth_deg','expected_elevation_deg',
               'measured_elevation_deg','x_lidar_m','y_lidar_m','z_lidar_m','range_m','z_base_nominal_m'],near)
    a=np.array(transforms)
    report=dict(run=run.name,window_s=[lower,upper],static_tf=tfs,link_samples=len(a),
                units='relative to base_link: x y z (mm) roll pitch yaw (deg)',
                mounts={k:summary(a[:,1+6*i:7+6*i]) for i,k in enumerate(MOUNTS)},
                diagnostic_bin_m=0.25,topics={})
    for topic in [RAW,GRID]:
        selected=[x for x in frames if x[1]==topic]
        report['topics'][topic]=dict(frames=len(selected),counts=Counter(x[4] for x in selected),
            same_indices_as_box_prediction=sum(int(x[5]) for x in selected))
    if near:
        v=np.array(near)
        report['near_by_id']=Counter(map(int,v[:,2]))
        report['grid_elevation_deg']=summary(v[:,5])
        report['grid_range_m']=summary(v[:,9])
        report['hit_z_base_nominal_m']=summary(v[:,10])
    (out/'measured.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report['topics']))


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('out', type=Path)
    parser.add_argument('--meshes',type=Path,
            default=Path(__file__).resolve().parents[2]/'models/delivery_quad/meshes')
    parser.add_argument('--static-only',action='store_true')
    opt=parser.parse_args()
    opt.out.mkdir(parents=True,exist_ok=True)
    geometry,az,el=static(opt.run, opt.meshes, opt.out)
    if not opt.static_only:
        measures(opt.run,geometry,opt.out,az,el)
