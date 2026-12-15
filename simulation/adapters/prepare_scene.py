"""Assemble the simulator from an A manifest in the private run directory."""
import hashlib
import math
import json
from pathlib import Path
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET

import yaml

SIM = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SIM))
from known_obstacles import load_boxes, plan_counts


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def sample_indices(box, stride):
    # EGO inflates six cells in XY and one in Z. For an axis-aligned product
    # grid, equality along each axis proves coverage of the whole inflated box.
    result=[]
    for n,step,pad in zip(box.counts(.1),stride,(6,6,1)):
        keep=sorted(set(range(0,n,step))|{n-1})
        covered={i+j for i in keep for j in range(-pad,pad+1)}
        if covered!=set(range(-pad,n+pad)):
            raise ValueError('inflated coverage gap '+box.name)
        result.append(keep)
    return result


def assemble(name, action, variant=None):
    if name not in ('indoor','outdoor'):
        raise ValueError('unknown scene')
    shutil.copyfile(SIM/'worlds'/(name+'.json'),'scene.json')
    shutil.copyfile(SIM/'metrics/proposed.json','thresholds.json')
    scene=json.loads(Path('scene.json').read_text())
    boxes=load_boxes(scene)
    if scene['world_file']!=name+'.world':
        raise ValueError('world and scene mismatch')
    shutil.copyfile(SIM/'worlds'/scene['world_file'],'source.world')
    world=ET.parse('source.world')
    root=world.find('world')
    for box in boxes:
        model=root.find("model[@name='%s']"%box.name)
        pose=list(map(float,model.findtext('pose').split()))
        size=list(map(float,model.findtext('link/collision/geometry/box/size').split()))
        if pose!=list(box.center)+[0,0,0] or tuple(size)!=box.size or model.findtext('static')!='true':
            raise ValueError('world collision differs from manifest '+box.name)
    if variant:
        if variant!='wide' or name!='indoor':
            raise ValueError('unsupported diagnostic scene')
        changes=json.loads((SIM/'launch/wide.json').read_text())
        if set(changes)!={'parcel_block','partition'}:
            raise ValueError('unexpected wide geometry')
        for obstacle in scene['obstacles']:
            key=obstacle['name']
            if key not in changes:
                continue
            obstacle.update(changes[key])
            model=root.find("model[@name='%s']"%key)
            model.find('pose').text=' '.join(map(str,obstacle['center_m']+[0,0,0]))
            for kind in ('visual','collision'):
                model.find('link/'+kind+'/geometry/box/size').text=' '.join(map(str,obstacle['size_m']))
        scene.update(world_file='source.world',geometry_probe_bends_m=[],variant='wide')
        world.write('source.world',encoding='utf-8')
        Path('scene.json').write_text(json.dumps(scene,indent=2))
        boxes=load_boxes(scene)
    include=ET.SubElement(root,'include')
    ET.SubElement(include,'uri').text='model://iris'
    ET.SubElement(include,'name').text='iris'
    ET.SubElement(include,'pose').text=' '.join(map(str,scene['spawn_xyz_m']+[0,0,scene['spawn_yaw_rad']]))
    world.write('assembled.world',encoding='utf-8')
    Path('seed').write_text(str(int(scene['seed'])))
    ego=ET.parse(SIM/'avoidance/ego.launch')
    params=ego.find('.//rosparam')
    cfg=yaml.safe_load(params.text)
    cfg['grid_map'].update(map_size_x=50.,map_size_y=20.,map_size_z=7.,
                           local_update_range_x=9.,local_update_range_y=7.,local_update_range_z=6.5,
                           visualization_truncate_height=6.5)
    params.text=yaml.safe_dump(cfg)
    ego.write('planner.launch',encoding='utf-8')
    launch=ET.parse(SIM/'launch/original.launch')
    waypoints=launch.find('rosparam')
    data=yaml.safe_load(waypoints.text)
    data[0]['pose']['position']=dict(zip('xyz',map(float,scene['goal_xyz_m'])))
    waypoints.text=yaml.safe_dump(data)
    nav=launch.find('.//node')
    nav.set('launch-prefix',nav.get('launch-prefix').replace('$(dirname)',str(SIM/'launch')))
    launch.write('controller.launch',encoding='utf-8')
    revision=subprocess.check_output(['git','-C',str(SIM),'rev-parse','HEAD'],text=True).strip()
    stride=(3,3,2) if name=='outdoor' else (1,1,1)
    sampled={b.name:math.prod(map(len,sample_indices(b,stride))) for b in boxes}
    m=dict(schema=1,run_id=Path.cwd().name,type='controller_truth',ground='none',revision=revision,
           seed=scene['seed'],launch=('bash simulation/launch/run_original.sh --scene '+name+' '+action).strip(),
           scene=name,scene_sha256=digest('scene.json'),world_sha256=digest('assembled.world'),
           source_world_sha256=digest('source.world'),config_sha256=digest('thresholds.json'),
           frame='world',clock='/clock',start_s=0,goal=scene['goal_xyz_m'],spawn=scene['spawn_xyz_m'],
           boxes=[dict(name=b.name,center=b.center,size=b.size) for b in boxes],dense_counts=plan_counts(boxes,.1),cloud_counts=sampled,stride=stride,
           planner='/delivery_sim/ego',tracker='/delivery_sim/cxr_egoctrl_v1',dispatch='/delivery_sim/offb_NAV',
           inputs='gazebo_truth+known_geometry',model='stock iris',px4='v1.15.2',spacing_m=.1)
    if variant:
        m.update(variant=variant,inputs='FAST-LIO+registered_cloud+PX4_EV',
                 type='controller_fusion_diagnostic')
    Path('manifest.json').write_text(json.dumps(m,indent=2))
    with open('sources.sha256','w') as out:
        for path in sorted(list((SIM/'adapters').glob('*.py'))+list((SIM/'launch').glob('*.*'))+
                           [SIM/'known_obstacles.py',SIM/'avoidance/ego.launch']):
            print(digest(path),path.relative_to(SIM),file=out)


if __name__=='__main__':
    assemble(*sys.argv[1:])
