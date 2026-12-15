"""Opt-in offline data audit only. No node, master or launch execution."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
from xml.etree import ElementTree as ET
import xmlrpc.client

import yaml
from roslaunch.config import ROSLaunchConfig
from roslaunch.xmlloader import XmlLoader

HERE = Path(__file__).resolve().parent
SIM = HERE.parent
CASE = HERE / 'wide.yaml'
TEMPLATE = SIM / 'launch/original.launch'
CTRL = SIM.parent / 'src/controller/src/offb_NAV.cpp'
EXPECTED = [(0., -.7), (3.5, -.7), (3.5, 0.), (0., 0.), (0., .7), (3.5, .7)]


def require(cond, message):
    if not cond:
        raise ValueError(message)


def parse():
    # Only the original rosparam tag; do NOT instantiate or load any nodes.
    tag = ET.parse(TEMPLATE).find("rosparam[@param='/waypoints']")
    original = yaml.safe_load(tag.text)
    require(len(original) == 2 and original[-1]['header']['frame_id'] == 'invalid', 'template')
    tag.text = CASE.read_text()
    root = ET.Element('launch')
    root.append(tag)
    cfg = ROSLaunchConfig()
    XmlLoader().load_string(ET.tostring(root, encoding='unicode'), cfg, verbose=False)
    require(not cfg.nodes and set(cfg.params) == {'/waypoints'}, 'scope')
    data = cfg.params['/waypoints'].value
    values, _ = xmlrpc.client.loads(xmlrpc.client.dumps((data,)))
    return validate(values[0], original[-1])


def validate(rows, sentinel):
    require(len(rows) == 7 and rows[-1] == sentinel, 'invalid marker mismatch')
    points = []
    for i, item in enumerate(rows):
        frame = 'world' if i < 6 else 'invalid'
        require(set(item) == {'header','pose'} and item['header'] == {'frame_id':frame}, 'frame')
        pose = item['pose']
        require(set(pose) == {'position','orientation'}, 'pose')
        p, q = pose['position'], pose['orientation']
        require(set(p) == set('xyz') and set(q) == set('xyzw'), 'fields')
        require(all(type(x) is float and math.isfinite(x) for x in [*p.values(), *q.values()]), 'double')
        require(tuple(q[k] for k in 'xyzw') == (0.,0.,0.,1.), 'quaternion')
        if frame == 'world':
            point = tuple(p[k] for k in 'xyz')
            require(point == EXPECTED[i]+(1.5,), 'wrong case/order')
            points.append(point)
    return points


def clearance(a, b, box, radius):
    # Exact segment-AABB distance for an axis-aligned line; no sampling.
    require(sum(x != y for x,y in zip(a,b)) == 1, 'not a single-axis segment')
    gaps = [max(c-s/2-max(x,y), min(x,y)-c-s/2, 0.)
            for x,y,c,s in zip(a,b,box['center_m'],box['size_m'])]
    return math.sqrt(sum(g*g for g in gaps))-radius


def check():
    points = parse()
    with TemporaryDirectory() as tmp:
        subprocess.run([sys.executable, '-B', str(SIM/'adapters/prepare_scene.py'),
                        'indoor','offline','wide'], cwd=tmp, check=True)
        scene = json.loads((Path(tmp)/'scene.json').read_text())
        limits = json.loads((Path(tmp)/'thresholds.json').read_text())
        world = ET.parse(Path(tmp)/'source.world')
    require(scene['variant']=='wide' and scene['frame']=='world' and scene['axes']=='ENU'
            and scene['start_xyz_m']==[0,0,1.5] and scene['seed']==42, 'scene')
    radius, minimum = limits['radius_m'], limits['clearance_m']
    require(radius==.35 and minimum==.2, 'limits')
    boxes = scene['obstacles']+[scene['floor']]
    require(len(boxes)==7 and len(world.findall('.//collision'))==7, 'collision count')
    for box in boxes:
        model = world.find("world/model[@name='%s']" % box['name'])
        require(model.findtext('static')=='true', 'dynamic geometry')
        for path, expected in [('pose',box['center_m']+[0]*3), ('link/pose',[0]*6),
                               ('link/collision/pose',[0]*6),
                               ('link/collision/geometry/box/size',box['size_m'])]:
            text = model.findtext(path, '0 0 0 0 0 0')
            require(list(map(float,text.split()))==expected, box['name']+' '+path)
    legs=[]
    for i,(a,b) in enumerate(zip([tuple(scene['start_xyz_m'])]+points,points),1):
        margins = {v['name']:round(clearance(a,b,v,radius),6) for v in boxes}
        require(min(margins.values()) >= minimum, 'clearance')
        legs.append(dict(leg=i,start=a,end=b,length_m=round(math.dist(a,b),6),
                         net_m=min(margins.values()),by_box_m=margins))
    files = [CASE, TEMPLATE, CTRL, SIM/'worlds/indoor.world', SIM/'launch/wide.json',
             SIM/'adapters/prepare_scene.py', SIM/'metrics/proposed.json', HERE/'check.py']
    return dict(offline_pass=True, flight_ready=False, executed=False,
                scope='indoor wide: roslaunch parameter/XML-RPC + nominal geometry only',
                blockers=['no reliable controller end signal; invalid marker does not stop reads',
                          'single-goal observer incompatible; independent stop guard required'],
                valid_goals=len(points),invalid_markers=1,radius_m=radius,minimum_m=minimum,
                path_m=round(sum(v['length_m'] for v in legs),6),legs=legs,
                sources={str(p.relative_to(SIM.parent)):hashlib.sha256(p.read_bytes()).hexdigest()
                         for p in files})


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--offline-wide',action='store_true',required=True)
    parser.parse_args()
    print(json.dumps(check(),indent=2))
