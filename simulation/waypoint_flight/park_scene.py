"""Opt-in industrial park v1.1 composition for an isolated seven-point run."""
from pathlib import Path
from xml.etree import ElementTree as ET
import hashlib
import json
import math
import subprocess
import sys

import numpy as np

SIM = Path(__file__).resolve().parent.parent
PARK = SIM / 'industrial_park'
ASSETS = '5a3534914eb603822f252e7aad5eb05caaf5d5ca5354a09f65e7d190dd970ea0'
VEHICLE = '91bafda1e88155ac48c9e3dcbefdf231c0be5f5c1b337d41381395fd568cdc0b'
ASSEMBLED = 'cc2f6b85f3f1b89a91bd7bfcdceca38afad521853d47c30cb6a5f2aada453fce'
NATIVE = '8c2f6a50d4ee582c00753547af53ba73d86db0f062fa35dece0b42501d9a474b'
QUICK200 = '6478e713b6eeadbb404bfb764152e5a309c947a4cada0b06e2b592bc0cf9ccac'


def expect(ok, message):
    if not ok:
        raise ValueError(message)


def report(name, obj):
    Path(name).write_text(json.dumps(obj, indent=2, allow_nan=False)+'\n')


def norm_pose(node):
    return math.hypot(*map(float, node.findtext('pose', '0 0 0').split()[:3]))


def radius(g):
    if g.tag == 'box':
        return math.hypot(*map(float, g.findtext('size').split())) / 2
    if g.tag == 'cylinder':
        return math.hypot(float(g.findtext('radius')), float(g.findtext('length')) / 2)
    expect(g.tag == 'mesh' and g.find('scale') is None, 'unexpected body geometry')
    uri = g.findtext('uri')
    expect(uri.startswith('model://delivery_quad/meshes/') and uri.endswith('.stl'), 'body mesh')
    data = (SIM/'models/delivery_quad/meshes'/Path(uri).name).read_bytes()
    n = int.from_bytes(data[80:84], 'little')
    expect(84+50*n == len(data) and n > 0, 'binary STL')
    xyz = np.ndarray((n, 3, 3), dtype='<f4', buffer=data, offset=96, strides=(50, 12, 4))
    return float(np.linalg.norm(xyz.astype(float), axis=2).max())


def clearance(model, route, zone):
    # Sum the translation bounds and circumscribed radii, including rotating blades.
    # This is a conservative check on the nominal polyline, never a flight tolerance.
    span = {}
    for kind in ('collision', 'visual'):
        bounds = [norm_pose(link)+norm_pose(part)+radius(next(iter(part.find('geometry'))))
                  for link in model.findall('link') for part in link.findall(kind)]
        span[kind] = dict(parts=len(bounds), radius_upper_m=max(bounds))
    expect(not model.findall('model//collision') and not model.findall('model//visual'),
           'unexpected nested geometry')
    r = max(v['radius_upper_m'] for v in span.values())
    expect(len(route) == 8 and route[-1]['header']['frame_id'] == 'invalid'
           and all(p['header']['frame_id'] == 'map' for p in route[:-1]), 'seven original map poses')
    goals = [[p['pose']['position'][k] for k in 'xyz'] for p in route[:-1]]
    left, right, bottom, top, ceiling = zone
    points = [[0., 0., 1.5]] + goals
    def margins(p):
        x, y, z = p
        return [min(x-left, right-x, y-bottom, top-y)-r, z-r, ceiling-z-r]
    gaps = [margins(p) for p in points]
    legs = [[min(a, b) for a, b in zip(p, q)] for p, q in zip(gaps, gaps[1:])]
    report('clearance.json', dict(checked_pad_m=zone, launch_pose=model.findtext('pose'),
           body=span, nominal_takeoff_and_goals_m=points, leg_side_floor_ceiling_m=legs,
           minimum_side_m=min(g[0] for g in legs), minimum_floor_m=min(g[1] for g in legs),
           minimum_ceiling_m=min(g[2] for g in legs), initial_vertical_column_xy=[0,0]))
    expect(all(min(g) > 0 for g in legs), 'nominal polyline outside verified pad volume')


def install():
    expect(Path('route-count.txt').read_text().strip() == '7', 'park needs the original seven points')
    expect(hashlib.sha256((PARK/'SHA256SUMS').read_bytes()).hexdigest() == ASSETS, 'park manifest')
    with Path('park-assets.log').open('w') as f:
        subprocess.run(['sha256sum', '-c', 'SHA256SUMS'], cwd=PARK, stdout=f, check=True)
    data = json.loads(subprocess.check_output([sys.executable, '-B', 'tools/check.py', '--json'], cwd=PARK))
    expect(data['status'] == 'PASS' and data['instances'] == 98, 'park static verification')
    report('park-geometry.json', data)
    template = ET.parse('assembled.world')
    model = template.find("world/model[@name='delivery_quad']")
    expect(hashlib.sha256(ET.tostring(model)).hexdigest() == VEHICLE, 'flight model changed')
    clearance(model, json.loads(Path('waypoints.json').read_text()), data['zones']['pad'])
    tree = ET.parse(PARK/'industrial_park.world')
    world = tree.find('world')
    names = [inc.findtext('name') for inc in world.findall('include')]
    expect(len(names) == len(set(names)) == 98 and not world.findall('.//plugin'), 'park inventory')
    profile = Path('park-profile.txt').read_text().strip()
    if profile in ('industrial_park-1.1', 'industrial_park-1.1-quick200'):
        # Matched comparison with the old seven-point setup.
        for key in ('max_step_size', 'real_time_update_rate'):
            world.find('physics/'+key).text = template.findtext('world/physics/'+key)
        digest = ASSEMBLED
        if profile.endswith('-quick200'):
            # Independent contact-solver experiment. Leave all collisions,
            # rigid bodies, sensor plugins, the environment and the clock intact.
            ode = ET.SubElement(world.find('physics'), 'ode')
            solver = ET.SubElement(ode, 'solver')
            ET.SubElement(solver, 'type').text = 'quick'
            ET.SubElement(solver, 'iters').text = '200'
            digest = QUICK200
    else:
        # An independent run at the original v1.1 physics rate, no park edits.
        expect(profile == 'industrial_park-1.1-native', 'unknown park profile')
        digest = NATIVE
    world.append(model)
    tree.write('assembled.world')
    expect(hashlib.sha256(Path('assembled.world').read_bytes()).hexdigest() == digest,
           'unexpected park world or vehicle')
    report('scene.json', dict(world_file='assembled.world', name='industrial_park', version='1.1',
           frame='world', axes='ENU', origin_m=[0,0,0], spawn_xyz_m=[0,0,.2], spawn_yaw_rad=0,
           floor_z_m=0, static_instances=names, vehicle_sha256=VEHICLE,
           manifest_sha256=ASSETS, world_sha256=digest,
           max_step_size_s=float(world.findtext('physics/max_step_size')),
           update_rate_hz=int(float(world.findtext('physics/real_time_update_rate')))))
