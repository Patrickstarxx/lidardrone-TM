"""Compose a temporary world; neither source asset is altered."""
import argparse
from pathlib import Path
import xml.etree.ElementTree as ET

p = argparse.ArgumentParser()
p.add_argument('--frames', action='store_true')
p.add_argument('--fast', action='store_true')
p.add_argument('--camera', default='40.9 19.08 0.79 0 0.151 1.965')
p.add_argument('--pose', default='39.0 21.92 0.352 0 0 0')
p.add_argument('--stride', default='0.09')
p.add_argument('--period', default='0.44')
p.add_argument('--height', default='0.025')
p.add_argument('--duty', default='0.62')
p.add_argument('--kp', default='160')
args = p.parse_args()
src = Path(__file__).resolve().parents[1]
tree = ET.parse(src/'industrial_park/industrial_park.world')
world = tree.find('world')
physics = world.find('physics')
stand = ET.parse(src/'quadruped_lite3/stand.world')
assert physics.get('type') == 'ode' and float(physics.findtext('max_step_size')) == .001
assert physics.find('ode') is None
physics.append(stand.find('world/physics/ode'))
if args.fast:
    physics.find('real_time_update_rate').text = '0'
world.find('gui/camera/pose').text = args.camera
m = ET.parse(src/'quadruped_lite3/models/lite3/model.sdf').find('model')
ET.SubElement(m, 'pose').text=args.pose
plugin = ET.SubElement(m, 'plugin', name='lite3_park_walk', filename='libLite3ParkWalk.so')
for k in ['frames', 'stride', 'height', 'duty', 'period', 'kp']:
    ET.SubElement(plugin,k).text=str(getattr(args,k)).lower()
world.append(m)
tree.write('lite3_park.world', encoding='utf-8', xml_declaration=True)
