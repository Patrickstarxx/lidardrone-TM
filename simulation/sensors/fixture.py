"""Emit a standalone Gazebo Classic world to stdout."""
import argparse
from pathlib import Path
import xml.etree.ElementTree as ET

parser = argparse.ArgumentParser()
parser.add_argument('--camera', action='store_true')
args = parser.parse_args()
world = ET.fromstring("""
<sdf version="1.6"><world name="default">
  <scene><ambient>1 1 1 1</ambient></scene>
  <model name="rig"><static>true</static><pose>0 0 1 0 0 0</pose>
    <link name="base_link"/>
  </model>
</world></sdf>""")
link = world.find('.//link')
for sensor in ET.parse(Path(__file__).with_name('sensors.xml')).getroot():
    if args.camera or sensor.get('type') != 'camera':
        link.append(sensor)

for name, pose, size, color in [
    ('wall', '3.1 0 1', '0.2 4 2', '1 1 1 1'),
    ('floor', '0 0 -0.1', '12 12 0.2', '0.1 0.1 0.1 1'),
    ('tile', '0.2 0.2 0.01', '0.2 0.2 0.02', '1 0 0 1'),
]:
    box = f'<geometry><box><size>{size}</size></box></geometry>'
    world.find('world').append(ET.fromstring(f"""
      <model name="{name}"><static>true</static><pose>{pose} 0 0 0</pose>
        <link name="link">
          <collision name="collision">{box}</collision>
          <visual name="visual">{box}<material><ambient>{color}</ambient></material></visual>
        </link>
      </model>"""))
print(ET.tostring(world, encoding='unicode'))
