"""Private inertial sled and a closed room. No flight dynamics or controls."""
from pathlib import Path
import xml.etree.ElementTree as ET

from mid360 import MAX_ANGLE, MIN_ANGLE, ROWS

root = ET.fromstring("""
<sdf version="1.6"><world name="default">
  <physics type="ode"><max_step_size>0.001</max_step_size>
    <real_time_update_rate>450</real_time_update_rate></physics>
  <model name="sled">
    <pose>0 0 1.5 0 0 0</pose>
    <link name="base_link">
      <gravity>false</gravity>
      <inertial><mass>1</mass></inertial>
    </link>
    <plugin name="evaluation_only" filename="libgazebo_ros_p3d.so">
      <robotNamespace>/evaluation</robotNamespace>
      <bodyName>base_link</bodyName><topicName>/evaluation/truth</topicName>
      <frameName>world</frameName><updateRate>100</updateRate><gaussianNoise>0</gaussianNoise>
    </plugin>
  </model>
</world></sdf>""")
world = root.find('world')
link = world.find('model/link')
for sensor in ET.parse(Path(__file__).with_name('sensors.xml')).getroot():
    if sensor.get('type') == 'camera':
        continue
    if sensor.get('type') == 'ray':
        sensor.find('update_rate').text = '20'
        sensor.find('.//horizontal/samples').text = '180'
        sensor.find('.//horizontal/max_angle').text = '3.106686069'
        vertical = sensor.find('ray/scan/vertical')
        vertical.find('samples').text = str(ROWS)
        vertical.find('min_angle').text = str(MIN_ANGLE)
        vertical.find('max_angle').text = str(MAX_ANGLE)
    link.append(sensor)

for i, (pose, size) in enumerate([
    ('0 0 -0.1', '14 12 0.2'), ('0 0 3.1', '14 12 0.2'),
    ('-6 0 1.5', '0.2 12 3'), ('6 0 1.5', '0.2 12 3'),
    ('0 -5 1.5', '14 0.2 3'), ('0 5 1.5', '14 0.2 3'),
    ('-2 2 1', '1 1 2'), ('4 -2 1.5', '1 2 3'), ('3 3.8 1', '2 1 2'),
]):
    world.append(ET.fromstring(f"""
      <model name="box{i}"><static>true</static><pose>{pose} 0 0 0</pose>
        <link name="link"><collision name="box">
          <geometry><box><size>{size}</size></box></geometry>
        </collision></link>
      </model>"""))
print(ET.tostring(root, encoding='unicode'))
