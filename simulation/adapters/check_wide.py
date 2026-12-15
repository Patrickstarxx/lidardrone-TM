"""Static consistency and geometric probe only. No ROS required."""
import json
import math
import xml.etree.ElementTree as ET
from pathlib import Path

scene=json.loads(Path('scene.json').read_text())
cfg=json.loads(Path('thresholds.json').read_text())
if scene['variant']!='wide' or len(scene['obstacles'])!=6 or cfg['radius_m']!=.35 or cfg['clearance_m']!=.2:
    raise ValueError('unexpected geometry or limits')
world=ET.parse('assembled.world')
for b in scene['obstacles']:
    model=world.find("world/model[@name='%s']"%b['name'])
    if list(map(float,model.findtext('pose').split()))!=b['center_m']+[0,0,0]:
        raise ValueError(b['name'])
    for kind in ('visual','collision'):
        if list(map(float,model.findtext('link/'+kind+'/geometry/box/size').split()))!=b['size_m']:
            raise ValueError(kind)
    def margin(x):
        q=[abs(p-c)-d/2 for p,c,d in zip((x,0,1.5),b['center_m'],b['size_m'])]
        return math.sqrt(sum(max(v,0)**2 for v in q))+min(0,max(q))-cfg['radius_m']
    minimum=min(margin(i/100) for i in range(901))
    print(b['name'],minimum)
    if minimum<1.35-1e-9:
        raise ValueError('insufficient corridor')
