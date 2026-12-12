"""Copy just the C measurement elements into a private powered stock model."""
import json
from pathlib import Path
import shutil
import sys
import xml.etree.ElementTree as ET
from prepare_scene import SIM, digest
from iris_fixture import build, numbers


def mount(iris):
    manifest=json.loads(Path('manifest.json').read_text())
    if manifest['scene']!='indoor' or manifest['spawn']!=[0,0,.2]:
        raise ValueError('unsupported startup geometry')
    shutil.copyfile(SIM/'launch/shadow_limits.json','shadow_limits.json')
    limits=json.loads(Path('shadow_limits.json').read_text())
    tree=ET.parse('assembled.world')
    world=tree.find('world')
    inc=world.find('include')
    if len(world.findall('include'))!=1 or inc.findtext('uri')!='model://iris':
        raise ValueError('expected exactly one Iris')
    model=ET.parse(iris).find("model[@name='iris']")
    plugins=model.findall('plugin')
    if (sum(p.get('filename')=='libgazebo_motor_model.so' for p in plugins)!=4 or
        model.findtext("plugin[@name='mavlink_interface']/serialEnabled")!='0'):
        raise ValueError('unexpected stock propulsion or serial config')
    base=model.find("link[@name='base_link']")
    fixture=ET.fromstring(build(iris)).find("world/model[@name='iris']")
    # No passive model physics, trajectory, truth inputs or other C-world elements.
    for kind,key in [('ray','base_to_lidar_m'),('imu','base_to_imu_m')]:
        sensor=fixture.find("link/sensor[@type='%s']"%kind)
        if list(numbers(sensor.find('pose')))!=limits[key]+[0,0,0]:
            raise ValueError('unexpected mount')
        base.append(sensor)
    model.append(fixture.find("plugin[@name='evaluation_only']"))
    model.insert(0,inc.find('pose'))
    world.remove(inc)
    world.append(model)
    tree.write('assembled.world',encoding='utf-8')
    manifest.update(world_sha256=digest('assembled.world'),shadow='sensor_lio',
                    iris_sha256=digest(iris),shadow_limits_sha256=digest('shadow_limits.json'),
                    launch=manifest['launch'].replace('--script-start','--shadow-lio --script-start'))
    Path('manifest.json').write_text(json.dumps(manifest,indent=2))


if __name__=='__main__':
    mount(Path(sys.argv[1]))
