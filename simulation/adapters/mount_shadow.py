"""Copy just the C measurement elements into a private powered stock model."""
import json
import os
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
    sigma=os.environ.get('STATIC_IRIS_ACCEL_SIGMA')
    if sigma is not None:
        if (sigma not in ('0.196','0') or manifest['seed']!=42 or
            any(os.environ.get('D_'+k)!='1' for k in ('STATIC','NOGNSS','WIDE')) or
            os.environ.get('D_MODE_ONLY')!='0' or os.environ.get('D_DIAG')!='0' or
            b'--script-start' in Path('/proc/1/cmdline').read_bytes()):
            raise ValueError('only the stationary GNSS-off check permits this comparison')
    if os.environ.get('D_ZERO_FCU')=='1':
        if (sigma is not None or manifest['seed']!=42 or manifest.get('variant')!='wide'
                or any(os.environ.get('D_'+k)!='1' for k in ('MOVE','DIAG','WIDE','NOGNSS'))
                or os.environ.get('D_STATIC')!='0' or os.environ.get('D_MODE_ONLY')!='0'
                or Path('/proc/1/cmdline').read_bytes().split(b'\0')[-2]!=b'--script-start'):
            raise ValueError('requires dedicated isolated dynamic comparison')
        sigma='0'
    if sigma is not None:
        target=model.findall("plugin[@name='rotors_gazebo_imu_plugin'][@filename='libgazebo_imu_plugin.so']/accelerometerTurnOnBiasSigma")
        if len(target)!=1 or target[0].text!='0.196':
            raise ValueError('unexpected stock FCU plugin')
        path=Path('assembled.world')
        original=path.read_bytes()
        Path('stock.world').write_bytes(original)
        target[0].text=sigma
        tree.write(path,encoding='utf-8')
        tag=b'<accelerometerTurnOnBiasSigma>0.196</accelerometerTurnOnBiasSigma>'
        if original.count(tag)!=1 or path.read_bytes()!=original.replace(tag,tag.replace(b'0.196',sigma.encode())):
            raise ValueError('unexpected additional SDF changes')
        manifest.update(fcu_accel_sigma_mps2=float(sigma),stock_sha256=digest('stock.world'),
                        launch=manifest['launch'] if os.environ.get('D_ZERO_FCU')=='1' else 'STATIC_IRIS_ACCEL_SIGMA='+sigma+' '+manifest['launch'])
    manifest.update(world_sha256=digest('assembled.world'),shadow='sensor_lio',
                    iris_sha256=digest(iris),shadow_limits_sha256=digest('shadow_limits.json'),
                    launch=manifest['launch'].replace('--script-start','--shadow-lio --script-start'))
    Path('manifest.json').write_text(json.dumps(manifest,indent=2))


if __name__=='__main__':
    mount(Path(sys.argv[1]))
