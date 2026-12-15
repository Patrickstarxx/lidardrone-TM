"""Prepare a temporary, check-only delivery model assembly. No nodes are launched."""
from pathlib import Path
import difflib
import json
import os
import shutil
import subprocess
import sys
import tempfile
from xml.etree import ElementTree as ET

from terminal_guard import HERE, SOURCE, sha, edit
from check import check, parse, require

SIM=HERE.parent
sys.path.insert(0,str(SIM/'models'))
from assemble import assemble, one
from motion import build as motion_fixture

PROFILE='19991_gazebo-classic_delivery_quad'
PROFILE_HASH='303b2605f43214bdcb68b47751bd622c933a907b630e2f536d5d437db2c1e0a2'
MODEL_HASH='550cf27599d514a91647103966b90311a380c906faa0681c6d6765123eb5c50c'


def prepare(ws, px, profile):
    require(sha(profile.read_bytes())==PROFILE_HASH,'profile drift')
    require(sha((SIM/'models/delivery_quad/model.sdf').read_bytes())==MODEL_HASH,'model drift')
    require(subprocess.check_output(['git','-C',str(px),'describe','--tags','--exact-match'],
                                  text=True).strip()=='v1.15.2','PX4 version')
    for name in ('FAST_LIO','lidar_to_mavros'):
        sub='src/odometry/src/'+name
        subprocess.run(['diff','-qr','--exclude=Log',str(SIM.parent/sub),str(ws/sub)], check=True)
    subprocess.run(['sha256sum','-c','delivery_quad.meshes.sha256'],cwd=SIM/'models',
                   stdout=open('meshes.log','w'),check=True)
    route=check()
    Path('grid-audit.json').write_text(json.dumps(route,indent=2))
    source_copy=edit(SOURCE.read_bytes())
    require(sha(source_copy.encode())=='2905e61bafc1f1fbe81798d7c4ec5f06e6e65f89ed778166916715c724bbb999','guard drift')
    Path('guarded.cpp').write_text(source_copy)
    shutil.copyfile(HERE/'wide.yaml','waypoints.yaml')
    with tempfile.TemporaryDirectory(dir='.') as scene:
        subprocess.run([sys.executable,'-B',str(SIM/'adapters/prepare_scene.py'),
                        'indoor','offline','wide'],cwd=scene,check=True)
        subprocess.run([sys.executable,'-B',str(SIM/'adapters/check_wide.py')],
                       cwd=scene,check=True,stdout=open('geometry.log','w'))
        tree=ET.parse(Path(scene)/'source.world')
        shutil.copyfile(Path(scene)/'scene.json','scene.json')
    w=one(tree.getroot(),'world')
    require(not w.findall('.//include') and not w.findall('.//plugin'),'scene plugins')
    model=one(assemble(),'model')
    mav=one(model,"plugin[@filename='libgazebo_mavlink_interface.so']")
    for key,value in dict(serialEnabled='false',hil_mode='false',send_vision_estimation='0',
                          qgc_addr='127.0.0.1',sdk_addr='127.0.0.1',send_odometry='1').items():
        require(one(mav,key).text==value,'model interface '+key)
    one(mav,'send_odometry').text='0'
    require(len(model.findall("plugin[@filename='libgazebo_motor_model.so']"))==4,'model')
    for chan in mav.findall('control_channels/channel'):
        require(float(chan.findtext('zero_position_disarmed'))==0,'nonzero disarmed')
    ET.SubElement(model,'pose').text='0 0 0.2 0 0 0'
    # Use C's validated moving-rig ray profile, keeping the actual delivery mount.
    motion_fixture()
    bench=ET.parse('motion.world')
    mount=one(model,"link[@name='lidar_mount']")
    for kind in ('ray','imu'):
        sensor=one(bench.getroot(),f"world/model[@name='delivery_quad']/link/sensor[@type='{kind}']")
        require(sensor.findtext('pose')==mount.findtext('pose'),'mount')
        sensor.remove(one(sensor,'pose'))
        mount.remove(one(mount,f"sensor[@type='{kind}']"))
        mount.append(sensor)
    w.append(model)
    tree.write('assembled.world')
    require('iris' not in Path('assembled.world').read_text().lower(),'wrong model')
    original=(SIM/'adapters/ray_grid.py').read_text()
    old="model[@name='iris']/link[@name='base_link']"
    require(original.count(old)==1,'ray parser')
    Path('ray_grid.py').write_text(original.replace(old,"model[@name='delivery_quad']/link[@name='lidar_mount']"))
    launch=ET.parse(SIM/'sensors/fastlio.launch')
    group=ET.Element('group')
    for name in ('tf','tf_static'):
        ET.SubElement(group,'remap',{'from':'/'+name,'to':'/delivery_sim/lio/'+name})
    for item in list(launch.getroot()):
        launch.getroot().remove(item)
        group.append(item)
    for frame in ('lidar_link','imu_link'):
        ET.SubElement(group,'node',pkg='tf2_ros',type='static_transform_publisher',
                      name='mount_'+frame,args='0 0 0.101 0 0 0 1 base_link '+frame)
    launch.getroot().append(group)
    launch.write('lio.launch')
    build=px/'build/px4_sitl_default'
    # Dereference source files so the only altered paths are private copies.
    etc=Path('sitl/etc')
    shutil.copytree(build/'etc',etc)
    shutil.copyfile(profile,etc/'init.d-posix/airframes'/PROFILE)
    rc=etc/'init.d-posix/rcS'
    text=rc.read_text()
    anchor='\n. px4-rc.params\n'
    require(text.count(anchor)==1,'rcS')
    rc.write_text(text.replace(anchor,anchor+'param set EKF2_HGT_REF 3\nparam set EKF2_GPS_CTRL 0\nparam set EKF2_EV_CTRL 3\n'))
    Path('startup.diff').write_text(''.join(difflib.unified_diff(text.splitlines(True),rc.read_text().splitlines(True))))
    files=[profile,rc,build/'bin/px4',ws/'devel/lib/fast_lio/fastlio_mapping',
           ws/'devel/lib/lidar_to_mavros/lidar_to_mavros',ws/'devel/lib/controller/offb_NAV',
           SOURCE,HERE/'preflight.py',SIM/'sensors/timed.py',SIM/'models/motion.py',
           *map(Path,('assembled.world','lio.launch','guarded.cpp','waypoints.yaml','ray_grid.py'))]
    Path('sources.sha256').write_text(''.join(sha(p.read_bytes())+'  '+str(p)+'\n' for p in files))
    spec=dict(scene='wide',model='delivery_quad',profile=PROFILE,profile_hash=PROFILE_HASH,
              raw_hz=20,lidar_hz=10,imu_hz=200,route_goals=len(parse()),armed_allowed=False,
              control_nodes=[],guarded_source_only=True,serial=False,gnss_fused_requested=False,
              gazebo_visual_odometry=False,home_relative_height_limit_m=.1,
              truth_speed_limit_mps=.05,flight_ready=False)
    Path('spec.json').write_text(json.dumps(spec,indent=2))
    print(spec)


if __name__=='__main__':
    require(len(sys.argv)==5 and sys.argv[1]=='--check-only' and os.getppid()==1,'private wrapper only')
    prepare(*map(Path,sys.argv[2:]))
