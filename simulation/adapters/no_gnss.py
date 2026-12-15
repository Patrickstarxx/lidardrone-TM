"""Ground admission only. Fail closed on absent local/EV status."""
import json
from pathlib import Path
import re
import sys

checks={}
observations=[]
params=Path('params.log').read_text()
for key,value in dict(GPS_CTRL=0,EV_CTRL=3,HGT_REF=3,EV_DELAY=0,BARO_CTRL=1,DELAY_MAX=200).items():
    checks[key]=bool(re.search(r'EKF2_'+key+r' .*: '+str(value)+r'(?:\.0+)?\s*$',params,re.M))
for i in range(1,4):
    def read(k):
        return Path(k+'.'+str(i)).read_text()
    def field(k,name):
        return dict(re.findall(r'^\s*(\w+):\s*(\S+)',read(k),re.M)).get(name)
    def check(k,keys,value):
        for name in keys.split():
            checks[name+str(i)]=field(k,name)==value
    check('vehicle_status','pre_flight_checks_pass','True')
    # PX4 1.15.2 ekf.h requires in-flight magnetometer alignment for
    # heading_good_for_control. Record separately from commander admission.
    observations.append(dict(heading_good_for_control=field('vehicle_local_position','heading_good_for_control'),
                             nav_state=field('vehicle_status','nav_state'),
                             global_invalid=field('failsafe_flags','global_position_invalid')))
    check('vehicle_local_position','xy_valid z_valid v_xy_valid v_z_valid','True')
    check('estimator_status_flags','cs_gps cs_gps_hgt cs_gps_yaw','False')
    check('estimator_status_flags','cs_yaw_align cs_ev_pos cs_ev_hgt cs_baro_hgt','True')
    checks['vision'+str(i)]=int(field('vehicle_visual_odometry','timestamp_sample') or 0)>0
    for axis in ('pos','vel','hgt'):
        name='estimator_aid_src_gnss_'+axis
        checks[name+str(i)]=field(name,'fused')=='False' or 'never published' in read(name).lower()
failed=[k for k,v in checks.items() if not v]
Path('no_gnss.json').write_text(json.dumps(dict(checks=checks,failed=failed,observations=observations),indent=2))
if sys.argv[1:]==['--before-offboard']:
    # Log the current mode verdict. Commander must pass in OFFBOARD before the normal request.
    if all(field('vehicle_status',k)==v for k,v in [('nav_state','4'),('arming_state','1')]):
        failed=[k for k in failed if not k.startswith('pre_flight_checks_pass')]
if failed:
    stationary=json.loads(Path('result.json').read_text())
    stationary.update(fusion_only_pass=stationary['pass'],reason='GNSS-off admission failed',failed=failed)
    stationary['pass']=False
    Path('result.json').write_text(json.dumps(stationary,indent=2))
print('GNSS-off failures',failed)
sys.exit(int(bool(failed)))
