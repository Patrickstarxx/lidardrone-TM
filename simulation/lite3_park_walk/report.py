"""Audit observed simulation data rather than commanded motion."""
import csv, json, math, sys
from pathlib import Path
path=Path(sys.argv[1])
with path.open() as f:
    data=[{k:float(v) for k,v in r.items()} for r in csv.DictReader(f)]
if len(data)<11040 or not all(abs(d['t']-(i+1)*.001)<1e-7 and all(map(math.isfinite,d.values())) for i,d in enumerate(data[:11040])):
    raise RuntimeError('incomplete, invalid or non-contiguous data')
data=data[:11040]
first,mid,end,stop=data[1999],data[5436],data[-1],data[9039]
moving=data[1999:9040]
def displacement(a,b):
    return math.hypot(b['x']-a['x'], b['y']-a['y'])
def pose(a):
    return {k:a[k] for k in ['t','x','y','z','roll','pitch','yaw']}
legs=['FL','FR','HL','HR']
def mask(a):
    return ''.join(str(int(a[l+'_contact'])) for l in legs)
summary={'samples':len(data),'sample_dt_s':.001,
    'start_pose':pose(first),'mid_pose':pose(mid),'stop_command_pose':pose(stop),'final_pose':pose(end),
    'walking_time_s':round(stop['t']-first['t'],3),'post_stand_s':round(end['t']-stop['t'],3),
    'net_horizontal_m':displacement(first,end),
    'max_abs_roll_deg':math.degrees(max(abs(d['roll']) for d in data)),
    'max_abs_pitch_deg':math.degrees(max(abs(d['pitch']) for d in data)),
    'min_base_z_m':min(d['z'] for d in data),
    'non_foot_contact_samples':sum(int(d['other_contact']) for d in data),
    'max_sole_gap_m':{l:max(d[l+'_z'] for d in moving)-.022 for l in legs},
    'support_samples_FLHR_only':sum(mask(d)=='1001' for d in moving),
    'support_samples_FRHL_only':sum(mask(d)=='0110' for d in moving),
    'final_support_FL_FR_HL_HR':mask(end),
    'last_second_peak_planar_speed_m_s':max(math.hypot(d['vx'],d['vy']) for d in data[-1001:]),
    'last_second_max_planar_excursion_m':max(displacement(data[-1001],d) for d in data[-1001:])}
text=json.dumps(summary,ensure_ascii=False,indent=2)
path.with_name('result.json').write_text(text+'\n')
print(text)

