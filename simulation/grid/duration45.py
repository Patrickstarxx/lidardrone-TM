"""Read /clock only; no service clients, requests, or control output."""
import json
from pathlib import Path
import time
import rospy

spec=json.loads(Path('duration45.json').read_text())
rospy.init_node('duration_observer')
start=time.monotonic()
previous=0
while not rospy.is_shutdown():
    now=rospy.Time.now().to_sec()
    if now<previous or time.monotonic()-start>spec['watchdog_wall_s']:
        raise SystemExit('time reversed or wall limit reached')
    previous=now
    if now>=spec['sim_clock_target_s']:
        break
    time.sleep(.025)
Path('duration_stop.json').write_text(json.dumps(
    dict(sim_s=previous,watcher_wall_s=time.monotonic()-start),indent=2))
if previous<spec['sim_clock_target_s']:
    raise SystemExit('no valid endpoint')
