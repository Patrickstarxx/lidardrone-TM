"""Offline regression checks. No ROS, no simulator and no command publishers."""
import csv
import json
import math
from pathlib import Path
import sys
from scene import finished, CENTER, SIZE, START, GOAL, TOL, RADIUS, MARGIN, LIMIT, block, values, clearance


def require(condition, reason):
    if not condition:
        raise ValueError(reason)


def geometry_tests():
    near = (5.90,-.08,1.5)
    require(finished(12,9.96,10,near), 'valid final sample')
    require(not finished(12,9.2,10,near), 'premature loss')
    require(not finished(9.99,9.96,10,near), 'still executing')
    require(not finished(12,9.96,10,START), 'wrong endpoint')
    require(values(block, 'pose')[3:] == (0,0,0), 'box must be axis aligned')
    require(SIZE == values(block, 'link/visual/geometry/box/size'), 'collision differs from visual')
    require(clearance(START) > MARGIN and clearance(GOAL) > MARGIN, 'unsafe endpoints')
    require(clearance(tuple((a+b)/2 for a,b in zip(START,GOAL))) < 0, 'straight route is open')
    require(math.isclose(clearance((2.5,0,1.5)), -RADIUS), 'box face')
    require(math.isclose(clearance((2.2,-.9,1.5)), .5-RADIUS), 'box corner')
    require(math.isclose(clearance((3,.25,5)), 1-RADIUS), 'above obstacle')


def read_track(folder, name, report):
    with (folder/(name+'.csv')).open() as stream:
        rows = list(csv.reader(stream))
    require(rows[0] == ['elapsed_s','x','y','z','clearance_m'], 'CSV schema')
    track = []
    minimum = math.inf
    for row in rows[1:]:
        t,x,y,z,c = map(float,row)
        require(all(map(math.isfinite,(t,x,y,z,c))), 'nonfinite sample')
        require(0 <= t <= LIMIT and (not track or 0 < t-track[-1][0] <= .5), 'time or gap')
        p = x,y,z
        require(c >= MARGIN and math.isclose(c,clearance(p)), 'clearance')
        minimum = min(minimum,c)
        track.append((t,p))
    require(len(track) == report[name+'_samples'] and len(track)>1, 'sample count')
    require(math.dist(track[0][1][:2],START[:2]) <= .2, 'start')
    require(any(abs(p[0]-CENTER[0]) <= SIZE[0]/2 and
                abs(p[1]-CENTER[1]) >= SIZE[1]/2+RADIUS+MARGIN for _,p in track), 'no lateral detour')
    key = 'min_clearance_m' if name=='actual' else 'planned_min_clearance_m'
    require(math.isclose(report[key],minimum), 'minimum differs from report')
    print(name, 'samples',len(track),'min clearance',round(minimum,4))
    return track


def verify(folder):
    report = json.loads((folder/'result.json').read_text())
    require(report['pass'] is True and report['stage']=='arrived','mission did not pass')
    actual = read_track(folder,'actual',report)
    planned = read_track(folder,'planned',report)
    t,end = actual[-1]
    require(math.isclose(t,report['elapsed_s']), 'elapsed time')
    require(math.isclose(math.dist(end,GOAL),report['arrival_error_m']), 'arrival error')
    require(math.dist(planned[-1][1],GOAL)<=TOL/2 and planned[-1][0] <= t, 'plan endpoint')
    require(0 <= report['end_gap_s'] <= .15, 'trajectory stopped early')
    require(any(ts <= t-1 and math.dist(p,GOAL)<=TOL for ts,p in actual), 'short hold')
    require(all(math.dist(p,GOAL)<=TOL for ts,p in actual if ts>=t-1), 'unstable hold')
    print('PASS',folder)


if __name__ == '__main__':
    geometry_tests()
    if len(sys.argv)==1:
        print('PASS geometry only')
    for arg in sys.argv[1:]:
        verify(Path(arg))
