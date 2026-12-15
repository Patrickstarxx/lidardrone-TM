"""Read-only terminal score for the isolated indoor Iris trial; never publish."""
import csv
import json
import math
from pathlib import Path
import sys

NS = 10**9
GAP = NS // 10
GOAL = (9, 0, 1.5)


def ns(s):
    return round(float(s) * NS)


def xyz(v):
    return v.x, v.y, v.z


class Window:
    def __init__(self):
        self.start = self.last = None
        self.best = 0

    def update(self, stamp, eligible):
        if self.last is not None:
            if stamp < self.last:
                raise ValueError('clock reversed')
            if stamp - self.last > GAP:
                self.start = None
        self.last = stamp
        if not eligible:
            self.start = None
        elif self.start is None:
            self.start = stamp
        else:
            self.best = max(self.best, stamp-self.start)


class StopMonitor:
    """Provisional ModelStates observation. No ROS interfaces or control output."""
    def __init__(self):
        self.window = Window()
        self.spline = self.model_time = self.tick = None
        self.metrics = dict(longest_s=0., current_s=0.)
        self.ready = False

    def update(self, stamp, spline, model_time, complete, active, error, speed):
        if not all(math.isfinite(x) and x >= 0 for x in (model_time, error, speed)):
            raise ValueError('invalid observation')
        if self.tick is not None and (stamp < self.tick or model_time < self.model_time):
            raise ValueError('clock reversed')
        fresh = self.model_time is None or model_time > self.model_time
        if self.spline != spline:
            self.window.start = None
        self.tick, self.spline, self.model_time = stamp, spline, model_time
        if complete and fresh and error <= .35:
            self.metrics.setdefault('first_inside_sim_s',stamp/NS)
        valid = complete and active and error <= .35 and speed <= .10
        # An observer poll is not a new Gazebo sample. Never extend the
        # window on a duplicate, but keep it until the true sample gap expires.
        if fresh:
            self.window.update(stamp, valid)
        elif not valid or stamp-self.window.last > GAP:
            self.window.start = None
        duration = 0 if self.window.start is None else self.window.last-self.window.start
        self.metrics.update(longest_s=self.window.best/NS, current_s=duration/NS)
        self.ready = fresh and duration >= 3*NS
        if self.ready:
            self.metrics.setdefault('stop_candidate_sim_s', stamp/NS)


def score(rows):
    radius, slow, both = Window(), Window(), Window()
    distances, speeds = [], []
    maximum_gap = 0
    first_stop = None
    for stamp, error, speed, valid in rows:
        if not all(math.isfinite(x) and x >= 0 for x in (error, speed)):
            raise ValueError('invalid truth')
        if both.last is not None:
            maximum_gap = max(maximum_gap, stamp - both.last)
        radius.update(stamp, valid and error <= .35)
        slow.update(stamp, valid and speed <= .10)
        both.update(stamp, valid and error <= .35 and speed <= .10)
        if both.best >= 3*NS and first_stop is None:
            first_stop = stamp/NS
        if valid:
            distances.append(error)
            speeds.append(speed)
    if not distances:
        raise ValueError('missing terminal observations')
    return dict(samples=len(distances), nearest_m=min(distances), final_m=distances[-1],
                min_speed_mps=min(speeds), final_speed_mps=speeds[-1],
                radius_s=radius.best/NS, slow_s=slow.best/NS, together_s=both.best/NS,
                max_gap_s=maximum_gap/NS, first_stop_sim_s=first_stop, sampled_hold=both.best >= 3*NS)


def read_csv(path):
    with path.open() as fp:
        return list(csv.DictReader(fp))


def replay(path):
    import rosbag
    manifest = json.loads((path/'manifest.json').read_text())
    result = json.loads((path/'result.json').read_text())
    if not (manifest['full_mission'] and '--no-gnss' in manifest['launch']
            and manifest['variant'] == 'wide' and manifest['scene'] == 'indoor'
            and tuple(manifest['goal']) == tuple(result['goal']) == GOAL):
        raise ValueError('unexpected mission')
    end = ns(manifest['start_s']) + min(60*NS, ns(result['elapsed_s']))
    commands = {ns(c['sim_s']): c for c in read_csv(path/'commands.csv')}
    trace = read_csv(path/'terminal.csv')
    times = [ns(row['sim_s']) for row in trace]
    if any(a >= b for a, b in zip(times, times[1:])):
        raise ValueError('nonmonotonic monitor')
    truth = []
    plans = []
    topic = '/delivery_sim/ego/planning/bspline'
    with rosbag.Bag(str(path/'moving.bag')) as bag:
        for name, m, received in bag.read_messages(topics=['/evaluation/truth', topic]):
            if name == topic:
                plans.append(received.to_nsec())
                continue
            if m.header.frame_id != 'world' or m.child_frame_id != 'base_link':
                raise ValueError('unexpected truth frames')
            truth.append((m.header.stamp.to_nsec(), math.dist(xyz(m.pose.pose.position), GOAL),
                          math.hypot(*xyz(m.twist.twist.linear))))
    if not plans or len(plans) != result['messages']['ego/planning/bspline from /delivery_sim/ego']:
        raise ValueError('incomplete planning evidence')
    # Ignore earlier completed splines. A bad monitor row between truth samples
    # invalidates the interval even when the next row is healthy again.
    idx = -1
    healthy = False
    rows = []
    for stamp, error, speed in truth:
        if not plans[-1] <= stamp <= end:
            continue
        ok = True
        while idx+1 < len(times) and times[idx+1] <= stamp:
            idx += 1
            row = trace[idx]
            cmd = commands.get(times[idx])
            if idx and times[idx]-times[idx-1] > GAP:
                ok = False
            healthy = bool(cmd and cmd['mode'] == 'OFFBOARD' and cmd['armed'] == 'True'
                           and cmd['caller'] == '/delivery_sim/cxr_egoctrl_v1'
                           and int(cmd['mask']) & 0x38 == 0
                           and all(math.isfinite(float(cmd[k])) for k in ('vx','vy','vz'))
                           and row['complete'] == row['velocity_enabled'] == 'True'
                           and row['nav_mode'] == cmd['nav_mode'] == '1' and times[idx] >= plans[-1])
            ok = ok and healthy
        valid = idx >= 0 and healthy and ok and stamp-times[idx] <= GAP
        rows.append((stamp, error, speed, valid))
    out = score(rows)
    legacy = next((float(r['sim_s']) for r in trace if float(r['held_s'])>=1),None)
    candidate = result['pass']
    if manifest.get('verify_stop'):
        candidate = (result.get('stage') == 'stop_candidate' and legacy is not None
                     and result['stop_monitor'].get('stop_candidate_sim_s') is not None)
    out.update(run=path.name, recorded_reason=result['reason'], historical_pass=result['pass'],
               legacy_arrival_sim_s=legacy,
               trial_hold_pass=bool(out['sampled_hold'] and candidate
                                    and result['freeze']['still_stopped']
                                    and result['min_clearance_m'] >= .20
                                    and result['planned_min_clearance_m'] >= .20))
    return out


if __name__ == '__main__':
    if len(sys.argv) == 1:
        raise SystemExit('expected one or more integration run directories')
    if sys.argv[1] == '--require-pass':
        if len(sys.argv) != 3:
            raise SystemExit('expected exactly one run')
        try:
            out = replay(Path(sys.argv[2]))
        except Exception as exc:
            out = dict(trial_hold_pass=False, error=str(exc))
        print(json.dumps(out, allow_nan=False))
        sys.exit(0 if out['trial_hold_pass'] else 1)
    for arg in sys.argv[1:]:
        print(json.dumps(replay(Path(arg)), allow_nan=False))
