"""Synthetic, ordered observation audit. No ROS, control output or OS signals."""
import json
import math
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
SIM = HERE.parent
OWNER = '/delivery_sim/offb_NAV'
TOPIC = '/delivery_sim/goal'
NS = 10**9
MS = 10**6


def vector(v):
    if (not isinstance(v, (list, tuple)) or len(v) != 3 or
            not all(type(x) in (int, float) and math.isfinite(x) for x in v)):
        raise ValueError('invalid vector')
    return tuple(v)


def point(row):
    return vector([row['pose']['position'][k] for k in 'xyz'])


def geometry():
    scene = json.loads((SIM/'worlds/indoor.json').read_text())
    changes = json.loads((SIM/'launch/wide.json').read_text())
    boxes = scene['obstacles']+[scene['floor']]
    for box in boxes:
        box.update(changes.get(box['name'], {}))
    return boxes


def margin(p, b):
    q = [abs(x-y)-s/2 for x,y,s in zip(p,b['center_m'],b['size_m'])]
    return math.sqrt(sum(max(0.,a)**2 for a in q))+min(0., max(q))-.35


def freeze(reason):
    """Same argument as the existing private freeze; do not import or invoke it."""
    return dict(reason=reason, dry_run=True, still_stopped=False)


def require(condition, message):
    if not condition:
        raise ValueError(message)


class Monitor:
    """One tick per synthetic /clock advance plus independent wall watchdog calls."""
    def __init__(self):
        rows = yaml.safe_load((HERE/'wide.yaml').read_text())
        require([r['header']['frame_id'] for r in rows]==['world']*6+['invalid'], 'bad fixture')
        self.goals = list(map(point, rows[:-1]))
        self.marker = point(rows[-1])
        self.boxes = geometry()
        self.legs = []
        self.last = {}
        self.start = self.last_wall = self.window = self.spline = None
        self.held_ns = 0
        self.min_margin = None
        self.event = None

    def stop(self, reason):
        if not self.event:
            self.event = freeze(reason)

    def watchdog(self, wall):
        if type(wall) is not int or wall < 0:
            self.stop('wall stamp')
        elif self.last_wall is not None and not 0 <= wall-self.last_wall <= 500*MS:
            self.stop('clock stalled')

    def tick(self, obs):
        if self.event:
            return
        try:
            self.watchdog(obs['wall'])
            if not self.event:
                self.observe(obs)
        except (ValueError, TypeError, KeyError, IndexError, OverflowError) as err:
            self.stop(str(err))

    def observe(self, o):
        now = o['clock']
        require(type(now) is int and now>0, 'bad clock')
        self.last_wall = o['wall']
        if self.start is None:
            self.start = now
        require(now-self.start <= 120*NS, 'mission deadline')
        for field, gap in [('clock',40), ('truth',30), ('local',150), ('lio',160)]:
            t = now if field=='clock' else o[field][0]
            require(type(t) is int and t>0 and 0 <= now-t <= gap*MS, field+' stale')
            if field in self.last:
                dt = t-self.last[field]
                require(0 <= dt <= gap*MS and (field!='clock' or dt>0), field+' gap/order')
                if not dt:
                    require(o[field]==self.last[field+'_data'], field+' changed at identical time')
            self.last[field] = t
            self.last[field+'_data'] = o[field]
        require(o['publishers']==[OWNER], 'publisher set')
        t,p,v = o['truth']
        p, v = vector(p), vector(v)
        loc = vector(o['local'][1])
        vector(o['lio'][1])
        d = min(margin(p,b) for b in self.boxes)
        self.min_margin = d if self.min_margin is None else min(d,self.min_margin)
        # Also reject a point wholly outside the closed room.
        require(-1.8<p[0]<10.8 and -3.8<p[1]<3.8 and 0<p[2]<4, 'outside')
        require(d >= .20, 'clearance')
        if self.legs:
            leg = self.legs[-1]
            leg['min_m'] = min(leg['min_m'],d)
            if math.dist(loc,self.goals[len(self.legs)-1]) <= .20:
                leg.setdefault('near_local_ns',o['local'][0])
        for g in o['goals']:
            i=len(self.legs)
            require(i < len(self.goals), 'extra goal')
            require(g['topic']==TOPIC and g['caller']==OWNER, 'source')
            require(type(g['stamp']) is int and 0 <= now-g['stamp'] <= 100*MS, 'goal age')
            require(g['frame']=='world' and tuple(g['q'])==(0.,0.,0.,1.), 'frame/quaternion')
            require(math.dist(vector(g['xyz']),self.goals[i]) < .001, 'goal order')
            if i:
                prior=self.legs[-1]
                require(prior['sent_ns']<g['stamp'], 'goal stamp order')
                require(prior.get('near_local_ns',now+1)<=g['stamp'], 'unconfirmed handover')
            self.legs.append(dict(index=i+1, sent_ns=g['stamp'], min_m=d))
        if not self.legs:
            require(now-self.start<=10*NS,'no first goal')
            return
        leg=self.legs[-1]
        if len(self.legs)<len(self.goals):
            require(now-leg['sent_ns']<=30*NS,'leg timeout')
            require(now-leg.get('near_local_ns',now)<=500*MS, 'missing next goal')
            return
        require(math.dist(loc,self.marker)>.35, 'marker proximity')
        require(math.dist(p,self.marker)>.35, 'marker proximity')
        spline, stamp, complete, active = o['plan']
        require(type(spline) is int and type(stamp) is int and stamp<=now, 'plan metadata')
        if spline!=self.spline:
            self.spline=spline
            self.window=None
        error=math.dist(p,self.goals[-1])
        speed=math.hypot(*v)
        eligible=(complete is True and active is True and stamp>=leg['sent_ns']
                  and 'near_local_ns' in leg and error<=.35 and speed<=.10)
        if not eligible:
            self.window=None
        elif self.window is None:
            self.window=t
        self.held_ns=0 if self.window is None else t-self.window
        if self.held_ns>=3*NS:
            leg.update(error_m=error,speed_mps=speed)
            self.stop('synthetic hold candidate')

    def finish(self):
        if not self.event:
            self.stop('incomplete stream')
        return dict(legs=self.legs, min_sampled_clearance_m=self.min_margin,
                    last_hold_s=self.held_ns/NS, freeze=self.event,
                    candidate=self.event['reason']=='synthetic hold candidate',
                    ordered_shutdown_proven=False, flight_ready=False)
