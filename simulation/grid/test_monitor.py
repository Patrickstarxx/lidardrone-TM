"""Synthetic streams only. No ROS graph, processes or simulator."""
import json
import sys
import unittest

from monitor import MS, NS, OWNER, TOPIC, Monitor


def events(m):
    now = NS
    a=(0.,0.,1.5)
    for i,b in enumerate(m.goals):
        # Uniform 20 ms samples; 4 s per leg.
        n=40 if i%2==0 else 200
        for j in range(200):
            step=max(0,j-200+n)
            velocity=tuple((y-x)/(n*.02) if step else 0. for x,y in zip(a,b))
            p=tuple(x+(y-x)*step/n for x,y in zip(a,b))
            goal=dict(topic=TOPIC,caller=OWNER,stamp=now,frame='world',q=(0.,0.,0.,1.),xyz=b)
            yield dict(clock=now,wall=now,truth=(now,p,velocity),local=(now,p),lio=(now,p),
                       publishers=[OWNER],goals=[goal] if j==0 else [],plan=(i,now,False,True))
            now+=20*MS
        a=b
    for j in range(170):
        yield dict(clock=now,wall=now,truth=(now,a,(0.,0.,0.)),local=(now,a),lio=(now,a),
                   publishers=[OWNER],goals=[],plan=(5,now,True,True))
        now+=20*MS


def replay(case):
    m=Monitor()
    for k,o in enumerate(events(m)):
        if case=='missing' and k==200: o['goals']=[]
        if case=='duplicate' and k==0: o['goals']*=2
        if case=='order' and k==0: o['goals'][0]['xyz']=m.goals[1]
        if case=='late' and k==200: o['goals'][0]['stamp']-=110*MS
        if case=='extra' and k==1250: o['goals']=[{}]
        if case=='bad_pose' and k==5: o['local']=(o['clock'],(float('nan'),0.,0.))
        if case=='handover' and k==200: o['goals'][0]['stamp']-=20*MS
        if case=='handover' and k<200: o['local']=(o['clock'],(0.,0.,1.5))
        if case=='spoof' and k==0: o['goals'][0]['caller']='/other'
        if case=='multi' and k==100: o['publishers'].append('/other')
        if case=='clock' and k==9: o['clock']-=20*MS
        if case=='stalled' and k==5: m.watchdog(o['wall']+NS)
        if case in ('local','lio','truth') and k==10:
            o[case]=(o['clock']-200*MS,*o[case][1:])
        if case in ('outside','collision') and k==100:
            o['truth']=(o['clock'],(11.5,0.,1.5) if case=='outside' else (2.5,-1.6,1.5),(0.,)*3)
        if case=='marker' and k==1010: o['local']=(o['clock'],m.marker)
        if case=='speed' and k>=1200: o['truth']=(o['clock'],m.goals[-1],(.101,0.,0.))
        if case=='inactive' and k>=1200: o['plan']=(5,o['clock'],True,False)
        if case=='spline' and k>=1300: o['plan']=(6,o['clock'],True,True)
        if case=='not_arrived' and k>=1200: o['truth']=(o['clock'],(3.9,.7,1.5),(0.,)*3)
        m.tick(o)
        if m.event: break
    return m.finish()


CASES={'late':'goal age','extra':'extra goal','bad_pose':'invalid vector',
       'handover':'unconfirmed handover','missing':'missing next goal','duplicate':'goal order','order':'goal order',
       'spoof':'source','multi':'publisher set','clock':'clock gap/order','stalled':'clock stalled',
       'local':'local stale','lio':'lio stale','truth':'truth stale','outside':'outside',
       'collision':'clearance','marker':'marker proximity','speed':'incomplete stream',
       'inactive':'incomplete stream','spline':'incomplete stream','not_arrived':'incomplete stream'}


class Audit(unittest.TestCase):
    def test_success_candidate_only(self):
        r=replay('ok')
        self.assertTrue(r['candidate'])
        self.assertEqual(len(r['legs']),6)
        self.assertAlmostEqual(r['min_sampled_clearance_m'],.65)
        self.assertEqual(r['last_hold_s'],3.)
        self.assertFalse(r['flight_ready'])
        self.assertFalse(r['ordered_shutdown_proven'])
        self.assertFalse(r['freeze']['still_stopped'])

    def test_negative_streams(self):
        for name,reason in CASES.items():
            with self.subTest(name=name):
                r=replay(name)
                self.assertFalse(r['candidate'])
                self.assertEqual(r['freeze']['reason'],reason)
                self.assertTrue(r['freeze']['dry_run'])


if __name__=='__main__':
    if sys.argv[1:]==['--report']:
        print(json.dumps(dict(synthetic_only=True, nominal=replay('ok'),
                              faults={k:replay(k)['freeze']['reason'] for k in CASES}),indent=2))
    else:
        unittest.main()
