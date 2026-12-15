import unittest
from pathlib import Path
import subprocess
import json
import csv
import hashlib
import os
from types import SimpleNamespace as Obj
from unittest.mock import patch, MagicMock
from hold_replay import GAP, StopMonitor, score, replay, ns, Window


def good(n):
    return (n*GAP, .35, .10, True)


class HoldTest(unittest.TestCase):
    def test_boundary(self):
        self.assertTrue(score(map(good, range(31)))['sampled_hold'])
        self.assertFalse(score(map(good, range(30)))['sampled_hold'])

    def test_interruptions(self):
        for reason in [(.351, .1, True), (.35, .101, True), (.35, .1, False)]:
            rows = list(map(good, range(40)))
            rows[20] = (20*GAP, *reason)
            self.assertFalse(score(rows)['sampled_hold'])

    def test_gap(self):
        rows = list(map(good, range(31)))
        rows[-1] = (30*GAP+1, .35, .10, True)
        self.assertEqual(score(rows)['together_s'], 2.9)

    def test_duplicates(self):
        self.assertEqual(score([good(1)]*100)['together_s'], 0.)

    def test_reject(self):
        for rows in ([], [good(2), good(1)], [(0, .1, float('nan'), True)]):
            with self.assertRaises(ValueError):
                score(rows)


class MonitorTest(unittest.TestCase):
    def test_counters(self):
        mon = StopMonitor()
        for i in range(51):
            mon.update(i*GAP, 1, i, True, True, .35, .11 if i < 20 else .10)
            self.assertEqual(mon.ready, i == 50)
        self.assertEqual(mon.metrics['first_inside_sim_s'], 0.)
        self.assertEqual(mon.metrics['stop_candidate_sim_s'], 5.)

    def test_stale_gap_reset(self):
        for change in ['out', 'fast', 'active', 'complete', 'plan', 'gap']:
            mon = StopMonitor()
            for i in range(40):
                if change == 'gap' and i == 19:
                    continue
                bad = lambda k: change == k and i == 19
                mon.update(i*GAP, 2 if change=='plan' and i>=19 else 1,
                           i, not bad('complete'), not bad('active'),
                           .351 if bad('out') else .35, .101 if bad('fast') else .1)
            self.assertFalse(mon.ready, change)
            self.assertLess(mon.metrics['longest_s'], 3., change)

    def test_duplicates_are_not_samples(self):
        mon = StopMonitor()
        for i in range(61):
            mon.update(i*GAP//2, 1, i//2, True, True, .35, .10)
            self.assertEqual(mon.ready, i==60)
            self.assertEqual(mon.metrics['current_s'], i//2/10)
        mon.update(31*GAP,1,30,True,True,.35,.10)
        self.assertFalse(mon.ready)
        mon.update(31*GAP+1,1,30,True,True,.35,.10)
        self.assertEqual(mon.metrics['current_s'],0)
        mon.update(32*GAP,1,31,True,True,.35,.10)
        self.assertFalse(mon.ready)

    def test_invalid_poll_or_replan_while_duplicated(self):
        for fault in ('replan','active','complete','far','fast'):
            mon=StopMonitor()
            for i in range(30):
                mon.update(i*GAP,1,i,True,True,.35,.10)
            plan = 2 if fault=='replan' else 1
            mon.update(29*GAP+1,plan,29,fault!='complete',fault!='active',
                       .36 if fault=='far' else .35,.11 if fault=='fast' else .10)
            mon.update(30*GAP,plan,30,True,True,.35,.10)
            self.assertFalse(mon.ready)
            self.assertEqual(mon.metrics['current_s'],0)

    def test_duplicate_clock_rollback(self):
        mon=StopMonitor()
        mon.update(0,1,1,True,True,.35,.10)
        mon.update(10,1,1,True,True,.35,.10)
        with self.assertRaises(ValueError):
            mon.update(9,1,1,True,True,.35,.10)
        with self.assertRaises(ValueError):
            mon.update(11,1,0,True,True,.35,.10)

    def test_absent_or_invalid(self):
        mon = StopMonitor()
        self.assertFalse(mon.ready)
        mon.update(GAP, 1, 0, True, True, .35, .1)
        for bad in [(0, 1, 1, True, True, .35, .1), (2*GAP, 1, 1, True, True, .35, float('nan'))]:
            with self.assertRaises(ValueError):
                mon.update(*bad)

    def test_launch_parser_only(self):
        # Never run the launcher: extract only its preflight argument parser.
        src = (Path(__file__).resolve().parents[1]/'launch/run_original.sh').read_text()
        start = src.index('  export D_SCENE=')
        end = src.index('  base=', start)
        parser = 'set -e'+chr(10)+src[start:end]+'echo "$D_FULL:$D_VERIFY_STOP:$D_NOGNSS:$D_ZERO_FCU"'
        base = '--scene indoor --wide --no-gnss '
        for flags, expected in [
                (base+'--full-mission --script-start', '1:0:1:0'),
                (base+'--full-mission --verify-stop --script-start', '1:1:1:0'),
                (base+'--full-mission --verify-stop', None),
                (base+'--zero-fcu-bias --full-mission --verify-stop --script-start', '1:1:1:1'),
                (base+'--zero-fcu-bias --full-mission --verify-stop', None),
                (base+'--zero-fcu-bias --full-mission --script-start', '1:0:1:1'),
                ('--scene indoor --wide --full-mission --verify-stop --script-start', None),
                (base+'--verify-stop --script-start', None)]:
            res = subprocess.run(['bash','-c',parser,'test',*flags.split()],
                                 env={'D_VERIFY_STOP':'1'}, capture_output=True, text=True)
            self.assertEqual(res.returncode, 0 if expected else 2, flags)
            self.assertEqual(res.stdout.strip(), expected or '')


@unittest.skipUnless(os.environ.get('IRIS_HOLD_RUN'), 'optional private XC7QU3hC record')
class RecordedRegression(unittest.TestCase):
    def test_duplicate_poll_regression(self):
        # The callback wall time was not recorded. Infer repeats solely for
        # this archived fixture, never substitute this proxy into live checks.
        path=Path(os.environ['IRIS_HOLD_RUN'])
        trace=path/'terminal.csv'
        self.assertEqual(hashlib.sha256(trace.read_bytes()).hexdigest(),
                         '477671f4cd30cb319d65ac0c87ec2e8d6ceac71d8a32943395fe90d0d64e8486')
        old=Window()
        fixed=StopMonitor()
        key=source=None
        repeats=rows=maxgap=0
        with trace.open() as fp:
            for r in csv.DictReader(fp):
                if r['complete']!='True':
                    self.assertEqual(rows,0)
                    continue
                rows+=1
                stamp=ns(r['sim_s'])
                pair=r['error_m'],r['speed_mps']
                fresh=key!=pair
                if fresh:
                    if source is not None:
                        maxgap=max(maxgap,stamp-source)
                    source=stamp
                else:
                    repeats+=1
                key=pair
                error,speed=map(float,pair)
                active=r['nav_mode']=='1' and r['velocity_enabled']=='True'
                old.update(stamp, fresh and active and error<=.35 and speed<=.10)
                fixed.update(stamp,15,source,True,active,error,speed)
        self.assertEqual((rows,repeats,maxgap),(1082,382,ns(.064)))
        recorded=json.loads((path/'result.json').read_text())
        self.assertEqual(old.best,ns(recorded['stop_monitor']['longest_s']))
        self.assertEqual(old.best,ns(.352))
        self.assertEqual(fixed.window.best,ns(25.432))
        self.assertTrue(fixed.ready)
        self.assertEqual(fixed.metrics['stop_candidate_sim_s'],59.816)
        out=replay(path)
        self.assertEqual(out['together_s'],25.452)
        self.assertTrue(out['sampled_hold'])
        self.assertFalse(out['trial_hold_pass'])


class ReplayTest(unittest.TestCase):
    def test_synthetic_evidence(self):
        manifest = dict(full_mission=True,launch='--no-gnss --full-mission --verify-stop',
                        variant='wide',scene='indoor',goal=[9,0,1.5],start_s=0,verify_stop=True)
        result = dict(goal=manifest['goal'],elapsed_s=3,stage='stop_candidate',
                      stop_monitor=dict(stop_candidate_sim_s=3),reason='pending',
                      messages={'ego/planning/bspline from /delivery_sim/ego':1},
                      freeze=dict(still_stopped=True),min_clearance_m=.20,planned_min_clearance_m=.20)
        result['pass']=False
        def stamp(i):
            return Obj(to_nsec=lambda: i*GAP)
        def point(i):
            m=Obj(header=Obj(stamp=stamp(i),frame_id='world'),child_frame_id='base_link',
                  pose=Obj(pose=Obj(position=Obj(x=9,y=0,z=1.5))),
                  twist=Obj(twist=Obj(linear=Obj(x=.1,y=0,z=0))))
            return ('/evaluation/truth',m,None)
        monitor=[dict(sim_s=i/10,mode='OFFBOARD',armed='True',mask='0',vx=0,vy=0,vz=0,
                      caller='/delivery_sim/cxr_egoctrl_v1',complete='True',velocity_enabled='True',
                      nav_mode='1',held_s=i/10) for i in range(31)]
        def read(path):
            return json.dumps(manifest if path.name=='manifest.json' else result)
        bag=MagicMock()
        events=[('/delivery_sim/ego/planning/bspline',None,stamp(0))]+[point(i) for i in range(31)]
        with patch.dict('sys.modules',{'rosbag':bag}), patch.object(Path,'read_text',read), patch(
                'hold_replay.read_csv',return_value=monitor):
            messages=bag.Bag.return_value.__enter__.return_value.read_messages
            messages.return_value=events
            self.assertTrue(replay(Path('synthetic'))['trial_hold_pass'])
            result['freeze']['still_stopped']=False
            self.assertFalse(replay(Path('synthetic'))['trial_hold_pass'])
            result['freeze']['still_stopped']=True
            messages.return_value=events[:15]+events[16:]
            self.assertFalse(replay(Path('synthetic'))['trial_hold_pass'])
            messages.return_value=events[:1]
            with self.assertRaises(ValueError):
                replay(Path('synthetic'))


if __name__ == '__main__':
    unittest.main()
