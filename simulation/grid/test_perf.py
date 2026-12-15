"""CPU counter arithmetic and fail-closed behavior; no ROS dependency."""
from pathlib import Path
import unittest
from unittest.mock import patch

from perf_review import interval
from perf_watch import scope, system


def tick(t):
    p=dict(pid=37,start_ticks=20,cpu_ticks=t*150,main_cpu_ticks=t*96,
           main_schedstat_ns=[0,t*4000000],rss_bytes=1048576,
           io=dict(read_bytes=20*t,write_bytes=10*t),majflt=0)
    return dict(mono_ns=t*10**9,sim_ns=t*100000000,
                sampler_cpu_ns=t*1000000,system=dict(cpu_psi_us=dict(some=500*t)),
                processes={'example':[p]})


class Sampling(unittest.TestCase):
    def test_math(self):
        r=interval(tick(1),tick(2),100)
        self.assertEqual(r['rtf'],.1)
        self.assertEqual(r['sampler_one_core_pct'],.1)
        self.assertEqual(r['cpu_psi_some_pct'],.05)
        p=r['process']['example']
        self.assertEqual((p['cpu_pct'],p['main_pct'],p['main_wait_ms_s']),(150.,96.,4.))
        self.assertEqual((p['rss_mib'],p['read_bytes_s'],p['write_bytes_s']),(1.,20.,10.))
        self.assertIsNone(r['memory_psi_some_pct'])

    def test_pid(self):
        for field in ('pid','start_ticks'):
            b=tick(2)
            b['processes']['example'][0][field]+=1
            self.assertFalse(interval(tick(1),b,100)['process'])
        for streams in ([],tick(2)['processes']['example']*2):
            b=tick(2)
            b['processes']['example']=streams
            self.assertFalse(interval(tick(1),b,100)['process'])

    def test_no_fabrication(self):
        a,b=tick(1),tick(2)
        b['sim_ns']=a['sim_ns']-1
        b['processes']['example'][0]['io']=None
        r=interval(a,b,100)
        self.assertIsNone(r['rtf'])
        self.assertTrue(r['clock_reversed'])
        self.assertIsNone(r['process']['example']['read_bytes_s'])
        with self.assertRaises(ValueError): interval(a,a,100)

    def test_missing(self):
        with patch('perf_watch.read',side_effect=PermissionError()):
            r=system(True)
            self.assertIsNone(r['cpu_psi_us'])
            self.assertIn('cpu_psi_us:PermissionError',r['missing'])

    def test_host_denied(self):
        with patch('perf_watch.Path.cwd',return_value=Path('/tmp')):
            with self.assertRaises(ValueError): scope(Path('/tmp'))


if __name__=='__main__':
    unittest.main()
