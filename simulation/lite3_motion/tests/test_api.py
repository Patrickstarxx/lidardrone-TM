"""Pure Python API tests. No ROS master, C++ build or Gazebo required."""
import math
import unittest
from lite3_motion import Lite3Motion
from lite3_motion.motion import ZERO


class Link:
    def __init__(self):
        self.sim = 1.
        self.wall = 10.
        self.commands = []
        self.live = True
        self.epoch = 0

    def attach(self, tick, close):
        self.tick = tick

    def clock(self):
        return self.sim, self.wall

    def send(self, stamp, v):
        self.commands.append((stamp, v))

    def advance(self, sim, wall=None):
        self.sim += sim
        self.wall += sim if wall is None else wall
        self.tick()

    def ready(self):
        return self.live

    def snapshot(self):
        return {"state": "stopped", "epoch": self.epoch}

    def close(self):
        self.live = False


class TestMotion(unittest.TestCase):
    def setUp(self):
        self.link = Link()
        self.client = Lite3Motion(self.link)

    def test_signed_axes(self):
        for i, name in enumerate(("forward", "backward", "strafe_left", "strafe_right",
                                  "turn_left", "turn_right")):
            v = [0., 0., 0.]
            v[i//2] = .1 if i%2 == 0 else -.1
            action = getattr(self.client, name)
            result = action(.1, duration=.50)
            self.assertEqual(result.state, "applied")
            self.assertEqual(result.target, tuple(v))
            self.assertEqual(self.link.commands[-1][1], tuple(v))
            for bad in (-.1, float("nan"), float("inf"), True, "0.1", None, 10**500):
                self.assertEqual(action(bad).state, "rejected")
                self.assertEqual(self.link.commands[-1][1], ZERO)
            self.assertEqual(action(0).state, "stopping")

    def test_three_axes_and_ratio(self):
        caps = self.client.capabilities()
        self.assertTrue(caps.multi_axis)
        self.assertEqual(caps.frame, "base_link")
        self.assertEqual(self.client.set_velocity(-.04, .05, -.07).target, (-.04, .05, -.07))
        for k in (1, 2, 1e302):
            r = self.client.set_velocity(k*caps.vx, -k*caps.vy, k*caps.wz)
            self.assertEqual(r.state, "limited")
            for v, want in zip(r.target, (caps.vx, -caps.vy, caps.wz)):
                self.assertAlmostEqual(v, want/3)
        r = self.client.turn_right(1e308)
        self.assertTrue(all(math.isfinite(x) for x in r.target))
        self.assertAlmostEqual(r.target[2], -caps.wz)

    def test_immediate_replacement_and_stop(self):
        self.client.forward(.1, duration=3.)
        self.link.advance(.03)
        self.client.strafe_right(.08, duration=.1)
        self.link.advance(.03)
        self.assertEqual(self.link.commands[-1][1], (0., -.08, 0.))
        self.client.stop()
        count = len(self.link.commands)
        self.link.advance(.1)
        self.assertEqual(len(self.link.commands), count)
        self.assertEqual(self.link.commands[-1][1], ZERO)
        self.assertEqual(self.client.status()["last_command"].state, "stopping")

    def test_manual_refresh_does_not_renew_by_itself(self):
        self.client.turn_left(.4, duration=2.)
        self.client.set_velocity(0, -.05, 0)
        count = len(self.link.commands)
        for _ in range(10):
            self.link.advance(.05)
        self.assertEqual(len(self.link.commands), count)

    def test_duration_in_sim_time(self):
        self.client.backward(.1, duration=.1)
        self.link.advance(0, .09)
        self.assertEqual(len(self.link.commands), 1)
        self.link.advance(.03, .01)
        self.assertEqual(self.link.commands[-1][1], (-.1, 0., 0.))
        self.link.advance(.08, .01)
        self.assertEqual(self.link.commands[-1][1], ZERO)
        self.assertEqual(self.client.status()["last_command"].reason, "duration")

    def test_bad_duration_invalidates_the_previous_command(self):
        for value in (0., -.2, .001, math.inf, -math.inf, math.nan, 61, True, "3"):
            self.client.forward(.12, duration=1.)
            self.assertEqual(self.client.backward(.1, value).state, "rejected")
            self.link.advance(.02)
            self.assertEqual(self.link.commands[-1][1], ZERO)

    def test_each_bad_axis_stops_a_live_action(self):
        for i in range(3):
            for bad in (math.inf, -math.inf, math.nan, False, "1", None):
                self.client.forward(.15, duration=1.)
                v = [.04, -.05, .07]
                v[i] = bad
                self.assertEqual(self.client.set_velocity(*v).state, "rejected")
                self.link.advance(.02)
                self.assertEqual(self.link.commands[-1][1], ZERO)

    def test_pause_and_clock_discontinuity(self):
        for sim, wall in ((0, .3), (-.5, .02), (1.1, .02)):
            self.client.forward(.1, duration=3.)
            self.link.advance(sim, wall)
            self.assertEqual(self.link.commands[-1][1], ZERO)
            n = len(self.link.commands)
            self.link.advance(.03)
            self.assertEqual(len(self.link.commands), n)
            self.assertEqual(self.client.forward(.1).state, "applied")

    def test_driver_reset_cancels_without_a_clock_jump(self):
        self.client.backward(.13, duration=3.)
        self.link.advance(.03)
        self.link.epoch += 1
        self.link.advance(.03)
        self.assertEqual(self.link.commands[-1][1], ZERO)
        self.assertEqual(self.client.status()["last_command"].reason, "driver_reset")
        count = len(self.link.commands)
        self.link.advance(.06)
        self.assertEqual(count, len(self.link.commands))

    def test_loss_and_shutdown(self):
        self.client.forward(.1, duration=3.)
        self.link.live = False
        self.link.advance(.03)
        self.assertEqual(self.link.commands[-1][1], ZERO)
        self.assertEqual(self.client.turn_left(.1).state, "rejected")
        self.link.live = True
        self.client.turn_right(.5, duration=1.)
        self.client.close()
        self.client.close()
        self.assertTrue(self.client.status()["closed"])
        self.assertEqual(self.client.forward(.1).state, "rejected")
        self.assertEqual(self.link.commands[-1][1], ZERO)


if __name__ == "__main__":
    unittest.main()
