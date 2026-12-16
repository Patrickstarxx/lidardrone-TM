"""Offline interface checks. No ROS master or simulator needed."""
from dataclasses import replace
from math import pi
from types import SimpleNamespace as N
import unittest

from .arrival import confirm
from .control import Plan, Pose, Reference, body_command, complete


class Control(unittest.TestCase):
    def setUp(self):
        self.pose = Pose(2., .3, .4, .35, pi/2)
        self.ref = Reference(1, 2., .3, .4, .1, .2, pi/2)
        self.plan = Plan(1, 1.01, 3, tuple(range(-3, 5)), ((0, 0, .35),)*4)

    def test_world_to_body(self):
        a, b, w = body_command(self.ref, self.pose)
        self.assertAlmostEqual(a, .2)
        self.assertAlmostEqual(b, -.1)
        self.assertAlmostEqual(w, 0)

    def test_position_feedback(self):
        a, b, _ = body_command(replace(self.ref, vx=0, vy=0, x=.4, y=.3), self.pose)
        self.assertAlmostEqual(a, -.14)
        self.assertAlmostEqual(b, -.14)

    def test_wrap(self):
        _, _, w = body_command(replace(self.ref, yaw=-pi+.05), replace(self.pose, yaw=pi-.05))
        self.assertAlmostEqual(w, .15)

    def test_ref_and_odom_skew(self):
        with self.assertRaises(ValueError):
            body_command(self.ref, replace(self.pose, stamp=1.))

    def test_end_and_replan(self):
        self.assertFalse(complete(self.plan, self.ref, 2.))
        self.assertTrue(complete(self.plan, self.ref, 2.02))
        with self.assertRaises(ValueError):
            complete(replace(self.plan, traj_id=2), self.ref, 2.02)

    def test_drop_and_clock(self):
        for time, stamp in [(2.02, 1.96), (1.7, 2.), (2.4, 2.), (2.04, 2.03)]:
            with self.subTest(time=time, stamp=stamp), self.assertRaises(ValueError):
                complete(self.plan, replace(self.ref, stamp=stamp), time)

    def test_invalid_plan(self):
        for args in [dict(knots=(0,)*8), dict(points=((0, 0, .4),)*4), dict(degree=2),
                     dict(points=((float("nan"), 0, .35),)*4)]:
            with self.subTest(args=args), self.assertRaises(ValueError):
                replace(self.plan, **args)

    def test_input_contract(self):
        ref = N(header=N(frame_id="world", stamp=N(to_sec=lambda: 2.)), trajectory_flag=1,
                TRAJECTORY_STATUS_READY=1, position=N(x=0, y=0, z=.35), velocity=N(x=.1, y=0, z=0),
                trajectory_id=1, yaw=0.)
        self.assertEqual(Reference.read(ref).vx, .1)
        for obj, key, val in [(ref.velocity, "z", .02), (ref, "yaw", float("nan")),
                              (ref.header, "frame_id", "map"), (ref, "trajectory_flag", 0)]:
            old = getattr(obj, key)
            setattr(obj, key, val)
            with self.assertRaises(ValueError):
                Reference.read(ref)
            setattr(obj, key, old)


class Arrival(unittest.TestCase):
    def setUp(self):
        self.task = dict(goal=(1.2, .3, .35), hold_s=1., min_travel_m=.50, arrival_m=.35)
        self.phase = dict(phase="STOPPED", driver_s=10.)
        self.status = dict(state="stopped", stamp=10.01, epoch=0, held_s=1., support=15,
                           other_contact=False, target=[0]*3, applied=[0]*3)
        self.origin = Pose(1., 0., 0., .35, 0.)
        self.pose = Pose(10.01, 1.2, .3, .35, .2)

    def check_arrival(self, **changes):
        args = dict(task=self.task, origin=self.origin, pose=self.pose, epoch=0, saw_motion=True,
                    phase=self.phase, state=self.status)
        args.update(changes)
        return confirm(**args)

    def test_arrived(self):
        self.assertEqual(self.check_arrival()[1], 0)

    def test_must_have_moved_and_stopped_near_goal(self):
        for args in (dict(saw_motion=False), dict(origin=self.pose),
                     dict(pose=replace(self.pose, x=.7)), dict(pose=replace(self.pose, stamp=9.)),
                     dict(phase=dict(phase="BRAKING")), dict(epoch=1)):
            with self.subTest(args=args), self.assertRaises(ValueError):
                self.check_arrival(**args)

    def test_stop_signal_alone_is_insufficient(self):
        for changed in (dict(state="stopping"), dict(held_s=.99), dict(stamp=9.99), dict(support=7),
                        dict(other_contact=True), dict(target=[.1, 0, 0]), dict(applied=[0, 0, .05])):
            with self.subTest(changed=changed), self.assertRaises(ValueError):
                self.check_arrival(state=dict(self.status, **changed))


if __name__ == "__main__":
    unittest.main()
