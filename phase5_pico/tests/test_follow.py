"""Offline WebXR clutch and V1.0 kinematics checks. No ROS graph or hardware."""

import math
import os
from pathlib import Path
import runpy
import sys
import unittest
from unittest.mock import patch

import numpy as np
import pinocchio as pin
import yaml

from openarm_vr.follow import Follower, JOINTS, NAMES, SIDES, controllers, filter_step, relative_pose
from openarm_vr.preview_ik import PreviewIK


def device(side="right", x=.3, grip=True, trigger=.25):
    return dict(role="controller", handedness=side,
                gripPose=dict(position=dict(x=x, y=-.2, z=1.),
                              orientation=dict(x=0., y=0., z=0., w=1.)),
                gamepad=dict(buttons=[dict(value=trigger), dict(pressed=grip)]))


def hands(*devices):
    return controllers(dict(devices=list(devices)))


class InputTest(unittest.TestCase):
    def test_ros_coordinates_xyzw_buttons_and_missing_pose(self):
        right = device()
        right["gripPose"]["orientation"].update(z=.8, w=.8)
        left = device("left", grip=False, trigger=0.)
        pair = hands(dict(role="head"), right, left)
        self.assertEqual(set(pair), set(SIDES))
        self.assertFalse(pair["left"].grip)
        self.assertTrue(pair["right"].grip)
        self.assertEqual(pair["right"].trigger, .25)
        np.testing.assert_allclose(pair["right"].pose.translation, [.3, -.2, 1.])
        np.testing.assert_allclose(pair["right"].pose.rotation @ [1., 0., 0.], [0., 1., 0.], atol=1e-12)
        left.pop("gripPose")
        right["gamepad"]["buttons"].pop()
        self.assertEqual(hands(left, right), {})

    def test_invalid_devices_and_scale(self):
        zero_quat = device()
        zero_quat["gripPose"]["orientation"]["w"] = 0.
        for entries in [(device(), device()), (device(x=math.nan),), (device(x=11.),),
                        (device(grip=1),), (device(trigger=-.01),), (device(trigger=math.inf),),
                        (zero_quat,)]:
            with self.subTest(entries=entries), self.assertRaises(ValueError):
                hands(*entries)
        for scale in [0., -.5, 1.01, math.nan]:
            with self.assertRaises(ValueError):
                Follower(None, scale)

    def test_relative_motion_uses_world_axes_and_scales_rotation(self):
        # Noncommuting orientations distinguish world-frame from local-frame rotation.
        start = pin.SE3(pin.exp3(np.array([.7, 0., 0.])), np.array([.2, -.1, 1.]))
        robot = pin.SE3(pin.exp3(np.array([0., -.6, 0.])), np.array([.1, -.3, .4]))
        yaw = np.array([0., 0., .4])
        delta = np.array([.03, -.02, .01])
        now = pin.SE3(pin.exp3(yaw) @ start.rotation, start.translation + delta)
        for scale in (.5, 1.):
            goal = relative_pose(now, start, robot, scale)
            np.testing.assert_allclose(goal.translation, robot.translation + scale * delta)
            np.testing.assert_allclose(goal.rotation, pin.exp3(scale * yaw) @ robot.rotation, atol=1e-12)

    def test_tracking_jump_only_while_gripped(self):
        follow = Follower(None, 1.)
        tilted = device()
        tilted["gripPose"]["orientation"].update(y=.8, w=.6)
        for bad in [device(x=.43), tilted]:
            follow.reset()
            follow.observe(hands(device()))
            with self.assertRaises(ValueError):
                follow.observe(hands(bad))
            self.assertTrue(follow.observe({}))
            self.assertTrue(follow.observe(hands(bad)))


class FilterTest(unittest.TestCase):
    def test_speed_acceleration_and_direction(self):
        for direction in (-1, 1):
            q = velocity = 0.
            for _ in range(120):
                p, v = filter_step(q, velocity, 3. * direction, .01, (-3., 3.))
                self.assertLessEqual(abs(v - velocity), .01 + 1e-12)
                self.assertLessEqual(abs(v), 1.)
                self.assertAlmostEqual(p - q, v * .01)
                q, velocity = p, v
            self.assertAlmostEqual(velocity, direction)

    def test_no_overshoot_or_further_outward_travel(self):
        for q, v, target, expected in [(.99, .9, 2., 1.), (.5, .8, .501, .501),
                                       (-.03, -.1, -.2, -.03), (1.03, .1, 2., 1.03)]:
            self.assertEqual(filter_step(q, v, target, .02, (0., 1.)), (expected, 0.))
        self.assertGreater(filter_step(-.03, 0., .2, .01, (0., 1.))[0], -.03)


class V10Test(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        from launch import LaunchContext

        prefix = Path(__file__).resolve().parents[2] / "phase4_hm/install"
        launch = prefix / "share/openarm_bimanual_moveit_config/launch/hm_v10.launch.py"
        search = os.pathsep.join([str(prefix), os.environ.get("AMENT_PREFIX_PATH", "")])
        # Expand only the installed model. LaunchContext normally opens a log file.
        with patch.dict(os.environ, AMENT_PREFIX_PATH=search), patch.object(sys, "path", sys.path.copy()), \
                patch("launch.logging.get_logger"):
            hm = runpy.run_path(str(launch))
            context = LaunchContext()
            context.launch_configurations.update(confirm="false", gravity_scale="0")
            gains = yaml.safe_load((hm["MODEL"] / "config/arm/hm_control_gains.yaml").read_text())
            xml = hm["_hm_description"](context, "read_only", gains)
        cls.model = PreviewIK(xml)

    def setUp(self):
        self.q = dict.fromkeys(NAMES, 0.)
        for side, j2 in zip(SIDES, (-.8, .8)):
            self.q[JOINTS[side][1]] = j2
            self.q[JOINTS[side][3]] = 1.2

    def test_link7_fk_and_nearby_ik_both_sides(self):
        for side, sign in zip(SIDES, (1, -1)):
            with self.subTest(side=side):
                neutral = self.model.fk(side, dict.fromkeys(NAMES, 0.))
                np.testing.assert_allclose(neutral.translation, [0., sign * .1535, .262], atol=1e-5)
                np.testing.assert_allclose(neutral.rotation, np.diag([1., -1., -1.]), atol=1e-5)
                names = JOINTS[side]
                target = self.q.copy()
                for j, step in [(0, .025), (3, .04), (6, -.03)]:
                    target[names[j]] += step
                goal = self.model.fk(side, target)
                solved = self.model.solve(side, goal, self.q)
                self.assertEqual(set(solved), set(names))
                for name, angle in solved.items():
                    lo, hi = self.model.bounds[name]
                    self.assertTrue(lo <= angle <= hi)
                    self.assertLessEqual(abs(angle - self.q[name]), .180001)
                reached = self.model.fk(side, solved)
                self.assertLess(np.linalg.norm(reached.translation - goal.translation), 1e-4)
                self.assertLess(np.linalg.norm(pin.log3(goal.rotation @ reached.rotation.T)), 1e-3)

    def test_preview_cannot_commit_live_commands(self):
        f = Follower(self.model, .5)
        for x in (.3, .33):
            pair = hands(device(x=x), device("left", grip=False))
            f.observe(pair)
            base, goal, vel, active = f.propose(self.q, pair, False, .01)
            self.assertEqual(active, ["right"])
            self.assertEqual(vel, {})
            self.assertEqual([goal[k] for k in JOINTS["left"]], [base[k] for k in JOINTS["left"]])
            f.commit(goal, vel, active, False)
        self.assertEqual(set(f.preview), set(JOINTS["right"]))
        self.assertGreater(max(abs(v - self.q[n]) for n, v in f.preview.items()), .001)
        self.assertFalse(f.command)
        f.observe(hands(device(grip=False)))
        self.assertFalse(f.preview)

    def test_release_regrip_uses_last_committed_target_even_with_feedback_lag(self):
        f = Follower(self.model, .5)
        for x in [.3] + [.33] * 10:
            pair = hands(device(x=x), device("left"))
            f.observe(pair)
            previous = f.command.copy()
            _, goal, vel, active = f.propose(self.q, pair, True, .01)
            self.assertEqual(f.command, previous)
            f.commit(goal, vel, active, True)
        latched = f.command.copy()
        self.assertGreater(max(abs(v - self.q[n]) for n, v in latched.items()), .001)
        f.observe(hands(device(x=.6, grip=False), device("left")))
        self.assertEqual(set(f.refs), {"left"})
        self.assertEqual(set(f.velocity), set(JOINTS["left"]))
        for reset in (False, True):
            if reset:
                f.reset()
            new = hands(device(x=.6), device("left"))
            f.observe(new)
            _, goal, vel, active = f.propose(self.q, new, True, .01)
            self.assertEqual(set(active), set(SIDES))
            self.assertEqual({k: goal[k] for k in latched}, latched)
            self.assertTrue(all(vel[k] == 0. for k in JOINTS["right"]))

    def test_nonfinite_feedback_and_ik_rejected(self):
        bad = {**self.q, JOINTS["right"][0]: math.nan}
        with self.assertRaises(ValueError):
            self.model.solve("right", pin.SE3.Identity(), bad)
        f = Follower(self.model, 1.)
        with patch.object(self.model, "solve", return_value=bad), self.assertRaises(ValueError):
            f.propose(self.q, hands(device()), True, .01)
        self.assertFalse(f.command)


if __name__ == "__main__":
    unittest.main()
