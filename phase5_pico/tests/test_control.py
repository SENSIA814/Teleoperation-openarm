"""Check the motion gate without creating a ROS context or a motor connection."""
import json
import math
from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import MagicMock, patch

import numpy as np
import pinocchio as pin
from std_msgs.msg import String
from std_srvs.srv import SetBool

from openarm_vr.control import Controller
from openarm_vr.grip import Grips, SPEED
from openarm_vr.follow import Follower, NAMES, SIDES, JOINTS, FINGERS, controllers


def pair(grip=False, b=False, a=False, angle=0., trigger=0.):
    result = []
    for side in SIDES:
        buttons = [dict(pressed=p, value=float(p)) for p in (False, grip, False, False, a, b)]
        buttons[0]['value'] = trigger
        result.append(dict(role='controller', handedness=side, gamepad=dict(buttons=buttons),
                           gripPose=dict(position=dict(x=0., y=0., z=0.),
                                         orientation=dict(x=0., y=0., z=math.sin(angle/2),
                                                          w=math.cos(angle/2)))))
    return dict(devices=result)


class ClutchTest(TestCase):
    def setUp(self):
        model = MagicMock()
        model.fk.return_value = pin.SE3.Identity()
        model.solve.side_effect = lambda s, goal, base: {k: base[k] for k in JOINTS[s]}
        model.bounds = dict.fromkeys(NAMES, (-2., 2.))
        self.f = Follower(model, .5)
        self.q = dict.fromkeys(NAMES, 0.)

    def step(self, **kw):
        hands = controllers(pair(grip=True, **kw))
        changed = self.f.observe(hands)
        _, q, v, active = self.f.propose(self.q, hands, True, .01)
        self.f.commit(q, v, active, True)
        return changed

    def test_b_edge_switches_both_arms_without_jump(self):
        self.step(b=True)
        self.assertEqual(self.f.scale, .5)  # already held at connection
        self.step(b=False)
        self.assertTrue(self.step(b=True, angle=.35))
        self.assertEqual(self.f.scale, 1.)
        for call in self.f.model.solve.call_args_list[-2:]:
            np.testing.assert_allclose(call.args[1].rotation, np.eye(3))
        self.assertFalse(self.step(b=True, angle=.4))
        self.step(b=False)
        self.step(a=True, b=True)
        self.assertEqual(self.f.scale, 1.)
        self.step(b=False)
        self.step(b=True)
        self.assertEqual(self.f.scale, .5)

    def test_wrist_across_half_turn(self):
        for deg in range(0, 231, 10):
            self.step(angle=math.radians(deg))
            goal = self.f.model.solve.call_args.args[1]
            np.testing.assert_allclose(goal.rotation, pin.exp3(np.array([0., 0., math.radians(deg/2)])),
                                       atol=1e-10)


class GateTest(TestCase):
    def setUp(self):
        c = self.c = Controller.__new__(Controller)
        c.mode = 'real'
        c.follow = Follower(None, .5)
        c.start_time = 1.
        c.robot_time = c.controllers_ok = 10.
        c.input_time = c.sequence = 0
        c.session = c.pending = None
        c.home, c.home_done = None, True
        c.blocked, c.tracking_seen, c.last_pause = True, False, ''
        c.iterations = c.ik_ms = c.check_ms = 0
        c.event = MagicMock()
        c.grips, c.finger = Grips(), {}
        c.enabled = False
        c.validity = MagicMock()
        c.arm = {s: MagicMock() for s in SIDES}
        c.actual = dict.fromkeys(NAMES, 0.)
        self.clock = patch('openarm_vr.control.time.monotonic', return_value=10.)
        self.now = self.clock.start()
        self.addCleanup(self.clock.stop)
        self.frame(1)

    def frame(self, seq, session='one', **inputs):
        data = dict(**pair(**inputs), received_monotonic=9.9 + .01*seq,
                    sequence=seq, session_id=session)
        self.c.on_input(String(data=json.dumps(data)))

    def arm(self):
        return self.c.enable(SetBool.Request(data=True), SetBool.Response()).success

    def disconnect(self):
        self.assertTrue(self.c.enable(SetBool.Request(data=False), SetBool.Response()).success)
        self.assertFalse(self.c.enabled)

    def report(self):
        from pathlib import Path
        from tempfile import TemporaryDirectory
        with TemporaryDirectory() as directory:
            self.c.log_dir = Path(directory)
            self.c.status = MagicMock()
            with patch.object(self.c, 'show'):
                self.c.publish_status()
            return json.loads(self.c.status.publish.call_args.args[0].data)

    def stage(self):
        f = MagicMock()
        f.done.return_value = False
        self.c.pending = (9.98, 9.95, 9.96, self.c.actual, {}, ['right'], {}, [f])
        return f

    def test_preview_no_first_pair_or_unready_robot_cannot_start(self):
        self.c.mode = 'preview'
        self.assertFalse(self.arm())
        self.c.mode = 'real'
        self.c.tracking_seen = False
        self.assertFalse(self.arm())
        self.frame(2)
        self.c.controllers_ok = 0.
        self.assertFalse(self.arm())

    def test_pc_switch_with_held_buttons_waits_for_neutral(self):
        self.frame(2, trigger=.15)
        self.assertTrue(self.arm())
        self.assertTrue(self.c.blocked)
        self.frame(3, grip=True)
        self.frame(4, a=True)
        self.assertIsNone(self.c.home)
        self.assertTrue(self.c.blocked)
        self.frame(5)
        self.assertFalse(self.c.blocked)

    def test_click_during_timeout_then_recover_without_second_click(self):
        self.now.return_value = self.c.robot_time = 10.25
        self.c.tick()
        self.assertTrue(self.report()['ready'])
        self.assertTrue(self.arm())
        status = self.report()
        self.assertTrue(status['enabled'] and status['tracking_hold'])
        self.assertFalse(status['connected'] or status['ready'])
        self.assertEqual(status['robot_mode'], 'HOLD')
        self.frame(31, grip=True, trigger=.8)
        self.c.tick()
        self.assertTrue(self.c.blocked)
        self.frame(32)
        self.assertFalse(self.report()['tracking_hold'])
        self.assertTrue(self.c.enabled)
        self.assertFalse(self.c.follow.refs)
        self.assertFalse(self.c.grips.engaged)

    def test_release_and_reconnect_drop_pending_solutions(self):
        self.assertTrue(self.arm())
        self.frame(2, grip=True)
        f = self.stage()
        self.frame(3)
        self.c.validity.remove_pending_request.assert_called_once_with(f)
        self.assertIsNone(self.c.pending)
        self.assertTrue(self.c.enabled)
        self.frame(4, grip=True)
        self.stage()
        self.frame(5, session='two', grip=True)
        self.assertTrue(self.c.enabled and self.c.blocked)
        self.assertIsNone(self.c.pending)
        self.frame(6, session='two')
        self.assertFalse(self.c.blocked)
        self.c.arm['right'].publish.assert_not_called()

    def test_late_frames_and_lost_tracking(self):
        self.assertTrue(self.arm())
        self.frame(2, grip=True)
        self.frame(2, grip=True)
        self.assertTrue(self.c.enabled and self.c.blocked)
        self.frame(3)
        self.assertFalse(self.c.blocked)
        self.stage()
        self.now.return_value = self.c.robot_time = 10.25
        self.c.tick()
        self.assertTrue(self.c.enabled and self.c.blocked)
        self.assertIn('200 ms', self.c.last_pause)
        self.assertFalse(self.c.hands)
        self.assertIsNone(self.c.pending)
        self.now.return_value = self.c.robot_time = self.c.controllers_ok = 70.
        self.c.tick()
        self.assertTrue(self.c.enabled and self.c.blocked)
        self.frame(6009)
        self.assertTrue(self.c.enabled and not self.c.blocked)

    def test_gap_detected_by_input_before_tick_discards_old_target(self):
        self.assertTrue(self.arm())
        self.frame(2, grip=True)
        self.c.follow.refs['left'] = object()
        self.c.grips.engaged.add('left')
        pending = self.stage()
        self.now.return_value = self.c.robot_time = 10.3
        self.frame(38, grip=True, trigger=.8, a=True)
        self.c.tick()
        self.c.validity.remove_pending_request.assert_called_once_with(pending)
        self.assertTrue(self.c.enabled and self.c.blocked)
        self.assertFalse(self.c.follow.refs or self.c.grips.engaged or self.c.home)
        self.frame(39)
        self.assertFalse(self.c.blocked)

    def test_pose_jump_holds_until_release_and_pc_disconnect_wins(self):
        self.assertTrue(self.arm())
        self.frame(2, grip=True)
        self.stage()
        self.frame(3, grip=True, angle=1.2)
        self.assertIn('跳变', self.c.last_pause)
        self.assertTrue(self.c.enabled and self.c.blocked)
        self.assertIsNone(self.c.pending)
        self.frame(4, grip=True)
        self.assertTrue(self.c.blocked)
        self.frame(5)
        self.assertTrue(self.c.enabled and not self.c.blocked)
        self.partial(6, 9.96)
        self.disconnect()
        self.frame(7, session='new')
        self.frame(8, session='new', grip=True, trigger=.7)
        self.assertFalse(self.c.enabled)
        for pub in self.c.arm.values():
            pub.publish.assert_not_called()

    def partial(self, seq, stamp):
        data = dict(**pair(grip=True, trigger=.7), received_monotonic=stamp,
                    sequence=seq, session_id='one')
        data['devices'].pop()
        self.c.on_input(String(data=json.dumps(data)))

    def test_missing_hand_suspends_without_reusing_anchors_or_queued_commands(self):
        self.assertTrue(self.arm())
        self.frame(2, grip=True, trigger=.75)
        self.c.follow.refs['left'] = object()
        self.c.grips.engaged.add('left')
        pending = self.stage()
        self.partial(3, 9.93)
        self.c.tick()
        self.assertTrue(self.c.enabled and self.c.blocked)
        self.c.validity.remove_pending_request.assert_called_once_with(pending)
        self.assertFalse(self.c.follow.refs)
        self.assertFalse(self.c.grips.engaged)
        self.frame(4, grip=True, trigger=.75)
        self.c.tick()
        self.assertTrue(self.c.enabled and self.c.blocked)
        self.frame(5)
        self.assertTrue(self.c.enabled)
        self.assertFalse(self.c.blocked)
        self.assertFalse(self.c.last_pause)
        for pub in self.c.arm.values():
            pub.publish.assert_not_called()

    def test_partial_packets_keep_output_blocked_until_both_hands_return(self):
        self.assertTrue(self.arm())
        self.partial(2, 9.94)
        self.now.return_value = 10.08
        self.partial(3, 10.07)
        self.c.tick()
        self.assertTrue(self.c.enabled)
        self.now.return_value = 10.115
        self.c.tick()
        self.assertTrue(self.c.enabled and self.c.blocked)
        self.frame(20)
        self.assertTrue(self.c.released())
        self.assertTrue(self.c.enabled and not self.c.blocked)
        self.assertEqual(self.c.last_pause, "")

    def test_tracking_gap_cannot_delay_robot_fault(self):
        self.assertTrue(self.arm())
        self.partial(2, 9.93)
        self.c.robot_time = 0.
        self.c.tick()
        self.assertTrue(self.c.enabled and self.c.blocked)
        self.assertIn("关节反馈", self.report()['message'])
        self.frame(3)
        self.assertTrue(self.c.blocked)
        self.c.robot_time = 10.
        self.frame(4, grip=True, a=True)
        self.assertTrue(self.c.blocked)
        self.assertIsNone(self.c.home)
        self.frame(5)
        self.assertFalse(self.c.blocked)

    def test_scene_rejection_and_timeout_do_not_publish(self):
        self.assertTrue(self.arm())
        self.frame(2, grip=True)
        self.c.get_logger = MagicMock()
        for valid in (False, True):
            f = self.stage()
            f.done.return_value = True
            f.result.return_value = SimpleNamespace(valid=valid, contacts=[])
            self.now.return_value = 10.1 if valid else 10.
            self.c.tick()
            self.assertTrue(self.c.enabled and self.c.blocked)
            self.assertIsNone(self.c.pending)
            self.assertFalse(self.c.follow.command)
            for pub in self.c.arm.values():
                pub.publish.assert_not_called()
            if not valid:
                self.now.return_value = 10.
                self.frame(3)
                self.assertFalse(self.c.blocked)
                self.frame(4, grip=True)

    def test_trigger_before_enable_only_changes_visual_fingers(self):
        self.frame(2, trigger=.75)
        self.c.preview = MagicMock()
        self.c.visual_joints = MagicMock()
        self.c.get_clock = MagicMock()
        from builtin_interfaces.msg import Time
        self.c.get_clock.return_value.now.return_value.to_msg.return_value = Time()
        self.c.show(self.c.actual)
        visual = json.loads(self.c.preview.publish.call_args.args[0].data)['positions']
        for n in FINGERS.values():
            self.assertAlmostEqual(visual[n], .033)
            self.assertEqual(self.c.actual[n], 0.)
        for pub in self.c.arm.values():
            pub.publish.assert_not_called()

    def left_only_request(self):
        from rclpy.task import Future
        c = self.c
        c.finger = {s: MagicMock() for s in SIDES}
        c.show = MagicMock()
        c.get_logger = MagicMock()
        c.iterations = 0
        self.assertTrue(self.arm())
        self.frame(2, trigger=.9)
        c.hands['right'].trigger = 0.
        checks = []
        def check(_):
            checks.append(Future())
            return checks[-1]
        c.scene_check = check
        self.now.return_value = 10.01
        c.tick()
        self.assertTrue(c.pending)
        self.assertGreaterEqual(len(checks), 2)
        return checks

    def test_left_only_publishes_once_when_last_scene_check_completes(self):
        checks = self.left_only_request()
        c = self.c
        work = c.pending
        for future in reversed(checks[1:]):
            future.set_result(SimpleNamespace(valid=True))
        c.finger['left'].publish.assert_not_called()
        checks[0].set_result(SimpleNamespace(valid=True))
        self.assertIsNone(c.pending)
        c.finish_left(work)  # a late callback for that same batch
        c.finger['left'].publish.assert_called_once()
        c.finger['right'].publish.assert_not_called()
        self.assertEqual(c.grips.sent['left'], 1)

    def test_left_completion_after_pause_never_publishes(self):
        checks = self.left_only_request()
        self.disconnect()
        for future in checks:
            future.set_result(SimpleNamespace(valid=True))
        self.c.finger['left'].publish.assert_not_called()

    def test_recovery_discards_old_gripper_work_and_needs_new_squeeze(self):
        checks = self.left_only_request()
        c = self.c
        c.grips.held['left'] = c.actual[FINGERS['left']] = .022
        self.now.return_value = c.robot_time = 10.3
        c.tick()
        self.assertTrue(c.enabled and c.blocked)
        old = list(checks)
        self.frame(36, grip=True, trigger=.9)
        c.tick()
        self.frame(37)
        c.tick()
        for future in old:
            future.set_result(SimpleNamespace(valid=True))
        self.assertFalse(c.blocked or c.grips.engaged)
        self.assertEqual(c.grips.held['left'], .022)
        c.finger['left'].publish.assert_not_called()
        self.frame(38, trigger=.9)
        c.hands['right'].trigger = 0.
        self.now.return_value = 10.31
        c.tick()
        for future in checks[len(old):]:
            future.set_result(SimpleNamespace(valid=True))
        c.finger['left'].publish.assert_called_once()
        self.assertGreater(c.grips.held['left'], .022)
        c.finger['right'].publish.assert_not_called()

    def test_new_grip_after_gap_starts_from_last_command_and_new_pose(self):
        c = self.c
        model = c.follow.model = MagicMock()
        model.fk.return_value = pin.SE3.Identity()
        model.bounds = dict.fromkeys(NAMES, (-2., 2.))
        model.solve.side_effect = lambda s, goal, base: {k: base[k] for k in JOINTS[s]}
        c.show = MagicMock()
        c.scene_check = MagicMock()
        c.scene_check.return_value.done.return_value = True
        c.scene_check.return_value.result.return_value.valid = True
        self.assertTrue(self.arm())
        self.frame(2, grip=True)
        c.follow.command[JOINTS['left'][0]] = .25
        c.follow.velocity[JOINTS['left'][0]] = .6
        c.follow.refs['left'] = (pin.SE3.Identity(), pin.SE3.Identity())
        self.now.return_value = c.robot_time = 10.3
        c.tick()
        self.frame(36, grip=True, angle=2.)
        c.tick()
        self.frame(37, angle=2.)
        c.tick()
        self.assertFalse(c.follow.velocity or c.follow.refs)
        c.arm['left'].publish.assert_not_called()
        self.frame(38, grip=True, angle=2.)
        self.now.return_value = 10.31
        c.tick()
        self.now.return_value = 10.32
        c.tick()
        c.arm['left'].publish.assert_called_once()
        self.assertAlmostEqual(c.arm['left'].publish.call_args.args[0].data[0], .25)
        for call in model.solve.call_args_list:
            np.testing.assert_allclose(call.args[1].rotation, np.eye(3), atol=1e-10)

    def test_left_completion_after_reverse_never_publishes(self):
        checks = self.left_only_request()
        self.frame(3, trigger=0.)
        for future in checks:
            future.set_result(SimpleNamespace(valid=True))
        self.c.finger['left'].publish.assert_not_called()

    def test_left_completion_after_failed_scene_check_holds(self):
        checks = self.left_only_request()
        for i, future in enumerate(checks):
            future.set_result(SimpleNamespace(valid=i != 0, contacts=[]))
        self.c.finger['left'].publish.assert_not_called()
        self.assertTrue(self.c.enabled and self.c.blocked)

    def test_left_completion_after_feedback_timeout_never_publishes(self):
        checks = self.left_only_request()
        self.c.robot_time -= .3
        for future in checks:
            future.set_result(SimpleNamespace(valid=True))
        self.c.finger['left'].publish.assert_not_called()
        self.c.tick()
        self.assertTrue(self.c.enabled and self.c.blocked)

    def test_reversed_trigger_during_scene_check_is_not_reported_as_sent(self):
        c = self.c
        c.finger = {s: MagicMock() for s in SIDES}
        c.show = MagicMock()
        c.iterations = 0
        self.assertTrue(self.arm())
        self.frame(2, trigger=.8)
        candidate = c.actual.copy()
        moves = c.grips.propose(c.hands, c.actual, c.actual.copy(), candidate, .01)
        f = MagicMock()
        f.done.return_value = f.result.return_value.valid = True
        c.pending = (9.98, 9.95, 9.96, candidate, {}, [], moves, [f])
        self.frame(3, trigger=0.)
        self.assertTrue(c.finish(10.))
        self.assertEqual(c.iterations, 0)
        self.assertFalse(c.grips.held)
        self.assertFalse(c.grips.engaged)
        c.show.assert_not_called()
        for s in SIDES:
            c.finger[s].publish.assert_not_called()
            self.assertEqual(c.grips.sent[s], 0)
            self.assertAlmostEqual(c.grips.live_peak[s], .8)

    def test_unpublished_pickup_does_not_bypass_right_trigger_threshold(self):
        c = self.c
        c.grips = Grips(ReadyAndFingerTest.urdf)
        c.finger = {s: MagicMock() for s in SIDES}
        c.show = MagicMock()
        self.assertTrue(self.arm())
        c.actual[FINGERS['right']] = .022
        c.grips.held['right'] = .044
        self.frame(2, trigger=.8)
        c.hands['left'].trigger = 0.
        candidate = c.actual.copy()
        moves = c.grips.propose(c.hands, c.actual, {}, candidate, .01)
        self.assertEqual(set(moves), {'right'})
        f = MagicMock()
        f.done.return_value = f.result.return_value.valid = True
        c.pending = (9.98, 9.95, 9.96, candidate, {}, [], moves, [f])
        self.frame(3, trigger=.3)
        c.hands['left'].trigger = 0.
        self.assertTrue(c.finish(10.))
        self.assertFalse(c.grips.engaged)
        self.assertFalse(c.grips.propose(c.hands, c.actual, {}, {}, .01))
        c.finger['right'].publish.assert_not_called()
        self.assertEqual(c.grips.held['right'], .044)

    def test_second_reversal_during_scene_check_cancels_rebased_step(self):
        c = self.c
        c.finger = {s: MagicMock() for s in SIDES}
        c.show = MagicMock()
        self.assertTrue(self.arm())
        self.frame(2, trigger=0.)
        c.grips.engaged.update(SIDES)
        for s in SIDES:
            c.actual[FINGERS[s]] = .022
            c.grips.held[s] = .044
        candidate = c.actual.copy()
        moves = c.grips.propose(c.hands, c.actual, {}, candidate, .01)
        self.assertEqual(set(moves), set(SIDES))
        f = MagicMock()
        f.done.return_value = f.result.return_value.valid = True
        c.pending = (9.98, 9.95, 9.96, candidate, {}, [], moves, [f])
        # 75% is above feedback but still below the old 100% command.
        self.frame(3, trigger=.75)
        self.assertTrue(c.finish(10.))
        for s in SIDES:
            c.finger[s].publish.assert_not_called()
            self.assertEqual(c.grips.held[s], .044)

    def test_right_a_keeps_switch_and_pc_can_stop_return(self):
        self.assertTrue(self.arm())
        self.frame(2, grip=True, trigger=.5)
        pending = self.stage()
        self.frame(3, grip=True, trigger=.5, a=True)
        self.c.validity.remove_pending_request.assert_called_once_with(pending)
        self.assertTrue(self.c.enabled and self.c.blocked)
        home = self.c.home
        self.assertIsNotNone(home)
        self.frame(4, a=True)
        self.assertIs(home, self.c.home)
        self.frame(5)
        self.assertTrue(self.c.blocked)
        self.disconnect()
        self.assertIsNone(self.c.home)
        self.assertFalse(self.arm())
        self.frame(6, a=True)
        self.assertIsNotNone(self.c.home)
        self.assertFalse(self.c.enabled)

    def test_completed_return_preserves_either_pc_setting(self):
        for enabled, seq in ((False, 2), (True, 6)):
            if enabled:
                self.assertTrue(self.arm())
            self.frame(seq, a=True)
            self.c.home.tick = MagicMock(return_value=True)
            self.c.tick()
            self.assertTrue(self.c.blocked and self.c.home_done)
            self.frame(seq+1, grip=True, trigger=.8)
            self.assertTrue(self.c.blocked)
            self.frame(seq+2)
            self.assertFalse(self.c.blocked)
            self.assertEqual(self.c.enabled, enabled)

    def test_missing_hand_during_return_cancels_motion_until_fresh_a(self):
        self.assertTrue(self.arm())
        self.frame(2, a=True)
        check = MagicMock()
        check.done.return_value = False
        self.c.home.pending.append(check)
        self.partial(3, 9.93)
        self.c.validity.remove_pending_request.assert_called_once_with(check)
        self.frame(4, a=True)
        self.assertIsNone(self.c.home)
        self.assertTrue(self.c.enabled and self.c.blocked)
        self.frame(5)
        self.c.tick()
        self.assertFalse(self.c.home_done)
        self.assertTrue(self.report()['tracking_hold'])
        self.frame(6, a=True)
        self.assertIsNotNone(self.c.home)
        self.assertTrue(self.c.enabled)

    def test_a_held_on_connection_or_in_preview_never_moves(self):
        self.frame(2, session='new', a=True)
        self.frame(3, session='new', a=True)
        self.assertIsNone(self.c.home)
        self.c.mode = 'preview'
        self.frame(4, session='new')
        self.frame(5, session='new', a=True)
        self.assertIsNone(self.c.home)
        for pub in self.c.arm.values():
            pub.publish.assert_not_called()

    def test_lost_controller_during_a_cancels_trajectory(self):
        self.frame(2, a=True)
        self.assertIsNotNone(self.c.home)
        self.c.get_logger = MagicMock()
        self.now.return_value = 10.23
        self.c.robot_time = 10.23
        self.c.tick()
        self.assertIsNone(self.c.home)
        self.assertFalse(self.c.enabled)
        for pub in self.c.arm.values():
            pub.publish.assert_not_called()

    def test_manual_pause_during_startup_removes_preflight_requests(self):
        from openarm_vr.home import Home
        self.c.home_done = False
        self.c.home = Home(10., startup=True)
        future = MagicMock()
        future.done.return_value = False
        self.c.scene_check = MagicMock(return_value=future)
        self.c.tick()
        self.assertTrue(self.c.home.pending)
        self.c.enable(SetBool.Request(data=False), SetBool.Response())
        self.assertIsNone(self.c.home)
        self.c.validity.remove_pending_request.assert_called_with(future)
        self.c.tick()
        for pub in self.c.arm.values():
            pub.publish.assert_not_called()

    def test_preflight_rejects_later_collision_before_first_move(self):
        from openarm_vr.home import Home
        self.c.home_done = False
        self.c.home = Home(10., startup=True)
        self.c.get_logger = MagicMock()
        def checked(q):
            f = MagicMock()
            f.done.return_value = True
            f.result.return_value = SimpleNamespace(valid=q[JOINTS['right'][3]] < 1.2)
            return f
        self.c.scene_check = checked
        for _ in range(14):
            self.c.tick()
        self.assertIsNone(self.c.home)
        self.assertFalse(self.c.home_done)
        self.assertIn('MoveIt', self.c.message)
        for pub in self.c.arm.values():
            pub.publish.assert_not_called()


class ReadyAndFingerTest(TestCase):
    # Two opposite linkage directions, each with a different measured stroke.
    urdf = """<robot><ros2_control><hardware>
        <param name="left_closed">-0.104</param><param name="left_open">-1.160</param>
        <param name="right_closed">0.078</param><param name="right_open">1.153</param>
        </hardware></ros2_control></robot>"""

    def test_stalled_fingers_reach_trigger_targets_despite_timer_jitter(self):
        for dt in (.01, .0101, .02, .025):
            g = Grips(self.urdf)
            actual = {n: .022 for n in FINGERS.values()}
            hands = controllers(pair(trigger=1.))
            # Pick up at the current opening before testing a closing stroke.
            hands['right'].trigger = .5
            g.propose({'right': hands['right']}, actual, {}, {}, dt)
            self.assertIn('right', g.engaged)
            hands['right'].trigger = 0.
            for _ in range(60):
                candidate = actual.copy()
                for s in g.propose(hands, actual, actual.copy(), candidate, dt):
                    q = candidate[FINGERS[s]]
                    self.assertLessEqual(abs(q - g.held.get(s, .022)), dt * SPEED[s] + 1e-12)
                    g.commit(s, q)
            self.assertAlmostEqual(g.held['left'], .044)
            self.assertAlmostEqual(g.held['right'], 0.)
            self.assertFalse(g.propose(hands, actual, {}, {}, dt))
            hands['left'].trigger, hands['right'].trigger = 0., 1.
            reverse = {}
            self.assertEqual(set(g.propose(hands, actual, {}, reverse, dt)), set(SIDES))
            self.assertAlmostEqual(reverse[FINGERS['left']], .022 - dt * SPEED['left'])
            self.assertAlmostEqual(reverse[FINGERS['right']], .022 + dt * SPEED['right'])

    def test_real_right_first_squeeze_and_reconnect_never_start_by_closing(self):
        g = Grips(self.urdf)
        n = FINGERS['right']
        hand = controllers(pair())['right']
        actual = {n: .022}
        for start in (.022, .044):
            g.held['right'] = start
            g.reset()
            for hand.trigger in (0., .06, .30, .499):
                candidate = {}
                self.assertFalse(g.propose({'right': hand}, actual, {}, candidate, .01))
                self.assertEqual(candidate[n], start)
                self.assertNotIn('right', g.engaged)
                self.assertAlmostEqual(g.status({}, actual, 0.)['right']['pickup_pct'], 50.)
            hand.trigger = .8
            candidate = {}
            self.assertIn('right', g.propose({'right': hand}, actual, {}, candidate, .01))
            self.assertAlmostEqual(candidate[n], .022 + .0016)
            self.assertNotIn('right', g.engaged)
            g.commit('right', candidate[n])
            self.assertNotIn('pickup_pct', g.status({}, actual, 0.)['right'])
        # Retain the full 0% target after engagement, including from 100%.
        for end in (1., 0., 1.):
            hand.trigger = end
            for _ in range(150):
                candidate = {}
                if g.propose({'right': hand}, actual, {}, candidate, .01):
                    g.commit('right', candidate[n])
                    actual[n] = candidate[n]
            self.assertAlmostEqual(actual[n], end * .044)
        g.reset()
        self.assertFalse(g.propose({'right': hand}, actual, {}, {}, .01))
        self.assertIn('right', g.engaged)

    def test_right_ramp_eases_only_while_opening_at_displayed_zero(self):
        g = Grips(self.urdf)
        hands = controllers(pair(trigger=1.))
        n = FINGERS['right']
        g.held['right'] = .0024
        g.engaged.add('right')
        for actual, trigger, step in [(0., 1., .0008), (.0001, 1., .0016), (0., 0., -.0024)]:
            hands['right'].trigger = trigger
            candidate = {}
            g.propose({'right': hands['right']}, {n: actual}, {}, candidate, .01)
            self.assertAlmostEqual(candidate[n] - g.held['right'], step)
        g.held['right'] = .004
        for _ in range(50):
            hands['right'].trigger = 1.
            candidate = {}
            g.propose({'right': hands['right']}, {n: 0.}, {}, candidate, .01)
            g.commit('right', candidate[n])
        self.assertAlmostEqual(g.held['right'], .044)

    def test_calibrated_grippers_overcome_simulated_starting_friction(self):
        g = Grips(self.urdf)
        q = dict.fromkeys(FINGERS.values(), 0.)
        for trigger, expected in [(1., .044), (0., 0.)]:
            hands = controllers(pair(trigger=trigger))
            moving = set()
            for _ in range(160):
                candidate = q.copy()
                for s in g.propose(hands, q, q.copy(), candidate, .0101):
                    n = FINGERS[s]
                    g.commit(s, candidate[n])
                    span = 1.056 if s == 'left' else 1.075
                    # Assumed static friction, using the quantized MIT Kp.
                    if abs(candidate[n] - q[n]) * span / .044 * (24 * 500 / 4095) >= .18:
                        moving.add(s)
                    if s in moving:
                        q[n] = candidate[n]
            for n in q:
                self.assertAlmostEqual(q[n], expected)

    def test_lag_and_trigger_history_survive_short_presses(self):
        g = Grips(self.urdf)
        hands = controllers(pair(trigger=1.))
        g.observe(hands, False)
        hands['left'].trigger = .65
        hands['right'].trigger, hands['right'].index_pressed = 0., True
        g.observe(hands, True)
        actual = dict.fromkeys(FINGERS.values(), 0.)
        candidate = {}
        for s in g.propose(hands, actual, {}, candidate, .01):
            g.commit(s, candidate[FINGERS[s]])
        self.assertEqual(g.engaged, {'left'})
        g.held['left'] = .004
        self.assertFalse(g.status(hands, actual, 1.)['left']['lagging'])
        self.assertTrue(g.status(hands, actual, 1.6)['left']['lagging'])
        actual[FINGERS['left']] = .001
        self.assertFalse(g.status(hands, actual, 1.7)['left']['lagging'])
        g.reset()
        state = g.status({}, {}, 3.)
        self.assertIsNone(state['left']['feedback_pct'])
        self.assertFalse(state['left']['engaged'])
        self.assertEqual(state['left']['peak'], 1.)
        self.assertEqual(state['left']['live_peak'], .65)
        self.assertEqual(state['right']['pressed_without_value'], 1)

    def test_grips_use_full_calibrated_interval(self):
        from openarm_vr.grip import opening
        self.assertEqual([opening(v) for v in (-1., 0., .5, 1., 2.)],
                         [0., 0., .022, .044, .044])

    def test_quintic_limits_and_preserved_fingers(self):
        from openarm_vr.home import Home, READY
        q = dict.fromkeys(NAMES, 0.)
        q[FINGERS['left']] = .035
        q[FINGERS['right']] = .007
        h = Home(1., True)
        h.begin(q, {JOINTS['left'][1]: -.45}, 1.)
        self.assertEqual(h.sample(0.)[JOINTS['left'][1]], -.45)
        for n, value in READY.items():
            self.assertEqual(h.sample(1.)[n], value)
            d = abs(h.origin[n] - value)
            self.assertLessEqual(1.875*d/h.seconds, .40000001)
            self.assertLessEqual(10/math.sqrt(3)*d/h.seconds**2, .50000001)
        for snapshot in h.samples:
            for name in FINGERS.values():
                self.assertEqual(snapshot[name], q[name])

    def test_index_independent_of_clutches_and_no_unsolicited_close(self):
        g = Grips()
        q = dict.fromkeys(NAMES, 0.)
        q[FINGERS['left']] = .008
        q[FINGERS['right']] = .022
        hands = controllers(pair())
        self.assertFalse(g.propose(hands, q, q.copy(), q.copy(), .01))
        hands['left'].trigger = .8
        goal = q.copy()
        self.assertEqual(set(g.propose(hands, q, q.copy(), goal, .01)), {'left'})
        self.assertAlmostEqual(goal[FINGERS['left']], .01056)
        self.assertEqual(goal[FINGERS['right']], .022)
        g.commit('left', goal[FINGERS['left']])
        hands['left'].trigger = 0.
        result = goal.copy()
        self.assertTrue(g.propose(hands, goal, goal.copy(), result, .01))
        self.assertLess(result[FINGERS['left']], goal[FINGERS['left']])
        g.reset()
        self.assertFalse(g.propose(hands, goal, goal.copy(), goal.copy(), .01))

    def test_return_to_measured_opening_cancels_old_stalled_target(self):
        g = Grips(self.urdf)
        g.held = {'left': .044, 'right': 0.}
        g.engaged.update(SIDES)
        actual = dict.fromkeys(FINGERS.values(), .022)
        base, candidate = {}, {}
        changes = g.propose(controllers(pair(trigger=.5)), actual, base, candidate, .01)
        self.assertEqual(set(changes), set(SIDES))
        self.assertEqual(candidate, actual)
        self.assertEqual(base, {FINGERS[s]: g.held[s] for s in SIDES})

    def test_double_speed_in_both_directions_with_unchanged_endpoints(self):
        g = Grips(self.urdf)
        q = dict.fromkeys(FINGERS.values(), 0.)
        for trigger, end in [(1., .044), (0., 0.)]:
            hands = controllers(pair(trigger=trigger))
            arrival = {}
            for i in range(1, 115):
                candidate = q.copy()
                for s in g.propose(hands, q, q.copy(), candidate, .01):
                    n = FINGERS[s]
                    g.commit(s, candidate[n])
                    q[n] = candidate[n]
                    if abs(q[n] - end) < 1e-8:
                        arrival[s] = i
            self.assertEqual(arrival, {'left': 18, 'right': 28})

    def test_simulated_stalled_fingers_also_reach_full_reference(self):
        g = Grips()
        q = dict.fromkeys(NAMES, 0.)
        for _ in range(100):
            updated = q.copy()
            for side in g.propose(controllers(pair(trigger=1.)), q, q.copy(), updated, .01):
                g.commit(side, updated[FINGERS[side]])
        self.assertEqual(set(g.held), set(SIDES))
        for value in g.held.values():
            self.assertAlmostEqual(value, .044)
