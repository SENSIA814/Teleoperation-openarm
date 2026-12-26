"""Exercise the PICO panel without initializing ROS or opening a desktop window."""

import json
import os
import unittest
from unittest.mock import MagicMock, patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
from PyQt5 import QtCore, QtGui, QtWidgets
from std_msgs.msg import String
from std_srvs.srv import SetBool
from openarm_vr.panel import Panel


class PanelTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])

    def build(self, mode):
        self.node = MagicMock()
        self.node.create_client.return_value.service_is_ready.return_value = True
        self.panel = Panel(self.node, "https://192.0.2.1:4443", mode)
        self.panel.timer.stop()
        self.addCleanup(self.panel.deleteLater)

    def report(self, **changes):
        status = dict(connected=True, ready=True, enabled=False, simulation=True,
                      robot_mode="HOLD", grips={"left": False, "right": False},
                      triggers={"left": 0.0, "right": 0.0})
        status.update(changes)
        self.panel.on_status(String(data=json.dumps(status)))
        self.panel.refresh()

    def test_preview_has_no_write_endpoint(self):
        self.build("preview")
        self.report()
        self.panel.request(True)
        self.panel.request(False)
        self.assertFalse(self.panel.start.isEnabled())
        self.node.create_client.assert_not_called()

    def test_ready_and_mode_guard(self):
        self.build("simulate")
        self.assertFalse(self.panel.start.isEnabled())
        self.node.create_client.assert_called_once_with(SetBool, "/openarm/vr/enable")
        for condition in (dict(ready=False), dict(connected=False, ready=False), dict(enabled=True),
                          dict(simulation=False), dict(simulation=None)):
            self.report(**condition)
            self.assertFalse(self.panel.start.isEnabled())
            self.panel.request(True)
        self.panel.client.call_async.assert_not_called()
        self.report()
        self.assertTrue(self.panel.start.isEnabled())
        self.panel.received -= 1.0
        self.panel.request(True)
        self.panel.client.call_async.assert_not_called()

    def test_tracking_loss_does_not_flicker_or_resend_start(self):
        self.build("real")
        for connected in (True, False, True, False):
            self.report(simulation=False, homed=True, connected=connected)
            self.assertTrue(self.panel.start.isEnabled())
        self.panel.start.click()
        self.panel.pending = None
        for connected in (False, True, False, True):
            self.report(simulation=False, homed=True, ready=False, enabled=True,
                        connected=connected, tracking_hold=True, last_pause="手柄数据中断达到 200 ms")
            self.assertFalse(self.panel.start.isEnabled())
            self.assertIn("已开启", self.panel.following.text())
            self.assertIn("等待", self.panel.following.text())
            self.assertIn("200 ms", self.panel.reply.text())
        self.report(simulation=False, homed=True, ready=False, enabled=True)
        self.assertEqual(self.panel.following.text(), "已开启")
        self.assertNotIn("200 ms", self.panel.reply.text())
        self.panel.pause.click()
        self.assertEqual([c.args[0].data for c in self.panel.client.call_async.call_args_list], [True, False])

    def test_pause_works_with_pending_start_and_lost_status(self):
        self.build("real")
        self.report(simulation=False)
        self.panel.start.click()
        self.panel.received -= 1.0
        self.panel.refresh()
        self.assertFalse(self.panel.start.isEnabled())
        self.assertTrue(self.panel.pause.isEnabled())
        self.panel.pause.click()
        calls = self.panel.client.call_async.call_args_list
        self.assertEqual([c.args[0].data for c in calls], [True, False])

    def test_unconfirmed_disconnect_stays_visible_until_off_status(self):
        self.build("real")
        self.report(simulation=False, ready=False, homed=True, enabled=True)
        self.panel.pause.click()
        future, sent = self.panel.pending
        future.done.return_value = False
        self.panel.pending = (future, sent - 6.)
        with patch('openarm_vr.panel.rclpy'):
            self.panel.tick()
        self.report(simulation=False, ready=False, homed=True, enabled=True)
        self.assertIn("超时", self.panel.reply.text())
        self.panel.client.call_async.side_effect = RuntimeError('service unavailable')
        self.panel.pause.click()
        self.report(simulation=False, ready=False, homed=False, enabled=True, robot_mode="HOMING")
        self.assertIn("请求失败", self.panel.reply.text())
        self.report(simulation=False, homed=True)
        self.assertIn("已断开", self.panel.reply.text())

    def test_last_pause_remains_visible_after_tracking_recovers(self):
        self.build("real")
        self.report(simulation=False, homed=True, last_pause="双手柄定位中断达到 200 ms")
        self.assertIn("200 ms", self.panel.reply.text())
        self.assertTrue(self.panel.start.isEnabled())
        self.node.create_client.return_value.service_is_ready.return_value = False
        self.panel.refresh()
        self.assertIn("跟随服务", self.panel.message.text())
        self.assertFalse(self.panel.start.isEnabled())

    def test_hand_telemetry_is_cleared_on_disconnect(self):
        self.build("simulate")
        self.report(ready=False, grips={"left": True}, triggers={"left": 0.63})
        grip, trigger, bar = self.panel.hands["left"]
        self.assertEqual((grip.text(), trigger.text(), bar.value()), ("握持中", "63%", 63))
        self.report(connected=False)
        self.assertEqual((grip.text(), trigger.text(), bar.value()), ("—", "—", 0))
        self.panel.on_status(String(data="{"))
        self.assertFalse(self.panel.can_start())

    def test_gripper_feedback_is_independent_of_trigger_and_clears_on_stale_status(self):
        self.build("real")
        self.report(simulation=False, grippers=True, enabled=True, ready=False,
                    triggers={"left": 1., "right": 0.},
                    gripper_state={"left": dict(command_pct=9.4, feedback_pct=0., lagging=True),
                                   "right": dict(command_pct=None, feedback_pct=25., lagging=False)})
        self.assertEqual(self.panel.hands["left"][1].text(), "100%")
        self.assertEqual(self.panel.fingers["left"].text(), "指令 9%　反馈 0%")
        self.assertEqual(self.panel.fingers["right"].text(), "指令 —　反馈 25%")
        self.assertIn("左爪反馈未跟上", self.panel.finger_info.text())
        self.panel.received -= 1.
        self.panel.refresh()
        self.assertEqual(self.panel.fingers["left"].text(), "指令 —　反馈 —")
        self.assertNotIn("未跟上", self.panel.finger_info.text())

    def test_right_pickup_prompt_only_while_ready_to_take_over(self):
        self.build("real")
        state = {"right": dict(pickup_pct=50.05)}
        self.report(simulation=False, grippers=True, enabled=True, ready=False, gripper_state=state)
        self.assertIn("50%", self.panel.finger_info.text())
        self.assertIn("接管", self.panel.finger_info.text())
        self.report(simulation=False, grippers=True, enabled=True, ready=False, gripper_state={})
        self.assertNotIn("接管", self.panel.finger_info.text())
        self.report(simulation=False, grippers=True, enabled=False, gripper_state=state)
        self.assertNotIn("接管", self.panel.finger_info.text())

    def test_real_close_defaults_to_cancel(self):
        self.build("real")
        for confirm in (False, True):
            def choose():
                dialog = self.app.activeModalWidget()
                if confirm:
                    for button in dialog.buttons():
                        if dialog.buttonRole(button) == QtWidgets.QMessageBox.DestructiveRole:
                            button.click()
                            return
                dialog.defaultButton().click()

            event = QtGui.QCloseEvent()
            QtCore.QTimer.singleShot(0, choose)
            self.panel.closeEvent(event)
            self.assertEqual(event.isAccepted(), confirm)
        self.panel.client.call_async.assert_not_called()
