"""Exercise the real launch script, xacro, ROS messages and shutdown with fake I/O."""
import json
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

BASE = Path(__file__).resolve().parent
# Run inside a temporary replica of the launcher directory. Both CAN and ROS I/O
# are replaced before executing the viewer. No GUI, ROS network or robot is used.
HARNESS = """
import contextlib
import os
from pathlib import Path
import runpy
import signal
import sys
import xml.etree.ElementTree as ET
from unittest.mock import Mock
sys.path.insert(0, {source!r})
import hm_bus
from test_hm_bus import SimBus, FC, FD
import feedback
import rclpy
from builtin_interfaces.msg import Time
from sensor_msgs.msg import JointState
from visualization_msgs.msg import MarkerArray
import subprocess

case = {case!r}
model = ET.parse(sys.argv[1])
fingers = [link for link in model.findall('link') if link.get('name').endswith('_finger')]
assert len(fingers) == 4
for link in fingers:
    assert link.find('inertial') is None
    assert link.find('visual/geometry/mesh') is not None
    assert link.find('collision/geometry/mesh') is not None
assert len(model.findall('joint/mimic')) == 2
assert model.find("link[@name='openarm_left_hand']/inertial") is not None
sims = {{ch: SimBus(ch) for ch in ('can0', 'can1')}}
if case == 'j4_feedback':
    sims['can1'].torque_raw[4] = 2055
hm_bus.connect = lambda ch: contextlib.closing(sims[ch])
node = Mock()
joints = Mock()
panel = Mock()
node.create_publisher.side_effect = [joints, panel]
joints.get_subscription_count.return_value = 1
panel.get_subscription_count.return_value = int(case != 'gui_failed')
node.count_publishers.return_value = 1
node.get_clock().now().to_msg.return_value = Time()
rclpy.create_node = Mock(return_value=node)
rclpy.init = rclpy.spin_once = rclpy.shutdown = Mock()
rclpy.ok = Mock(return_value=True)
rsp, gui = Mock(), Mock()
rsp.poll.return_value = None
gui.poll.return_value = 1 if case == 'gui_failed' else None
subprocess.Popen = Mock(side_effect=[rsp, gui])
def stop_on_marker(msg):
    assert isinstance(msg, MarkerArray)
    assert len(msg.markers) == 21
    assert msg.markers[0].text == ('READ-ONLY/16-ONLINE' if case == 'read' else 'ENABLED/ZERO-CMD/16')
    js = joints.publish.call_args.args[0]
    assert isinstance(js, JointState) and len(js.position) == len(js.name) == 16
    if case == 'sigint':
        signal.raise_signal(signal.SIGINT)
    elif case == 'sigterm':
        signal.raise_signal(signal.SIGTERM)
    else:
        gui.poll.return_value = 0
panel.publish.side_effect = stop_on_marker
try:
    runpy.run_path({viewer!r}, run_name='__main__')
except SystemExit as ex:
    assert case == 'gui_failed' and 'motors not enabled' in str(ex), str(ex)
for s in sims.values():
    assert not s.on
    expected = 0 if case in ('read', 'gui_failed') else 8
    assert sum(data == FC for _, data in s.sent) == expected
    assert sum(data == FD for _, data in s.sent) == expected
assert panel.publish.called == (case != 'gui_failed')
"""


class ViewerTests(unittest.TestCase):
    def launch(self, case):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            here = root / 'phase2_rviz'
            here.mkdir()
            (root / 'Teleop').symlink_to(BASE.parent / 'Teleop')
            shutil.copy(BASE / 'start.sh', here)
            shutil.copy(BASE / 'view_model.py', here)
            # Keep the actual viewer's output separate from the live diagnostics.
            viewer = here / 'viewer_under_test.py'
            shutil.copy(BASE / 'feedback.py', viewer)
            (here / 'feedback.py').write_text(HARNESS.format(source=str(BASE), viewer=str(viewer), case=case))
            cmd = ['bash', str(here / 'start.sh')]
            if case != 'read':
                cmd.append('--zero-torque')
            result = subprocess.run(cmd, timeout=10, capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
            path = root / 'diagnostics/phase2/live.json'
            if case == 'gui_failed':
                self.assertFalse(path.exists())
                return
            data = json.loads(path.read_text())
            self.assertFalse(data['running'])
            self.assertEqual((data['motors_enabled'], data['motors_disabled']), (0, 16))
            self.assertEqual(len(data['torque_feedback_nm']), 16)
            if case == 'j4_feedback':
                self.assertAlmostEqual(data['torque_feedback_nm'][3], .10256, places=5)
            if case != 'read':
                self.assertTrue(data['standby_confirmed'])
                self.assertIn('16/16 已确认失能', result.stdout)

    def test_read_only(self):
        self.launch('read')

    def test_gui_failure_before_enable(self):
        self.launch('gui_failed')

    def test_close_window(self):
        self.launch('close')

    def test_j4_feedback_saved(self):
        self.launch('j4_feedback')

    def test_sigint(self):
        self.launch('sigint')

    def test_sigterm(self):
        self.launch('sigterm')
