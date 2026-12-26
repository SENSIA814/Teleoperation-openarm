"""PICO operator panel. The sole writable ROS endpoint gates VR following."""

import argparse
import json
import signal
import sys
import time

from PyQt5 import QtCore, QtWidgets as W
import rclpy
from rclpy.executors import ExternalShutdownException
from std_msgs.msg import String
from std_srvs.srv import SetBool


MODES = {"simulate": "模拟器", "real": "HM 真机", "preview": "仅预览"}
ROBOT_MODES = {"HOLD": "保持", "VR": "遥操", "FAULT": "故障", "DISCONNECTED": "未连接",
               "PREVIEW": "预览", "ARMING": "准备中", "HOMING": "屈肘中", "DISABLED": "未使能"}
STYLE = """
QWidget { background: #17212d; color: #eef4fb; font: 14px 'Noto Sans CJK SC'; }
QLabel { background: transparent; }
QLabel#title { font-size: 20px; font-weight: bold; }
QLabel#muted { color: #acbfd3; font-size: 13px; }
QLabel#badge { border-radius: 5px; background: #274255; color: #99e1f5; padding: 4px 12px; }
QLabel#warning { color: #ffd69b; background: #463528; border-radius: 5px; padding: 9px; }
QFrame#card { background: #202e3f; border: 1px solid #34465b; border-radius: 8px; }
QLineEdit { background: #101a26; border: 1px solid #354b60; border-radius: 5px;
            padding: 6px; selection-background-color: #285f86; }
QPushButton { border: 1px solid #445a70; background: #2c4056; border-radius: 5px;
              padding: 6px 12px; font-weight: bold; }
QPushButton:hover { background: #3c536d; }
QPushButton#start { background: #61dfbf; color: #112d2a; border-color: #61dfbf; }
QPushButton#start:hover { background: #90f1d7; }
QPushButton#start:disabled { background: #273545; color: #9aafc4; border-color: #36495e; }
QPushButton:pressed { background: #1b2939; }
QPushButton:focus { border: 1px solid #dbeafa; }
QProgressBar { background: #111c29; border: none; border-radius: 3px; }
QProgressBar::chunk { background: #78c9e8; border-radius: 3px; }
"""


def label(text="", name="", wrap=False):
    widget = W.QLabel()
    widget.setTextFormat(QtCore.Qt.PlainText)
    widget.setObjectName(name)
    widget.setWordWrap(wrap)
    widget.setText(text)
    return widget


def number(value, spec=".1f"):
    if type(value) in (float, int) and 0 <= value < 1e15:
        return format(value, spec)
    return "—"


class Panel(W.QWidget):
    def __init__(self, node, url, mode):
        super().__init__()
        self.node, self.mode = node, mode
        self.state, self.received = {}, None
        self.pending = None
        self.awaiting_disconnect = False
        self.setWindowTitle(f"OpenArm V1.0 · PICO 4 Ultra · {MODES[mode]}")
        self.setStyleSheet(STYLE)
        layout = W.QVBoxLayout(self)
        layout.setContentsMargins(20, 18, 20, 18)
        layout.setSpacing(12)
        header = W.QHBoxLayout()
        header.addWidget(label("OpenArm V1.0 · PICO 遥操作", "title"))
        header.addStretch()
        header.addWidget(label(MODES[mode], "warning" if mode == "real" else "badge"))
        layout.addLayout(header)

        address = W.QHBoxLayout()
        address.addWidget(label("头显浏览器", "muted"))
        self.url = W.QLineEdit(url)
        self.url.setReadOnly(True)
        self.url.setCursorPosition(0)
        self.url.setToolTip(url)
        address.addWidget(self.url, 1)
        copy = W.QPushButton("复制")
        copy.clicked.connect(lambda: W.QApplication.clipboard().setText(url))
        address.addWidget(copy)
        layout.addLayout(address)

        card = W.QFrame(objectName="card")
        grid = W.QGridLayout(card)
        grid.setContentsMargins(14, 12, 14, 12)
        grid.setHorizontalSpacing(14)
        grid.setVerticalSpacing(5)
        self.connection, self.robot, self.following = label(), label(), label()
        for i, (caption, value) in enumerate(zip(
            ("头显", "机械臂", "VR 跟随"), (self.connection, self.robot, self.following)
        )):
            grid.addWidget(label(caption, "muted"), 0, i)
            grid.addWidget(value, 1, i)
            grid.setColumnStretch(i, 1)
        self.message = label(wrap=True)
        grid.setRowMinimumHeight(2, 4)
        grid.addWidget(self.message, 3, 0, 1, 3)
        layout.addWidget(card)

        self.hands, self.fingers = {}, {}
        hands = W.QHBoxLayout()
        for side, title in (("left", "左手柄"), ("right", "右手柄")):
            card = W.QFrame(objectName="card")
            box = W.QGridLayout(card)
            box.setContentsMargins(14, 12, 14, 12)
            grip, trigger = label(), label()
            bar = W.QProgressBar()
            bar.setTextVisible(False)
            bar.setFixedHeight(6)
            box.addWidget(label(title), 0, 0)
            box.addWidget(grip, 0, 1, QtCore.Qt.AlignRight)
            box.addWidget(label("食指扳机", "muted"), 1, 0)
            box.addWidget(trigger, 1, 1, QtCore.Qt.AlignRight)
            box.addWidget(bar, 2, 0, 1, 2)
            feedback = label("", "muted")
            box.addWidget(feedback, 3, 0, 1, 2)
            self.fingers[side] = feedback
            hands.addWidget(card, 1)
            self.hands[side] = (grip, trigger, bar)
        layout.addLayout(hands)
        self.stats = label("", "muted", True)
        layout.addWidget(self.stats)

        self.start, self.pause = W.QPushButton("开启跟随"), W.QPushButton("断开跟随")
        self.start.setObjectName("start")
        self.start.clicked.connect(lambda: self.request(True))
        self.pause.clicked.connect(lambda: self.request(False))
        controls = W.QHBoxLayout()
        for button in (self.start, self.pause):
            button.setMinimumHeight(44)
            button.setVisible(mode != "preview")
            controls.addWidget(button)
        layout.addLayout(controls)
        self.reply = label("仅电脑面板开关跟随。接管前松开两侧握键、扳机和 A 键。", "muted", True)
        self.reply.setVisible(mode != "preview")
        layout.addWidget(self.reply)
        if mode == "preview":
            guide = "只读预览。中指握住移动虚拟手臂，食指预览开合，A 不执行回位。"
        else:
            guide = ("中指按住侧键接管同侧手臂，松开保持。\n"
                     "右手 A 双臂回到屈肘位，夹爪保持。回位不改变跟随开关。")
        layout.addWidget(label(guide + "\n右手 B 切换位移和转角倍率（×0.5 / ×1）。", "", True))
        self.finger_info = label("等待夹爪状态", "muted", True)
        layout.addWidget(self.finger_info)
        layout.addStretch()
        if mode == "real":
            layout.addWidget(label("断开跟随时电机仍保持使能。关闭窗口将停止整套程序并尝试失能，请先支撑双臂。", "warning", True))
        elif mode == "simulate":
            layout.addWidget(label("当前仅控制模拟器，不连接真机。", "muted"))

        self.client = None if mode == "preview" else node.create_client(SetBool, "/openarm/vr/enable")
        node.create_subscription(String, "/openarm/vr/status", self.on_status, 1)
        self.refresh()
        screen = W.QApplication.primaryScreen().availableGeometry()
        self.resize(min(510, screen.width()), min(self.sizeHint().height() + 12, screen.height()))
        self.move(max(screen.left(), screen.right() - self.width() - 24),
                  max(screen.top(), screen.center().y() - self.height() // 2))
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.start(40)

    def on_status(self, msg):
        try:
            state = json.loads(msg.data)
        except ValueError:
            state = None
        self.state = state if isinstance(state, dict) else {}
        self.received = time.monotonic() if self.state else None
        if (self.awaiting_disconnect and self.state.get("enabled") is False
                and self.state.get("robot_mode") != "HOMING"
                and self.state.get("simulation") is (self.mode == "simulate")):
            self.awaiting_disconnect = False
            self.reply.setText("已断开跟随。")

    def fresh(self):
        return self.received is not None and time.monotonic() - self.received < 0.5

    def can_start(self):
        s = self.state
        return (self.client is not None and self.fresh() and self.pending is None
                and s.get("simulation") is (self.mode == "simulate")
                and s.get("ready") is True
                and s.get("enabled") is False and self.client.service_is_ready())

    def request(self, enable):
        if self.client is None:
            return
        if not enable:
            self.awaiting_disconnect = True
        if not self.client.service_is_ready():
            self.reply.setText("跟随服务未连接，无法开启。" if enable else "跟随服务不可用，无法确认已断开。")
            return
        if enable and not self.can_start():
            self.reply.setText(self.state.get("start_issue") or "开启条件已变化，请检查面板状态。")
            return
        try:
            self.node.get_logger().info("面板请求开启跟随" if enable else "面板请求断开跟随")
            future = self.client.call_async(SetBool.Request(data=enable))
        except Exception as exc:
            self.reply.setText(f"请求失败，当前状态请看上方反馈。{exc}")
            return
        # A pause must be sent even while an enable response is outstanding.
        self.pending = (future, time.monotonic())
        self.start.setEnabled(False)
        self.reply.setText("正在请求开启跟随…" if enable else "正在请求断开跟随…")

    def tick(self):
        if not rclpy.ok():
            W.QApplication.quit()
            return
        try:
            rclpy.spin_once(self.node, timeout_sec=0)
        except ExternalShutdownException:
            W.QApplication.quit()
            return
        if self.pending:
            future, sent = self.pending
            if future.done():
                self.pending = None
                try:
                    result = future.result()
                    response = ("已处理。" if result.success else "请求未执行。") + result.message
                    self.reply.setText(response)
                    self.node.get_logger().info(response)
                except Exception as exc:
                    self.reply.setText(f"未能确认跟随状态。{exc}")
            elif time.monotonic() - sent > 5.0:
                self.client.remove_pending_request(future)
                self.pending = None
                self.reply.setText("服务响应超时，请核实跟随状态。")
        self.refresh()

    def refresh_reply(self, s, robot, enabled):
        # Keep a failed or timed-out stop visible until the controller confirms it.
        if self.awaiting_disconnect or self.pending is not None:
            return
        if robot == "HOMING":
            self.reply.setText("回位期间夹爪保持。回位后松开握键、扳机和 A 键再接管。" if enabled
                               else "回位期间夹爪保持。到位后可在电脑面板开启跟随。")
        elif enabled and s.get("tracking_hold") and s.get("last_pause"):
            self.reply.setText("停发原因　" + s["last_pause"])
        elif enabled and s.get("homed"):
            self.reply.setText("跟随开关保持开启。恢复后松开握键、扳机和 A 键，再按需接管。"
                               if s.get("tracking_hold") else "跟随已开启，按住对应侧握键移动。")
        elif s.get("homed") and not enabled and self.reply.text().startswith("回位期间"):
            self.reply.setText("屈肘到位。松开双侧握键、扳机和 A 键后，点击开启跟随。")
        elif s.get("homed") is False and self.mode != "preview":
            self.reply.setText("屈肘尚未完成，确认工作区无障碍后可按右手 A 重试。")
        elif not enabled and s.get("last_pause"):
            self.reply.setText("上次暂停原因　" + s["last_pause"])

    def refresh(self):
        fresh = self.fresh()
        s = self.state if fresh else {}
        connected = s.get("connected") is True
        enabled = s.get("enabled") is True
        robot = str(s.get("robot_mode") or "—")
        self.connection.setText("已连接" if connected else ("未连接" if fresh else "等待状态"))
        self.robot.setText(ROBOT_MODES.get(robot, robot))
        self.pause.setText("停止屈肘并断开跟随" if robot == "HOMING" and enabled else
                           "停止屈肘" if robot == "HOMING" else "断开跟随")
        self.refresh_reply(s, robot, enabled)
        self.finger_info.setText(("食指独立控制夹爪，扣下张开、松开闭合，注意防夹。" if s.get("grippers")
                                  else "夹爪只读，食指仅预览开合。") if fresh else "等待夹爪状态")
        self.following.setText("仅预览" if self.mode == "preview" else "已开启 · 等待" if s.get("tracking_hold") else
                               ("已开启" if enabled else ("已断开" if s.get("enabled") is False else "未知")))
        self.following.setStyleSheet("color: #ffd69b;" if s.get("tracking_hold") else "color: #61dfbf;" if enabled else "")
        message = str(s.get("message") or "等待遥操作状态…")
        if self.received is not None and not fresh:
            message = "状态更新中断，当前跟随状态未知。"
        elif fresh and self.mode != "preview" and s.get("simulation") is not (self.mode == "simulate"):
            message = "运行模式与面板不一致，已禁止开启跟随。"
        elif fresh and self.client is not None and not self.client.service_is_ready():
            message = "电脑面板未连上跟随服务，请等待连接。"
        elif fresh and not enabled and robot != "HOMING" and self.mode != "preview":
            if s.get("start_issue") and s.get("homed"):
                message = s["start_issue"]
            elif s.get("ready"):
                message = ("已就绪，请在电脑面板点击开启跟随。" if connected
                           else "可点击开启跟随，等待双手柄恢复定位后再接管。")
        self.message.setText(message)
        for side, (grip, trigger, bar) in self.hands.items():
            g = s["grips"].get(side) if connected and isinstance(s.get("grips"), dict) else None
            t = s["triggers"].get(side) if connected and isinstance(s.get("triggers"), dict) else None
            grip.setText("握持中" if g is True else ("已松开" if g is False else "—"))
            grip.setStyleSheet("color: #61dfbf;" if g is True else "color: #acbfd3;")
            valid = type(t) in (int, float) and 0 <= t <= 1
            trigger.setText(f"{t:.0%}" if valid else "—")
            bar.setValue(round(t * 100) if valid else 0)
            feedback = self.fingers[side]
            feedback.setVisible(self.mode != "preview" and (not fresh or s.get("grippers") is True))
            data = (s.get("gripper_state") or {}).get(side, {})
            commanded = number(data.get("command_pct"), ".0f")
            measured = number(data.get("feedback_pct"), ".0f")
            left = "指令 —" if commanded == "—" else f"指令 {commanded}%"
            right = "反馈 —" if measured == "—" else f"反馈 {measured}%"
            feedback.setText(f"{left}　{right}")
            feedback.setStyleSheet("color: #ffd69b;" if data.get("lagging") else "")
        lagging = [name for side, name in (("left", "左爪"), ("right", "右爪"))
                   if (s.get("gripper_state") or {}).get(side, {}).get("lagging")]
        pickup = (s.get("gripper_state") or {}).get("right", {}).get("pickup_pct")
        if lagging and enabled:
            self.finger_info.setText("、".join(lagging) + "反馈未跟上指令，可能已接触物体或受阻。请勿用手排障。")
        elif (enabled and connected and self.mode == "real" and not s.get("tracking_hold")
              and type(pickup) in (int, float) and 5. <= pickup <= 100.):
            self.finger_info.setText(f"右爪保持中。首次扣右食指至约 {pickup:.0f}% 接管，之后松开会闭合。注意防夹。")
        self.finger_info.setStyleSheet("color: #ffd69b;" if lagging and enabled else "")
        self.stats.setText(
            f"倍率 ×{number(s.get('mapping_scale'), 'g')}　接收 {number(s.get('frames'), '.0f')} 帧　"
            f"距上帧 {number(s.get('age_ms'), '.0f')} ms\n"
            f"计算 {number(s.get('iterations'), '.0f')} 次　逆解 {number(s.get('ik_ms'))} ms　"
            f"场景检查 {number(s.get('check_ms'))} ms")
        self.start.setEnabled(self.can_start())
        self.pause.setEnabled(self.client is not None)

    def closeEvent(self, event):
        if self.mode == "real":
            dialog = W.QMessageBox(W.QMessageBox.Warning, "停止真机遥操作",
                "请先支撑左右机械臂，确认人员已离开运动范围。\n\n"
                "关闭窗口会停止整套程序并尝试让电机失能，双臂可能下落。"
                "请保持支撑，直到终端确认电机已失能。", parent=self)
            stop = dialog.addButton("已支撑双臂，停止程序", W.QMessageBox.DestructiveRole)
            cancel = dialog.addButton("取消", W.QMessageBox.RejectRole)
            dialog.setDefaultButton(cancel)
            dialog.setEscapeButton(cancel)
            dialog.exec_()
            if dialog.clickedButton() is not stop:
                event.ignore()
                return
        self.timer.stop()
        event.accept()


def main():
    parser = argparse.ArgumentParser(description="OpenArm PICO 遥操作面板")
    parser.add_argument("--url", required=True)
    parser.add_argument("--mode", choices=MODES, default="preview")
    args = parser.parse_args()
    app = W.QApplication([sys.argv[0]])
    app.setStyle("Fusion")
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, lambda *_: app.quit())
    signal.signal(signal.SIGTERM, lambda *_: app.quit())
    node = rclpy.create_node("openarm_vr_panel")
    try:
        panel = Panel(node, args.url, args.mode)
        panel.show()
        return app.exec_()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
