"""Pure receiver checks. Exercise the installed ASGI app without sockets or ROS."""

import asyncio
import importlib.util
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import MagicMock, patch

from openarm_vr.receiver import (
    Session, create_teleop, input_callback, load_model, preview_positions, ros_lifespan,
)


class ReceiverTest(unittest.TestCase):
    def test_clock_drops_reordered_and_backlogged_frames(self):
        clock = Session()
        t0 = 1_760_000_000_000
        for arrival, stamp, expected in [
            (3.0, t0, True), (3.01, t0, False), (3.02, t0 - 10, False),
            (3.03, t0 + 30, True), (3.25, t0 + 50, True),
            (3.30, t0 + 60, False), (3.31, t0 + 70, False),
            (3.32, t0 + 320, True), (3.33, None, False),
            (3.34, float("nan"), False), (3.35, "bad", False),
        ]:
            clock.received = arrival
            self.assertEqual(clock.accept(stamp), expected, (arrival, stamp))
        self.assertEqual(clock.dropped, 7)

    def test_preview_requires_recent_finite_data(self):
        self.assertEqual(preview_positions('{"monotonic":1,"positions":{"a":2}}', 1.1), {"a": 2})
        for raw in ('{"monotonic":1,"positions":{"a":2}}', '{"monotonic":3,"positions":{"a":2}}',
                    '{"monotonic":2,"positions":{"a":NaN}}', '{"positions":[]}', "broken"):
            self.assertIsNone(preview_positions(raw, 2.0))

    def test_rejects_external_urdf_assets(self):
        with tempfile.TemporaryDirectory() as temp:
            base = Path(temp)
            package = base / "openarm_description"
            (package / "assets").mkdir(parents=True)
            (base / "other.stl").write_bytes(b"outside")
            (package / "assets/out.stl").symlink_to(base / "other.stl")
            for name in ("assets/out.stl", "assets/../../other.stl", "package://elsewhere/other.stl",
                         "https://example.invalid/mesh.dae", "assets/file.png?x", "assets/file.pem"):
                model = base / "model.urdf"
                model.write_text(f'<robot><mesh filename="{name}"/></robot>')
                with self.assertRaises(ValueError, msg=name):
                    load_model(model, package)


@unittest.skipUnless(importlib.util.find_spec("teleop_xr"), "requires the teleop-xr venv")
class TeleopXRTest(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        (self.root / "assets").mkdir()
        (self.root / "assets/link.dae").write_text("mesh")
        (self.root / "assets/hidden.dae").write_text("hidden")
        source = self.root / "source.urdf"
        source.write_text('<robot><mesh filename="package://openarm_description/assets/link.dae"/>'
                          '<ros2_control name="private"/></robot>')
        urdf, files = load_model(source, self.root)
        self.teleop = create_teleop("127.0.0.1", 4443, urdf, files)
        self.frames = []
        self.teleop.subscribe(input_callback(lambda s: self.frames.append(json.loads(s)), self.root))

    async def exchange(self, path, events=None):
        ws = events is not None
        scope = dict(type="websocket" if ws else "http", path=path, method="GET",
                     scheme="wss" if ws else "https", query_string=b"", headers=[])
        replies = []

        async def receive():
            return events.pop(0) if ws else {"type": "http.request", "body": b""}

        async def send(event):
            replies.append(event)

        # FileResponse normally delegates reads to a worker. Keep this fixture
        # entirely in the current event loop, including the tiny fake mesh.
        async def inline(fn, *args, **kwargs):
            return fn(*args)

        with patch("anyio.to_thread.run_sync", inline):
            await self.teleop.app(scope, receive, send)
        return replies

    async def test_only_model_and_referenced_mesh_served(self):
        for name, status in [("robot.urdf", 200), ("assets/link.dae", 200),
                             ("assets/hidden.dae", 404), ("../source.urdf", 404),
                             ("/etc/passwd", 404), ("package://foo/assets/link.dae", 404)]:
            reply = await self.exchange("/robot_assets/" + name)
            self.assertEqual(reply[0]["status"], status, name)
            if name == "robot.urdf":
                self.assertIn(b'filename="assets/link.dae"', reply[1]["body"])
                self.assertNotIn(b"ros2_control", reply[1]["body"])
            elif name == "assets/link.dae":
                self.assertEqual(reply[1]["body"], b"mesh")

    async def test_lifespan_has_only_input_publisher_and_cleans_up(self):
        # No ROS import, middleware initialization or real publishers in this test.
        modules = {name: MagicMock() for name in (
            "rclpy", "rclpy.executors", "rclpy.signals", "sensor_msgs.msg", "std_msgs.msg",
        )}
        ros = modules["rclpy"]
        node = ros.create_node.return_value
        executor = modules["rclpy.executors"].SingleThreadedExecutor.return_value
        app = self.teleop.app
        app.router.lifespan_context = lambda app: ros_lifespan(self.teleop, self.root)
        events = iter(["lifespan.startup", "lifespan.shutdown"])
        replies = []

        async def receive():
            await asyncio.sleep(0)
            return {"type": next(events)}

        async def send(event):
            replies.append(event["type"])

        with patch.dict("sys.modules", modules):
            await app({"type": "lifespan", "state": {}}, receive, send)
        self.assertEqual(replies, ["lifespan.startup.complete", "lifespan.shutdown.complete"])
        self.assertEqual([c.args[1] for c in node.create_publisher.call_args_list], ["/openarm/vr/input"])
        self.assertEqual({c.args[1] for c in node.create_subscription.call_args_list},
                         {"/joint_states", "/openarm/vr/preview"})
        executor.shutdown.assert_called_once()
        node.destroy_node.assert_called_once()
        ros.try_shutdown.assert_called_once()

    async def test_pico_reconnect_conversion_and_empty_video_request(self):
        def message(kind, **data):
            return dict(type="websocket.receive", text=json.dumps(
                dict(type=kind, client_id="same-headset", data=data)))

        buttons = [dict(pressed=False, value=0.35), dict(pressed=True, value=1)]
        hand = dict(role="controller", handedness="left", gamepad=dict(buttons=buttons),
                    gripPose=dict(position=dict(x=1, y=2, z=3), orientation=dict(x=0, y=0, z=0, w=1)))
        await self.teleop.publish_joint_state({"openarm_left_joint4": 0.5})
        for _ in range(2):
            frame = message("xr_state", timestamp_unix_ms=1_760_000_000_000, devices=[hand],
                            sequence=-1, received_monotonic=-1, session_id="forged")
            replies = await self.exchange("/ws", [
                dict(type="websocket.connect"), message("control_check"), message("video_request"),
                frame, frame, dict(type="websocket.disconnect", code=1000),
            ])
            packets = {p["type"]: p["data"] for p in
                       (json.loads(r["text"]) for r in replies if "text" in r)}
            self.assertEqual(packets["robot_config"]["urdf_url"], "/robot_assets/robot.urdf")
            self.assertEqual(packets["robot_state"]["joints"]["openarm_left_joint4"], 0.5)
            self.assertTrue(packets["control_status"]["in_control"])
            self.assertNotIn("video_offer", packets)
        self.assertEqual([f["sequence"] for f in self.frames], [1, 2])
        a, b = self.frames
        self.assertNotEqual(a["session_id"], "forged")
        self.assertNotEqual(a["session_id"], b["session_id"])
        self.assertGreater(a["received_monotonic"], 0)
        self.assertEqual(a["timestamp_unix_ms"], 1_760_000_000_000)
        self.assertEqual(a["devices"][0]["gripPose"]["position"], {"x": -3, "y": -1, "z": 2})
        self.assertEqual(a["devices"][0]["gamepad"]["buttons"], buttons)


if __name__ == "__main__":
    unittest.main()
