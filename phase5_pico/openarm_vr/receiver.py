"""PICO HTTPS input and robot preview. No IK, motor connection or command topic."""

import argparse
import asyncio
from contextlib import asynccontextmanager
from contextvars import ContextVar
import json
import logging
import math
from pathlib import Path
import threading
import time
from uuid import uuid4
import xml.etree.ElementTree as ET


ASSET_ROUTE = "/robot_assets/{file_path:path}"
PACKAGE = "package://openarm_description/"
SESSION = ContextVar("pico_socket")
LOG = logging.getLogger("openarm_vr.receiver")


def load_model(urdf_path, assets):
    """The TeleopXR loader prefixes relative filenames with /robot_assets/."""
    root = assets.resolve(strict=True)
    model = ET.parse(urdf_path).getroot()
    # Only send the visualization model to the browser.
    for control in model.findall("ros2_control"):
        model.remove(control)
    files = {}
    for element in model.findall(".//mesh") + model.findall(".//texture"):
        name = element.get("filename", "").removeprefix(PACKAGE)
        relative = Path(name)
        if (not name.startswith("assets/") or relative.as_posix() != name
                or ".." in relative.parts or any(c in name for c in "\\%?#")
                or relative.suffix.lower() not in {".stl", ".dae", ".glb", ".png", ".jpg", ".jpeg"}):
            raise ValueError(f"Unsupported OpenArm asset: {name!r}")
        path = (root / relative).resolve(strict=True)
        if not path.is_relative_to(root) or not path.is_file():
            raise ValueError(f"Asset outside openarm_description: {name!r}")
        files[name] = path
        element.set("filename", name)
    if not files:
        raise ValueError("URDF has no OpenArm assets")
    return ET.tostring(model, encoding="unicode"), files


class Session:
    """Per-connection clock. Compare elapsed times, not unsynchronized wall clocks."""

    def __init__(self):
        self.id = uuid4().hex
        self.received = 0.0
        self.last_ms = 0.0
        self.best_offset_ms = math.inf
        self.dropped = 0

    def accept(self, timestamp):
        if (type(timestamp) not in (float, int) or not 0 < timestamp < 1e15
                or timestamp <= self.last_ms):
            self.dropped += 1
            return False
        self.last_ms = timestamp
        offset = self.received * 1000 - timestamp
        self.best_offset_ms = min(self.best_offset_ms, offset)
        if offset - self.best_offset_ms > 200:
            self.dropped += 1
            return False
        return True


class SocketSession:
    """Keep the server's connection identity through TeleopXR's synchronous callback."""

    def __init__(self, app):
        self.app = app

    async def __call__(self, scope, receive, send):
        if scope["type"] != "websocket":
            return await self.app(scope, receive, send)
        session = Session()
        token = SESSION.set(session)

        async def timestamped_receive():
            event = await receive()
            session.received = time.monotonic()
            return event

        try:
            await self.app(scope, timestamped_receive, send)
        finally:
            SESSION.reset(token)


def create_teleop(host, port, urdf, files):
    from fastapi import HTTPException
    from fastapi.responses import FileResponse, Response
    from fastapi.routing import APIRoute
    from teleop_xr import Teleop
    from teleop_xr.config import RobotVisConfig, TeleopSettings

    class ControllerOnlyTeleop(Teleop):
        async def _start_video_session(self, websocket):
            # PICO rejects the empty WebRTC offer produced with no camera views.
            return

    teleop = ControllerOnlyTeleop(TeleopSettings(
        host=host, port=port, input_mode="controller", camera_views={},
        robot_vis=RobotVisConfig(urdf_path="/robot_assets/robot.urdf"),
    ))
    teleop.app.add_middleware(SocketSession)

    async def asset(file_path: str):
        if file_path == "robot.urdf":
            return Response(urdf, media_type="application/xml")
        # Never resolve a client-supplied path, ROS package or arbitrary model file.
        path = files.get(file_path)
        if path is None or not path.is_file() or path.resolve() != path:
            raise HTTPException(status_code=404)
        return FileResponse(path)

    routes = teleop.app.router.routes
    matches = [i for i, r in enumerate(routes) if getattr(r, "path", None) == ASSET_ROUTE]
    if len(matches) != 1:
        raise RuntimeError("Unexpected TeleopXR asset route. Refusing to serve files.")
    routes[matches[0]] = APIRoute(ASSET_ROUTE, asset, methods=["GET"])
    return teleop


def input_callback(publish, log_dir):
    sequence = 0
    last_log = -math.inf

    def incoming(_pose, data):
        nonlocal sequence, last_log
        session = SESSION.get()
        if not session.accept(data.get("timestamp_unix_ms")):
            return
        now = session.received
        # TeleopXR has converted gripPose from WebXR to ROS coordinates exactly once.
        frame = dict(data, received_monotonic=now, session_id=session.id, sequence=sequence + 1)
        try:
            encoded = json.dumps(frame, allow_nan=False, separators=(",", ":"))
        except (TypeError, ValueError):
            session.dropped += 1
            return
        publish(encoded)
        sequence += 1
        if now - last_log < 0.25:
            return
        last_log = now
        report = dict(time=time.time(), frames=sequence, received_monotonic=now,
                      session_id=session.id, timestamp_unix_ms=frame["timestamp_unix_ms"],
                      dropped=session.dropped, controllers=[
                          dict(side=d.get("handedness"), pose=d.get("gripPose"),
                               buttons=d["gamepad"].get("buttons", [])
                               if isinstance(d.get("gamepad"), dict) else [])
                          for d in frame["devices"] if d.get("role") == "controller"
                      ])
        try:
            tmp = log_dir / "receiver.json.tmp"
            tmp.write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
            tmp.replace(log_dir / "receiver.json")
        except OSError:
            LOG.exception("Cannot write receiver diagnostics")

    return incoming


def preview_positions(raw, now):
    if not raw:
        return None
    try:
        msg = json.loads(raw)
        if not 0 <= now - msg["monotonic"] < 0.3:
            return None
        positions = msg["positions"]
        if isinstance(positions, dict) and all(
                type(v) in (float, int) and math.isfinite(v) for v in positions.values()):
            return positions
    except (ValueError, KeyError, TypeError, OverflowError):
        pass
    return None


@asynccontextmanager
async def ros_lifespan(teleop, log_dir):
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.signals import SignalHandlerOptions
    from sensor_msgs.msg import JointState
    from std_msgs.msg import String

    # Uvicorn owns signals. Shut ROS down before it restores the original handlers.
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = executor = worker = updates = None
    try:
        node = rclpy.create_node("openarm_vr_receiver")
        publisher = node.create_publisher(String, "/openarm/vr/input", 1)
        actual = {}
        preview = ""

        def joints(msg):
            actual.update({k: v for k, v in zip(msg.name, msg.position) if math.isfinite(v)})

        def ghost(msg):
            nonlocal preview
            preview = msg.data

        node.create_subscription(JointState, "/joint_states", joints, 10)
        node.create_subscription(String, "/openarm/vr/preview", ghost, 1)
        teleop.subscribe(input_callback(lambda data: publisher.publish(String(data=data)), log_dir))

        async def model_updates():
            while True:
                q = preview_positions(preview, time.monotonic()) or actual.copy()
                if q:
                    await teleop.publish_joint_state(q)
                await asyncio.sleep(0.05)

        executor = SingleThreadedExecutor()
        executor.add_node(node)
        worker = threading.Thread(target=executor.spin, name="vr-ros")
        worker.start()
        updates = asyncio.create_task(model_updates())
        yield
    finally:
        if updates is not None:
            updates.cancel()
            await asyncio.gather(updates, return_exceptions=True)
        if executor is not None:
            executor.shutdown()
        if worker is not None and worker.is_alive():
            worker.join()
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


def main():
    import teleop_xr
    import uvicorn

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=4443)
    parser.add_argument("--urdf", type=Path, required=True)
    parser.add_argument("--assets", type=Path, required=True)
    parser.add_argument("--log-dir", type=Path, required=True)
    args = parser.parse_args()
    if not args.assets.is_absolute() or not args.log_dir.is_absolute():
        parser.error("--assets and --log-dir must be absolute paths")
    package = Path(teleop_xr.__file__).resolve().parent
    cert, key = package / "cert.pem", package / "key.pem"
    if not cert.is_file() or not key.is_file():
        parser.error("TeleopXR TLS files are missing")
    urdf, files = load_model(args.urdf, args.assets)
    args.log_dir.mkdir(parents=True, exist_ok=True)
    model_path = args.log_dir / "robot.urdf"
    if model_path.resolve() == args.urdf.resolve():
        parser.error("--log-dir/robot.urdf would overwrite the input URDF")
    model_path.write_text(urdf, encoding="utf-8")
    teleop = create_teleop(args.host, args.port, urdf, files)
    teleop.app.router.lifespan_context = lambda app: ros_lifespan(teleop, args.log_dir)
    print(f"PICO 接收页面 https://{args.host}:{args.port}，仅接收手柄输入和显示模型。", flush=True)
    class ReceiverServer(uvicorn.Server):
        def handle_exit(self, sig, frame):
            # SIGINT may arrive both from the terminal and ros2 launch.
            # Let the ROS lifespan finish even when those two signals coincide.
            self.should_exit = True

    ReceiverServer(uvicorn.Config(teleop.app, host=args.host, port=args.port, ssl_certfile=str(cert),
                                  ssl_keyfile=str(key), lifespan="on", timeout_graceful_shutdown=3)).run()


if __name__ == "__main__":
    main()
