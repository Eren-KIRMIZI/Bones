"""Zero-dependency HTTP + SSE + MJPEG server bridging ROS 2 to the Bones Web GCS."""

from __future__ import annotations

import json
import mimetypes
import queue
import threading
import time
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Image
from std_msgs.msg import String

from bones_sim import config


DEFAULT_GCS_DIR = Path(__file__).resolve().parents[4] / "gcs"

CAMERA_TOPICS = {
    "front": "/bones/front_camera/image",
    "gimbal": "/bones/gimbal_camera/image",
    "overview": "/bones/cam_overview/image",
    "closeup": "/bones/cam_pad_closeup/image",
    "hangar": "/bones/cam_hangar/image",
    "pad2": "/bones/cam_pad2/image",
}


def _make_standby_frame(label: str) -> bytes:
    img = np.full((360, 640, 3), (20, 22, 26), dtype=np.uint8)
    # Subtle grid
    for x in range(0, 640, 40):
        cv2.line(img, (x, 0), (x, 360), (28, 32, 38), 1)
    for y in range(0, 360, 40):
        cv2.line(img, (0, y), (640, y), (28, 32, 38), 1)
    # Crosshair
    cv2.line(img, (300, 180), (340, 180), (75, 86, 98), 1)
    cv2.line(img, (320, 160), (320, 200), (75, 86, 98), 1)
    cv2.putText(img, f"FEED: {label.upper()}", (24, 38), cv2.FONT_HERSHEY_SIMPLEX, 0.62, (175, 185, 198), 1, cv2.LINE_AA)
    cv2.putText(img, "AWAITING GAZEBO SENSOR STREAM", (155, 186), cv2.FONT_HERSHEY_SIMPLEX, 0.56, (125, 138, 154), 1, cv2.LINE_AA)
    ok, buf = cv2.imencode(".jpg", img, [int(cv2.IMWRITE_JPEG_QUALITY), 75])
    return buf.tobytes() if ok else b""


class SharedState:
    def __init__(self) -> None:
        self.lock = threading.Lock()
        self.telemetry: dict = {
            "vehicle": config.VEHICLE_NAME,
            "callsign": config.VEHICLE_CALLSIGN,
            "serial": config.SERIAL_NUMBER,
            "sim_connected": False,
            "armed": False,
            "mode": "DISARMED",
            "position": {"x": 0.0, "y": 0.0, "z": config.GROUND_REST_Z, "alt_agl": 0.0},
            "velocity": {"vx": 0.0, "vy": 0.0, "vz": 0.0, "ground_speed": 0.0},
            "attitude": {"roll_deg": 0.0, "pitch_deg": 0.0, "yaw_deg": 23.0},
            "battery": {"pct": 100.0, "voltage": 25.2, "current": 1.2},
            "gps": {"lat": 39.9334, "lon": 32.8597, "alt": 900.4, "fix": True, "sats": 14},
            "wind": {"vx": 0.9, "vy": -0.45, "speed": 1.01, "deg": 333.4},
            "motors_rpm": [0, 0, 0, 0],
            "flight_seconds": 0.0,
            "trail": [],
            "mission": {"status": "IDLE", "waypoints": [], "history": []},
        }
        self.frames: dict[str, bytes] = {k: _make_standby_frame(k) for k in CAMERA_TOPICS}
        self.frame_stamp: dict[str, float] = {k: 0.0 for k in CAMERA_TOPICS}
        self.alerts: list[dict] = []
        self.vfx_active: list[dict] = []
        self.subscribers: list[queue.Queue] = []

    def broadcast(self, event_name: str, data: dict) -> None:
        msg = f"event: {event_name}\ndata: {json.dumps(data)}\n\n".encode("utf-8")
        with self.lock:
            dead = []
            for q in self.subscribers:
                try:
                    q.put_nowait(msg)
                except queue.Full:
                    dead.append(q)
            for q in dead:
                if q in self.subscribers:
                    self.subscribers.remove(q)


class BonesGcsNode(Node):
    def __init__(self, state: SharedState) -> None:
        super().__init__("bones_gcs_server")
        self.declare_parameter("port", 8080)
        self.declare_parameter("gcs_dir", str(DEFAULT_GCS_DIR))
        self.state = state

        self.cmd_pub = self.create_publisher(String, "/bones/cmd", 20)
        self.manual_pub = self.create_publisher(Twist, "/bones/manual_vel", 20)
        self.mission_pub = self.create_publisher(String, "/bones/mission_cmd", 10)
        self.vfx_pub = self.create_publisher(String, "/bones/vfx_cmd", 10)

        self.create_subscription(String, "/bones/telemetry", self._on_telem, 20)
        self.create_subscription(String, "/bones/alerts", self._on_alert, 20)
        self.create_subscription(String, "/bones/vfx_event", self._on_vfx, 20)

        for key, topic in CAMERA_TOPICS.items():
            self.create_subscription(Image, topic, lambda msg, k=key: self._on_image(k, msg), 2)

        self.get_logger().info("Bones GCS ROS 2 bridge initialized")

    def _on_telem(self, msg: String) -> None:
        try:
            d = json.loads(msg.data)
        except Exception:
            return
        with self.state.lock:
            self.state.telemetry = d
        self.state.broadcast("telemetry", d)

    def _on_alert(self, msg: String) -> None:
        try:
            d = json.loads(msg.data)
        except Exception:
            return
        with self.state.lock:
            self.state.alerts.append(d)
            self.state.alerts = self.state.alerts[-60:]
        self.state.broadcast("alert", d)

    def _on_vfx(self, msg: String) -> None:
        try:
            d = json.loads(msg.data)
        except Exception:
            return
        with self.state.lock:
            self.state.vfx_active = d.get("active", [])
        self.state.broadcast("vfx", d)

    def _on_image(self, key: str, msg: Image) -> None:
        try:
            arr = np.frombuffer(msg.data, dtype=np.uint8)
            h, w = msg.height, msg.width
            enc = msg.encoding.lower()
            if "rgb8" in enc:
                frame = arr.reshape((h, w, 3))
                frame = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
            elif "bgr8" in enc:
                frame = arr.reshape((h, w, 3))
            elif "rgba" in enc:
                frame = arr.reshape((h, w, 4))
                frame = cv2.cvtColor(frame, cv2.COLOR_RGBA2BGR)
            else:
                return
            # Skip occasional blank clear-color frames emitted by software Ogre2 on VMs
            if float(frame.std()) < 10.0:
                return
            ok, buf = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), 76])
            if ok:
                with self.state.lock:
                    self.state.frames[key] = buf.tobytes()
                    self.state.frame_stamp[key] = time.time()
        except Exception:
            pass

    def publish_cmd(self, payload: dict) -> None:
        m = String()
        m.data = json.dumps(payload)
        self.cmd_pub.publish(m)

    def publish_manual(self, payload: dict) -> None:
        t = Twist()
        t.linear.x = float(payload.get("vx", 0.0))
        t.linear.y = float(payload.get("vy", 0.0))
        t.linear.z = float(payload.get("vz", 0.0))
        t.angular.z = float(payload.get("wz", 0.0))
        self.manual_pub.publish(t)

    def publish_mission(self, payload: dict) -> None:
        m = String()
        m.data = json.dumps(payload)
        self.mission_pub.publish(m)

    def publish_vfx(self, payload: dict) -> None:
        m = String()
        m.data = json.dumps(payload)
        self.vfx_pub.publish(m)


def make_handler(node: BonesGcsNode, state: SharedState, gcs_dir: Path):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):
            return  # Keep terminal clean

        def _send_json(self, obj: dict, code: int = 200) -> None:
            raw = json.dumps(obj).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(raw)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(raw)

        def _read_json(self) -> dict:
            length = int(self.headers.get("Content-Length", "0"))
            if length <= 0:
                return {}
            try:
                return json.loads(self.rfile.read(length).decode("utf-8"))
            except Exception:
                return {}

        def do_GET(self) -> None:
            parsed = urlparse(self.path)
            path = parsed.path

            if path == "/api/state":
                with state.lock:
                    data = {
                        "telemetry": state.telemetry,
                        "alerts": state.alerts[-30:],
                        "vfx_active": state.vfx_active,
                        "map": config.BASE_MAP_FEATURES,
                        "waypoints": config.WAYPOINTS,
                        "cameras": list(CAMERA_TOPICS.keys()),
                    }
                self._send_json(data)
                return

            if path == "/api/stream":
                self.send_response(200)
                self.send_header("Content-Type", "text/event-stream")
                self.send_header("Cache-Control", "no-cache")
                self.send_header("Connection", "keep-alive")
                self.end_headers()
                q: queue.Queue = queue.Queue(maxsize=40)
                with state.lock:
                    state.subscribers.append(q)
                try:
                    # Send initial snapshot immediately
                    with state.lock:
                        init = f"event: telemetry\ndata: {json.dumps(state.telemetry)}\n\n".encode("utf-8")
                    self.wfile.write(init)
                    self.wfile.flush()
                    while True:
                        try:
                            chunk = q.get(timeout=1.5)
                            self.wfile.write(chunk)
                            self.wfile.flush()
                        except queue.Empty:
                            self.wfile.write(b": keepalive\n\n")
                            self.wfile.flush()
                except Exception:
                    pass
                finally:
                    with state.lock:
                        if q in state.subscribers:
                            state.subscribers.remove(q)
                return

            if path == "/api/camera":
                qs = parse_qs(parsed.query)
                cam = qs.get("feed", ["overview"])[0]
                if cam not in CAMERA_TOPICS:
                    cam = "overview"
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                try:
                    while True:
                        with state.lock:
                            jpg = state.frames[cam]
                        self.wfile.write(
                            b"--frame\r\nContent-Type: image/jpeg\r\n"
                            + f"Content-Length: {len(jpg)}\r\n\r\n".encode("ascii")
                            + jpg
                            + b"\r\n"
                        )
                        self.wfile.flush()
                        time.sleep(0.11)
                except Exception:
                    return

            if path == "/api/snapshot":
                qs = parse_qs(parsed.query)
                cam = qs.get("feed", ["overview"])[0]
                with state.lock:
                    jpg = state.frames.get(cam, state.frames["overview"])
                self.send_response(200)
                self.send_header("Content-Type", "image/jpeg")
                self.send_header("Content-Length", str(len(jpg)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(jpg)
                return

            # Static files from gcs/
            rel = "index.html" if path in ("/", "") else path.lstrip("/")
            fp = (gcs_dir / rel).resolve()
            if not str(fp).startswith(str(gcs_dir.resolve())) or not fp.is_file():
                self.send_error(HTTPStatus.NOT_FOUND)
                return
            mime, _ = mimetypes.guess_type(str(fp))
            raw = fp.read_bytes()
            self.send_response(200)
            self.send_header("Content-Type", mime or "application/octet-stream")
            self.send_header("Content-Length", str(len(raw)))
            self.send_header("Cache-Control", "no-cache")
            self.end_headers()
            self.wfile.write(raw)

        def do_POST(self) -> None:
            path = urlparse(self.path).path
            body = self._read_json()

            if path == "/api/cmd":
                node.publish_cmd(body)
                self._send_json({"ok": True, "echo": body})
                return
            if path == "/api/manual":
                node.publish_manual(body)
                self._send_json({"ok": True})
                return
            if path == "/api/mission":
                node.publish_mission(body)
                self._send_json({"ok": True, "echo": body})
                return
            if path == "/api/vfx":
                node.publish_vfx(body)
                self._send_json({"ok": True, "echo": body})
                return
            self.send_error(HTTPStatus.NOT_FOUND)

    return Handler


def main(args=None) -> None:
    rclpy.init(args=args)
    state = SharedState()
    node = BonesGcsNode(state)
    port = int(node.get_parameter("port").value)
    gcs_dir = Path(node.get_parameter("gcs_dir").value)

    server = ThreadingHTTPServer(("0.0.0.0", port), make_handler(node, state, gcs_dir))
    http_thread = threading.Thread(target=server.serve_forever, daemon=True)
    http_thread.start()
    node.get_logger().info(f"Bones Ground Control Station serving at http://localhost:{port} (dir={gcs_dir})")

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
