"""Background ROS 2 communication worker node for the Bones Desktop Control Panel."""

from __future__ import annotations

import json
import time

from geometry_msgs.msg import Twist
from PySide6.QtGui import QImage
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image as RosImage
from std_msgs.msg import Float64, String

class RosBridgeWorker(Node):
    """Masaüstü arayüzü için arka plan ROS 2 iletişim düğümü."""

    def __init__(self, on_telem, on_alert, on_image=None) -> None:
        super().__init__("bones_desktop_gui")
        self._on_telem = on_telem
        self._on_alert = on_alert
        self._on_image = on_image
        self._cam_sub = None
        self._cam_topic = ""
        self._last_img_ts = 0.0

        self.cmd_pub = self.create_publisher(String, "/bones/cmd", 20)
        self.manual_pub = self.create_publisher(Twist, "/bones/manual_vel", 20)
        self.mission_pub = self.create_publisher(String, "/bones/mission_cmd", 10)
        self.gimbal_pub = self.create_publisher(Float64, "/bones/gimbal_pitch/cmd", 10)

        self.create_subscription(String, "/bones/telemetry", self._cb_telem, 20)
        self.create_subscription(String, "/bones/alerts", self._cb_alert, 20)

    def set_camera_topic(self, topic: str | None) -> None:
        """Lazy camera subscribe: only renders in Gazebo while Kamera tab is open."""
        target = topic or ""
        if target == self._cam_topic:
            return
        if self._cam_sub is not None:
            try:
                self.destroy_subscription(self._cam_sub)
            except Exception:
                pass
            self._cam_sub = None
        self._cam_topic = target
        if target and self._on_image is not None:
            self._cam_sub = self.create_subscription(RosImage, target, self._cb_image, qos_profile_sensor_data)

    def _cb_image(self, msg: RosImage) -> None:
        now = time.monotonic()
        if (now - self._last_img_ts) < 0.066:  # ~15 fps smooth cap (still lazy when camera tab is closed)
            return
        self._last_img_ts = now
        try:
            if msg.width <= 0 or msg.height <= 0 or not msg.data:
                return
            step = int(msg.step) if msg.step else msg.width * 3
            raw = bytes(msg.data)
            qimg = QImage(raw, int(msg.width), int(msg.height), step, QImage.Format_RGB888).copy()
            if self._on_image is not None:
                self._on_image(qimg)
        except Exception:
            pass

    def _cb_telem(self, msg: String) -> None:
        try:
            self._on_telem(json.loads(msg.data))
        except Exception:
            pass

    def _cb_alert(self, msg: String) -> None:
        try:
            self._on_alert(json.loads(msg.data))
        except Exception:
            pass

    def send_cmd(self, payload: dict) -> None:
        m = String()
        m.data = json.dumps(payload)
        self.cmd_pub.publish(m)

    def send_manual(self, vx: float, vy: float, vz: float, wz: float) -> None:
        t = Twist()
        t.linear.x = float(vx)
        t.linear.y = float(vy)
        t.linear.z = float(vz)
        t.angular.z = float(wz)
        self.manual_pub.publish(t)

    def send_mission(self, payload: dict) -> None:
        m = String()
        m.data = json.dumps(payload)
        self.mission_pub.publish(m)

    def send_gimbal_pitch(self, pitch_rad: float) -> None:
        m = Float64()
        m.data = float(max(-0.52, min(1.05, pitch_rad)))
        self.gimbal_pub.publish(m)


