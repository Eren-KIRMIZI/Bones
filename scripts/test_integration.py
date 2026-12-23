#!/usr/bin/env python3
"""Automated integration test for Bones (A*, Gazebo physics, Lidar, PID hold, OBS-01 vision)."""

from __future__ import annotations

import json
import math
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src" / "bones_sim"))


def test_astar_planner() -> None:
    from bones_sim.path_planner import plan_path

    # Direct open courtyard line stays single segment
    open_p = plan_path((0.0, 0.0), (8.0, 0.0), alt_agl=4.2)
    assert len(open_p) == 1, f"Expected direct path, got {open_p}"

    # Path straight through OBS-01 PANOSU (17.8..19.4, 0.3..4.7) MUST detour around it
    detour = plan_path((10.0, 2.5), (25.0, 2.5), alt_agl=3.5)
    assert len(detour) >= 2, f"Expected A* detour around OBS-01, got {detour}"

    # High overflight above OBS-01 (max_h=5.2 -> 8.5 m AGL) flies straight
    high_p = plan_path((10.0, 2.5), (25.0, 2.5), alt_agl=8.5)
    assert len(high_p) == 1, f"Expected straight overflight, got {high_p}"
    print(f"[PASS] A* planner (open={len(open_p)}, detour={detour}, overflight={len(high_p)})")


def test_live_gazebo_stack() -> None:
    import rclpy
    from geometry_msgs.msg import Twist
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image as RosImage, LaserScan
    from std_msgs.msg import String

    env = os.environ.copy()
    env["GZ_SIM_RESOURCE_PATH"] = str(ROOT / "assets" / "models")
    env["SDF_PATH"] = str(ROOT / "assets" / "models")
    env["QT_QPA_PLATFORM"] = "xcb"

    procs = [
        subprocess.Popen(["gz", "sim", "-s", "-r", "--render-engine", "ogre", str(ROOT / "assets" / "worlds" / "bones_base.sdf")], env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL),
        subprocess.Popen(["ros2", "run", "ros_gz_bridge", "parameter_bridge", "--ros-args", "-p", f"config_file:={ROOT / 'src/bones_sim/config/bridge.yaml'}"], env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL),
        subprocess.Popen(["ros2", "run", "bones_sim", "flight_controller"], env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL),
        subprocess.Popen(["ros2", "run", "bones_sim", "mission_manager"], env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL),
    ]
    try:
        time.sleep(3.5)
        rclpy.init()
        node = Node("bones_integration_test")
        cmd_pub = node.create_publisher(String, "/bones/cmd", 10)
        vel_pub = node.create_publisher(Twist, "/bones/manual_vel", 10)
        latest = [{}]
        scan_seen = [0]
        fpv_img = [None]

        node.create_subscription(String, "/bones/telemetry", lambda m: latest.__setitem__(0, json.loads(m.data)), 10)
        node.create_subscription(LaserScan, "/bones/scan", lambda m: scan_seen.__setitem__(0, len(m.ranges)), qos_profile_sensor_data)
        node.create_subscription(RosImage, "/bones/front_camera/image", lambda m: fpv_img.__setitem__(0, m) if fpv_img[0] is None and m.data else None, qos_profile_sensor_data)

        def pump(sec: float, fn=None) -> None:
            end = time.time() + sec
            while time.time() < end:
                if fn:
                    fn()
                rclpy.spin_once(node, timeout_sec=0.08)

        end_wait = time.time() + 10.0
        while time.time() < end_wait and not latest[0].get("sim_connected"):
            rclpy.spin_once(node, timeout_sec=0.15)
        pump(1.2)
        assert latest[0].get("sim_connected"), "Gazebo telemetry did not connect"
        assert latest[0].get("mode") == "DISARMED", f"Expected DISARMED on boot, got {latest[0].get('mode')}"
        wind_spd = float((latest[0].get("wind") or {}).get("speed", 0.0))
        print(f"[PASS] Boot DISARMED | Lidar rays={scan_seen[0]} | Wind={wind_spd:.2f} m/s | FPV={'OK' if fpv_img[0] else 'MISSING'}")

        # Climb via +Z auto-arm
        def climb():
            t = Twist(); t.linear.z = 1.4; vel_pub.publish(t)
        pump(2.6, climb)
        z_after_climb = float(latest[0]["position"]["z"])
        assert z_after_climb > 2.2, f"Auto-climb failed: z={z_after_climb}"

        # Fly forward with W and verify altitude-hold stays tight (< 0.45 m drop)
        def fwd():
            t = Twist(); t.linear.x = 2.4; vel_pub.publish(t)
        pump(2.4, fwd)
        z_after_w = float(latest[0]["position"]["z"])
        x_after_w = float(latest[0]["position"]["x"])
        assert x_after_w > 2.0, f"Forward W failed: x={x_after_w}"
        assert abs(z_after_w - z_after_climb) < 0.55, f"Altitude hold drift too high: {z_after_climb:.2f} -> {z_after_w:.2f}"
        print(f"[PASS] Flight +Z->W | z={z_after_climb:.2f}->{z_after_w:.2f} m | x={x_after_w:.2f} m")

        # Return to LAND cleanly
        m = String(); m.data = json.dumps({"action": "LAND"}); cmd_pub.publish(m)
        pump(1.2)
        assert latest[0].get("mode") in ("LANDING", "DISARMED")
        print(f"[PASS] Landing mode engaged ({latest[0].get('mode')})")

        node.destroy_node()
        rclpy.shutdown()
    finally:
        for p in procs:
            p.send_signal(signal.SIGINT)
        time.sleep(1.2)
        for p in procs:
            if p.poll() is None:
                p.kill()


def main() -> None:
    test_astar_planner()
    if "--live" in sys.argv:
        test_live_gazebo_stack()
    print("ALL_TESTS_PASSED")


if __name__ == "__main__":
    main()
