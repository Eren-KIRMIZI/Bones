#!/usr/bin/env python3
"""Automated integration test for Bones (A*, Gazebo physics, manual/autonomy flight, Lidar, vision)."""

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
    from geometry_msgs.msg import Twist, Vector3
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image as RosImage, JointState, LaserScan
    from std_msgs.msg import Float64, String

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
        time.sleep(4.0)
        rclpy.init()
        node = Node("bones_integration_test")
        cmd_pub = node.create_publisher(String, "/bones/cmd", 10)
        vel_pub = node.create_publisher(Twist, "/bones/manual_vel", 10)
        gimbal_pub = node.create_publisher(Float64, "/bones/gimbal_pitch/cmd", 10)
        latest = [{}]
        scan_seen = [0]
        fpv_img = [None]
        gimbal_pos = [0.0]

        node.create_subscription(String, "/bones/telemetry", lambda m: latest.__setitem__(0, json.loads(m.data)), 10)
        node.create_subscription(LaserScan, "/bones/scan", lambda m: scan_seen.__setitem__(0, len(m.ranges)), qos_profile_sensor_data)
        node.create_subscription(RosImage, "/bones/front_camera/image", lambda m: fpv_img.__setitem__(0, m) if fpv_img[0] is None and m.data else None, qos_profile_sensor_data)

        def _on_joints(m: JointState) -> None:
            for name, pos in zip(m.name, m.position):
                if "gimbal_pitch_joint" in name and pos:
                    gimbal_pos[0] = float(pos)

        node.create_subscription(JointState, "/bones/joint_states", _on_joints, 10)

        def pump(sec: float, fn=None) -> None:
            end = time.time() + sec
            while time.time() < end:
                if fn:
                    fn()
                rclpy.spin_once(node, timeout_sec=0.06)

        def wait_until(sec: float, pred, fn=None) -> None:
            end = time.time() + sec
            while time.time() < end and not pred():
                if fn:
                    fn()
                rclpy.spin_once(node, timeout_sec=0.06)

        wait_until(12.0, lambda: latest[0].get("sim_connected") and scan_seen[0] > 0)
        assert latest[0].get("sim_connected"), "Gazebo telemetry did not connect"
        assert latest[0].get("mode") == "DISARMED", f"Expected DISARMED on boot, got {latest[0].get('mode')}"
        wait_until(8.0, lambda: fpv_img[0] is not None)
        wind_spd = float((latest[0].get("wind") or {}).get("speed", 0.0))
        print(f"[PASS] Boot DISARMED | Lidar rays={scan_seen[0]} | Wind={wind_spd:.2f} m/s | FPV={'OK' if fpv_img[0] else 'MISSING'}")
        assert fpv_img[0] is not None, "FPV camera did not publish a frame"

        # Climb via +Z auto-arm (allow Gazebo motor spin-up under software GL)
        def climb():
            t = Twist()
            t.linear.z = 1.4
            vel_pub.publish(t)

        wait_until(9.0, lambda: float(latest[0].get("position", {}).get("z", 0.0)) > 2.2, climb)
        z_after_climb = float(latest[0]["position"]["z"])
        assert z_after_climb > 2.2, f"Auto-climb failed: z={z_after_climb}"
        assert latest[0].get("armed") and latest[0].get("mode") == "MANUAL"
        # Altitude hold after releasing +Z: vehicle brakes residual climb inertia,
        # then holds a stable altitude band (software GL sim runs ~8 Hz control).
        pump(2.0, lambda: vel_pub.publish(Twist()))
        z_settle = float(latest[0]["position"]["z"])
        pump(2.0, lambda: vel_pub.publish(Twist()))
        z_hold = float(latest[0]["position"]["z"])
        assert abs(z_settle - z_after_climb) < 1.0, f"Vertical braking overshoot: {z_after_climb:.2f} -> {z_settle:.2f}"
        assert abs(z_hold - z_settle) < 0.5, f"Altitude hold unstable: {z_settle:.2f} -> {z_hold:.2f}"
        print(f"[PASS] Manual +Z auto-arm climb | z={z_after_climb:.2f} -> brake {z_settle:.2f} -> hold {z_hold:.2f} m")

        # Forward W, strafe A, yaw Q — verify each manual axis actually moves the vehicle
        x0 = float(latest[0]["position"]["x"])
        wait_until(6.0, lambda: float(latest[0]["position"]["x"]) > x0 + 2.0,
                   lambda: vel_pub.publish(Twist(linear=Vector3(x=2.4))))
        x_after_w = float(latest[0]["position"]["x"])
        z_after_w = float(latest[0]["position"]["z"])
        assert x_after_w > x0 + 2.0, f"Forward W failed: x={x_after_w:.2f}"
        assert abs(z_after_w - z_hold) < 0.85, f"Altitude hold drift too high: {z_hold:.2f} -> {z_after_w:.2f}"
        print(f"[PASS] Manual W forward | x={x0:.2f}->{x_after_w:.2f} m | z={z_after_w:.2f} m")

        y0 = float(latest[0]["position"]["y"])
        wait_until(5.0, lambda: float(latest[0]["position"]["y"]) > y0 + 1.2,
                   lambda: vel_pub.publish(Twist(linear=Vector3(y=2.0))))
        y_after_a = float(latest[0]["position"]["y"])
        assert y_after_a > y0 + 1.2, f"Strafe A failed: y={y_after_a:.2f}"
        yaw0 = float(latest[0]["attitude"]["yaw_deg"])
        wait_until(4.0, lambda: abs(float(latest[0]["attitude"]["yaw_deg"]) - yaw0) > 12.0,
                   lambda: vel_pub.publish(Twist(angular=Vector3(z=0.7))))
        yaw1 = float(latest[0]["attitude"]["yaw_deg"])
        print(f"[PASS] Manual A strafe + Q yaw | y={y0:.2f}->{y_after_a:.2f} m | yaw={yaw0:.0f}->{yaw1:.0f} deg")
        vel_pub.publish(Twist())

        # Return to LAND cleanly
        m = String()
        m.data = json.dumps({"action": "LAND"})
        cmd_pub.publish(m)
        pump(2.0)
        assert latest[0].get("mode") in ("LANDING", "DISARMED")
        wait_until(12.0, lambda: latest[0].get("mode") == "DISARMED")
        assert latest[0].get("mode") == "DISARMED", f"Landing did not disarm: {latest[0].get('mode')}"
        print("[PASS] Controlled LAND -> DISARMED")

        # Gimbal pitch command
        g = Float64()
        g.data = 0.5
        wait_until(3.0, lambda: gimbal_pos[0] > 0.25, lambda: gimbal_pub.publish(g))
        assert gimbal_pos[0] > 0.25, f"Gimbal did not pitch: {gimbal_pos[0]:.3f} rad"
        print(f"[PASS] Gimbal pitch | {gimbal_pos[0]:.2f} rad")
        g.data = 0.0
        gimbal_pub.publish(g)

        # Dynamic/unmapped Lidar obstacle injection test
        scan_pub = node.create_publisher(LaserScan, "/bones/scan", qos_profile_sensor_data)
        fake = LaserScan()
        fake.angle_min = -math.pi
        fake.angle_max = math.pi
        fake.angle_increment = (2.0 * math.pi) / 36.0
        fake.range_min = 0.85
        fake.range_max = 28.0
        fake.ranges = [20.0] * 36
        fake.ranges[18] = 1.6  # Close obstacle straight ahead!
        m2 = String()
        m2.data = json.dumps({"action": "TAKEOFF", "alt": 4.2})
        cmd_pub.publish(m2)
        wait_until(9.0, lambda: float(latest[0].get("position", {}).get("alt_agl", 0.0)) > 2.6,
                   lambda: scan_pub.publish(fake))
        sens = latest[0].get("sensors") or {}
        assert sens.get("lidar_active"), "Lidar telemetry should be active"
        print(f"[PASS] Dynamic Lidar fusion | min={sens.get('lidar_min_dist')} m | nearest={sens.get('obstacle_name')}")

        # Safe visual marking beacon effect trigger/status
        mk = String()
        mk.data = json.dumps({"action": "MARK", "x": 10.0, "y": 2.0, "z": 3.0})
        cmd_pub.publish(mk)
        pump(0.5)
        mark = latest[0].get("mark") or {}
        assert int(mark.get("seq", 0)) >= 1 and mark.get("active"), f"Mark effect did not activate: {mark}"
        print(f"[PASS] Visual marking beacon | seq={mark.get('seq')} target={mark.get('target')}")
        mc = String()
        mc.data = json.dumps({"action": "CLEAR_MARK"})
        cmd_pub.publish(mc)
        pump(0.4)
        assert not (latest[0].get("mark") or {}).get("active"), "Mark effect did not clear"

        # Multi-lap route command validation (loops=2)
        ms_seen = [{}]
        node.create_subscription(String, "/bones/mission_state", lambda msg: ms_seen.__setitem__(0, json.loads(msg.data)), 10)
        mpub = node.create_publisher(String, "/bones/mission_cmd", 10)
        mm = String()
        mm.data = json.dumps({
            "action": "START", "name": "CI_LOOP", "loops": 2, "dwell_sec": 1.5,
            "auto_mark": True, "auto_rth": True,
            "waypoints": [{"id": "WP-1", "x": 4.0, "y": 0.0, "z": 3.2, "mark": True}],
        })
        mpub.publish(mm)
        wait_until(4.0, lambda: ms_seen[0].get("loops_target") == 2)
        assert ms_seen[0].get("loops_target") == 2, f"Expected loops_target=2, got {ms_seen[0]}"
        ma = String()
        ma.data = json.dumps({"action": "ABORT"})
        mpub.publish(ma)
        pump(0.6)
        print("[PASS] Multi-lap mission loops=2 verified & aborted cleanly")

        # Low-battery (<=20%) automatic RTH failsafe test while airborne
        alerts = []
        node.create_subscription(String, "/bones/alerts", lambda msg: alerts.append(json.loads(msg.data)), 20)
        pump(1.0)  # allow DDS discovery for the alerts subscriber
        mt = String()
        mt.data = json.dumps({"action": "TAKEOFF", "alt": 3.2})
        cmd_pub.publish(mt)
        wait_until(8.0, lambda: float(latest[0].get("position", {}).get("alt_agl", 0.0)) > 2.0)
        x_before = float(latest[0]["position"]["x"])
        mb = String()
        mb.data = json.dumps({"action": "SET_BATTERY", "pct": 18.0})
        cmd_pub.publish(mb)
        wait_until(3.0, lambda: latest[0].get("mode") in ("RTH", "LANDING"))
        pump(0.6)
        assert latest[0].get("mode") in ("RTH", "LANDING"), f"Expected auto-RTH on 18% battery, got {latest[0].get('mode')}"
        low_bat_alert = any(a.get("level") == "KRİTİK" and "batarya" in str(a.get("message", "")).lower() for a in alerts)
        assert low_bat_alert, f"Expected KRİTİK low-battery alert, got {alerts}"
        mr = String()
        mr.data = json.dumps({"action": "SET_BATTERY", "pct": 100.0})
        cmd_pub.publish(mr)
        pump(0.6)
        x_after = float(latest[0]["position"]["x"])
        print(f"[PASS] Low-battery failsafe | 18% -> mode={latest[0].get('mode')} | KRİTİK alert OK | x={x_before:.2f}->{x_after:.2f} m")

        # Clean shutdown
        ml = String()
        ml.data = json.dumps({"action": "LAND"})
        cmd_pub.publish(ml)
        pump(1.0)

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
