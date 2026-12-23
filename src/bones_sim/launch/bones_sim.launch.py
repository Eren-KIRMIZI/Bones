"""Unified launch file for Bones: Gazebo Sim 10, ros_gz_bridge, flight stack, VFX, and GCS."""

from __future__ import annotations

import os
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, SetEnvironmentVariable
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _detect_vmware_gpu() -> bool:
    for p in Path("/sys/class/drm").glob("card*/device/vendor"):
        try:
            if p.read_text(encoding="utf-8").strip().lower() == "0x15ad":
                return True
        except Exception:
            pass
    return False


def generate_launch_description() -> LaunchDescription:
    repo_root = Path(os.environ.get("BONES_ROOT", Path(__file__).resolve().parents[4]))
    # When running from installed share dir, fall back cleanly to cwd if needed
    if not (repo_root / "assets").exists():
        repo_root = Path.cwd()

    models_dir = str(repo_root / "assets" / "models")
    world_file = str(repo_root / "assets" / "worlds" / "bones_base.sdf")
    gui_cfg = str(repo_root / "config" / "bones_gui.config")
    gcs_dir = str(repo_root / "gcs")
    bridge_cfg = str(repo_root / "src" / "bones_sim" / "config" / "bridge.yaml")

    headless = LaunchConfiguration("headless")
    with_gcs = LaunchConfiguration("with_gcs")
    port = LaunchConfiguration("port")
    software_gl = os.environ.get("LIBGL_ALWAYS_SOFTWARE")
    if software_gl is None:
        software_gl = "1" if _detect_vmware_gpu() else "0"

    return LaunchDescription([
        DeclareLaunchArgument("headless", default_value="false", description="Run Gazebo without GUI window"),
        DeclareLaunchArgument("with_gcs", default_value="true", description="Launch Web Ground Control Station server"),
        DeclareLaunchArgument("port", default_value="8080", description="Ground Control Station HTTP port"),

        SetEnvironmentVariable("GZ_SIM_RESOURCE_PATH", models_dir),
        SetEnvironmentVariable("SDF_PATH", models_dir),
        # VMware SVGA drops/flickers Ogre2 draw calls; Mesa llvmpipe renders 100% cleanly.
        SetEnvironmentVariable("LIBGL_ALWAYS_SOFTWARE", software_gl),

        ExecuteProcess(
            cmd=["gz", "sim", "-s", "-r", world_file],
            output="screen",
            condition=IfCondition(headless),
        ),
        ExecuteProcess(
            cmd=["gz", "sim", "-r", "--gui-config", gui_cfg, world_file],
            output="screen",
            condition=UnlessCondition(headless),
        ),

        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            name="bones_gz_bridge",
            parameters=[{"config_file": bridge_cfg}],
            output="screen",
        ),
        Node(
            package="bones_sim",
            executable="flight_controller",
            name="bones_flight_controller",
            output="screen",
        ),
        Node(
            package="bones_sim",
            executable="mission_manager",
            name="bones_mission_manager",
            output="screen",
        ),
        Node(
            package="bones_sim",
            executable="vfx_manager",
            name="bones_vfx_manager",
            parameters=[{"models_dir": models_dir}],
            output="screen",
        ),
        Node(
            package="bones_sim",
            executable="gcs_server",
            name="bones_gcs_server",
            parameters=[{"port": port, "gcs_dir": gcs_dir}],
            output="screen",
            condition=IfCondition(with_gcs),
        ),
    ])
