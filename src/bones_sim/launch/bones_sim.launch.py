"""Unified launch file for Bones: Gazebo Sim 10, ros_gz_bridge, flight stack, VFX, and GCS."""

from __future__ import annotations

import os
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, SetEnvironmentVariable
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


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
    with_gui = LaunchConfiguration("with_gui")
    with_gcs = LaunchConfiguration("with_gcs")
    render_engine = LaunchConfiguration("render_engine")
    qt_platform = LaunchConfiguration("qt_platform")
    world = LaunchConfiguration("world")
    port = LaunchConfiguration("port")

    return LaunchDescription([
        DeclareLaunchArgument("headless", default_value="false", description="Run Gazebo without GUI window"),
        DeclareLaunchArgument("with_gui", default_value="true", description="Launch native PySide6 desktop control panel"),
        DeclareLaunchArgument("with_gcs", default_value="false", description="Launch optional Web Ground Control Station server"),
        DeclareLaunchArgument("render_engine", default_value="ogre", description="Gazebo render engine (VMware-safe fast default: ogre)"),
        DeclareLaunchArgument("qt_platform", default_value="xcb", description="Qt platform (xcb = XWayland, stable with OGRE 1)"),
        DeclareLaunchArgument("world", default_value=world_file, description="Full path to Gazebo SDF world file"),
        DeclareLaunchArgument("port", default_value="8080", description="Ground Control Station HTTP port"),

        SetEnvironmentVariable("QT_QPA_PLATFORM", qt_platform),
        SetEnvironmentVariable("GZ_SIM_RESOURCE_PATH", models_dir),
        SetEnvironmentVariable("SDF_PATH", models_dir),

        ExecuteProcess(
            cmd=["gz", "sim", "-s", "-r", "--render-engine", render_engine, world],
            output="screen",
            condition=IfCondition(headless),
        ),
        ExecuteProcess(
            cmd=["gz", "sim", "-r", "--render-engine", render_engine, "--gui-config", gui_cfg, world],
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
            executable="desktop_gui",
            name="bones_desktop_gui",
            output="screen",
            condition=IfCondition(with_gui),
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
