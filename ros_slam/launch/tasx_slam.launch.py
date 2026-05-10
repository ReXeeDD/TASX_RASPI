# -*- coding: utf-8 -*-
"""
tasx_slam.launch.py — full ROS 2 SLAM stack for the TASX robot.

Spawns, under one ros2 launch:

  • ydlidar_node           (YDLIDAR X2 → /scan)
  • odom_bridge_node       (UDP 5100 → /odom + TF odom→base_link, base_link→laser)
  • cmd_vel_bridge_node    (/cmd_vel → UDP 5101)
  • slam_toolbox (async)   (subscribes /scan, publishes /map + TF map→odom)
  • rviz2                  (visualization)

Pre-conditions on the Pi:
  • hardware_main_no_imu.py is already running in another terminal
    (it broadcasts on UDP 5100 and listens on UDP 5101).
  • YDLIDAR X2 is plugged in on /dev/ttyUSB0 (override with TASX_LIDAR_PORT).

Usage:
  pixi run -e ros slam
  # optional flags:
  pixi run -e ros slam rviz:=false
  pixi run -e ros slam lidar_port:=/dev/ttyUSB1
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def _here():
    return os.path.dirname(os.path.abspath(__file__))


def _root():
    # …/ros_slam/launch → …/ros_slam
    return os.path.dirname(_here())


def generate_launch_description():
    ros_slam_dir = _root()
    nodes_dir    = os.path.join(ros_slam_dir, "nodes")
    config_file  = os.path.join(ros_slam_dir, "config", "slam_toolbox_params.yaml")
    rviz_file    = os.path.join(ros_slam_dir, "config", "tasx.rviz")

    # ── Launch arguments ────────────────────────────────────────────────────
    rviz_arg = DeclareLaunchArgument(
        "rviz", default_value="true",
        description="Open RViz with the saved TASX view"
    )
    lidar_port_arg = DeclareLaunchArgument(
        "lidar_port", default_value="/dev/serial/by-path/platform-fd500000.pcie-pci-0000:01:00.0-usb-0:1.1:1.0-port0",
        description="Serial device for the YDLIDAR X2"
    )

    rviz       = LaunchConfiguration("rviz")
    lidar_port = LaunchConfiguration("lidar_port")

    # ── Custom python nodes (run as plain processes — they aren't packaged
    #    as an ament_python install, just scripts inside the project tree). ──
    ydlidar = ExecuteProcess(
        cmd=["python", os.path.join(nodes_dir, "ydlidar_node.py")],
        name="ydlidar_node",
        output="screen",
        additional_env={"TASX_LIDAR_PORT": lidar_port},
    )

    odom_bridge = ExecuteProcess(
        cmd=["python", os.path.join(nodes_dir, "odom_bridge_node.py")],
        name="odom_bridge_node",
        output="screen",
    )

    cmd_vel_bridge = ExecuteProcess(
        cmd=["python", os.path.join(nodes_dir, "cmd_vel_bridge_node.py")],
        name="cmd_vel_bridge_node",
        output="screen",
    )

    # ── slam_toolbox (async online) ────────────────────────────────────────
    slam_toolbox = Node(
        package="slam_toolbox",
        executable="async_slam_toolbox_node",
        name="slam_toolbox",
        output="screen",
        parameters=[
            config_file,
            {"use_sim_time": False},
        ],
    )

    # ── RViz (optional) ────────────────────────────────────────────────────
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        arguments=["-d", rviz_file],
        output="screen",
        condition=IfCondition(PythonExpression(["'", rviz, "' == 'true'"])),
    )

    return LaunchDescription([
        rviz_arg,
        lidar_port_arg,
        ydlidar,
        odom_bridge,
        cmd_vel_bridge,
        slam_toolbox,
        rviz_node,
    ])
