#!/usr/bin/env python3
"""Standalone trade-show demo: camera + TensorRT detector + 2D bbox overlay.

Does NOT launch autoaim_node, turret_yaw_mux or serial_bridge:
no commands are sent to turret, chassis, or firing hardware.

Examples:
  ros2 launch autoaim demo.launch.py camera:=zed
  ros2 launch autoaim demo.launch.py camera:=realsense
  ros2 launch autoaim demo.launch.py camera:=zed rviz:=false
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


DEFAULT_ENGINE = "/workspaces/isaac_ros-dev/AI-models/yolov26_keypoints.engine"


def generate_launch_description():
    share_dir = get_package_share_directory("autoaim")
    camera = LaunchConfiguration("camera")
    engine_path = LaunchConfiguration("engine_path")
    debug_every = ParameterValue(LaunchConfiguration("debug_every"), value_type=int)
    auto_exposure = ParameterValue(LaunchConfiguration("auto_exposure"), value_type=bool)
    rviz_config = os.path.join(share_dir, "rviz", "demo.rviz")

    # Overrides MUST follow the YAML file: those values take precedence.
    detector_overrides = {
        "engine_path": engine_path,
        "publish_debug_every": debug_every,
        "publish_json": False,
        "auto_exposure": auto_exposure,
        "enable_ros_logs": True,
    }

    return LaunchDescription([
        DeclareLaunchArgument(
            "camera", default_value="zed",
            description="Select zed or realsense (needs autoaim_realsense package)."),
        DeclareLaunchArgument(
            "engine_path", default_value=os.environ.get("AUTOAIM_ENGINE_PATH", DEFAULT_ENGINE),
            description="Absolute path to the TensorRT .engine file."),
        DeclareLaunchArgument(
            "debug_every", default_value="4",
            description="Publish the raw image every N frames (1=all, 0=off)."),
        DeclareLaunchArgument(
            "auto_exposure", default_value="true",
            description="Enable automatic exposure for variable trade-show lighting."),
        DeclareLaunchArgument(
            "rviz", default_value="true",
            description="Launch RViz2 with demo configuration."),

        # Detector: camera capture, TensorRT inference and /detector/armors.
        Node(
            package="autoaim",
            executable="zed_detector.py",
            name="zed_detector",
            parameters=[os.path.join(share_dir, "config", "zed.yaml"), detector_overrides],
            output="screen",
            condition=IfCondition(PythonExpression(["'", camera, "' == 'zed'"])),
        ),
        Node(
            package="autoaim_realsense",
            executable="realsense_detector",
            name="realsense_detector",
            parameters=[os.path.join(share_dir, "config", "realsense.yaml"), detector_overrides],
            output="screen",
            condition=IfCondition(PythonExpression(["'", camera, "' == 'realsense'"])),
        ),

        # Renders bounding boxes and the 4 armor corners over the camera image.
        Node(
            package="autoaim",
            executable="viewer_node.py",
            name="autoaim_viewer",
            parameters=[{"enable_ros_logs": True}],
            output="screen",
        ),

        # Image display listens to /tracker/debug_image; no TF necessary.
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2_demo",
            arguments=["-d", rviz_config],
            output="screen",
            condition=IfCondition(LaunchConfiguration("rviz")),
        ),
    ])
