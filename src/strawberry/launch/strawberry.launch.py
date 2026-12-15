"""
strawberry.launch.py — ROS 2 launch file to start the strawberry perception pipeline.

What a ROS 2 launch file does:
  Instead of opening multiple terminals and typing long `ros2 run ... --ros-args ...`
  commands by hand, `ros2 launch strawberry strawberry.launch.py` starts both nodes
  (`zed_strawberry_detector.py` and `strawberry_viewer_node.py`) together and passes
  the YAML configuration file automatically.

Examples:
  # Default launch (starts ZED detector + RViz2 viewer):
  ros2 launch strawberry strawberry.launch.py

  # Launch with a custom TensorRT engine path:
  ros2 launch strawberry strawberry.launch.py engine_path:=/workspaces/isaac_ros-dev/AI-models/my_model.engine

  # Launch detector only, without starting the viewer node:
  ros2 launch strawberry strawberry.launch.py viewer:=false
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


# Fallback TensorRT engine path inside the Jetson container if neither the
# `STRAWBERRY_ENGINE_PATH` env var nor `engine_path:=...` CLI arg is provided.
DEFAULT_ENGINE = "/workspaces/isaac_ros-dev/AI-models/yolo26_strawberry_V4_fp16.engine"


def generate_launch_description():
    """Build and return the `LaunchDescription` read by `ros2 launch`."""
    # Allow overriding the default engine path via an environment variable if set:
    default_engine = os.environ.get("STRAWBERRY_ENGINE_PATH", DEFAULT_ENGINE)

    # `LaunchConfiguration` creates a placeholder bound to a command-line argument
    # declared below with `DeclareLaunchArgument` (e.g. `engine_path:=...`, `viewer:=...`).
    engine_path = LaunchConfiguration("engine_path")
    viewer = LaunchConfiguration("viewer")

    # Locate the installed `share/strawberry/config/zed_strawberry.yaml` file inside
    # the colcon `install/` tree (works regardless of your current directory).
    pkg_share = get_package_share_directory("strawberry")
    zed_strawberry_config = os.path.join(pkg_share, "config", "zed_strawberry.yaml")

    return LaunchDescription([
        # Register CLI arguments accepted by `ros2 launch strawberry strawberry.launch.py`:
        DeclareLaunchArgument(
            "engine_path",
            default_value=str(default_engine),
            description="Absolute path to the compiled TensorRT .engine file.",
        ),
        DeclareLaunchArgument(
            "viewer",
            default_value="true",
            description="Start strawberry_viewer_node for RViz2 overlay (true/false).",
        ),

        # Node 1: ZED camera capture + CUDA preprocessing + TensorRT YOLO26-seg inference.
        # Note on `parameters=[zed_strawberry_config, {"engine_path": engine_path}]`:
        # ROS 2 evaluates this list left-to-right, so all defaults come from
        # `zed_strawberry.yaml` first, and `{"engine_path": engine_path}` overrides
        # `engine_path` if the user passed `engine_path:=...` on the command line.
        Node(
            package="strawberry",
            executable="zed_strawberry_detector.py",
            name="zed_strawberry_detector",
            parameters=[zed_strawberry_config, {"engine_path": engine_path}],
            output="screen",
        ),

        # Node 2: Viewer node that overlays segmentation masks, contours, bounding
        # boxes, class_name, and confidence onto `/strawberry/debug_image` for RViz2.
        # `IfCondition(viewer)` only spawns this process when `viewer` is `"true"`.
        Node(
            package="strawberry",
            executable="strawberry_viewer_node.py",
            name="strawberry_viewer",
            output="screen",
            condition=IfCondition(viewer),
        ), 
    ])
