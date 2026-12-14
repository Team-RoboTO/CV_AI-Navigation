from pathlib import Path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('size', default_value='0.22', description='Tag edge length in meters'),
        ExecuteProcess(cmd=['python3', str(Path(__file__).with_name('apriltag_zed_bridge.py'))], output='screen'),
        ComposableNodeContainer(
            name='apriltag_zed_container', namespace='',
            package='rclcpp_components', executable='component_container_mt',
            composable_node_descriptions=[ComposableNode(
                package='isaac_ros_apriltag',
                plugin='nvidia::isaac_ros::apriltag::AprilTagNode',
                name='apriltag',
                parameters=[{'size': ParameterValue(LaunchConfiguration('size'), value_type=float)}],
                remappings=[('image', '/apriltag_input/image'),
                            ('camera_info', '/apriltag_input/camera_info')])],
            output='screen'),
    ])
