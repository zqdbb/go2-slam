from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("api_url", default_value="http://127.0.0.1:8000"),
        DeclareLaunchArgument("camera_mode", default_value="sdk"),
        DeclareLaunchArgument("camera_topic", default_value="/frontvideostream"),
        DeclareLaunchArgument("sdk_interface", default_value=""),
        DeclareLaunchArgument("sdk_python_path", default_value=""),
        DeclareLaunchArgument("capture_command", default_value=""),
        DeclareLaunchArgument("execution_enabled", default_value="false"),
        Node(
            package="go2_inspection",
            executable="inspection_executor",
            name="go2_inspection_executor",
            output="screen",
            parameters=[{
                "api_url": LaunchConfiguration("api_url"),
                "camera_mode": LaunchConfiguration("camera_mode"),
                "camera_topic": LaunchConfiguration("camera_topic"),
                "sdk_interface": LaunchConfiguration("sdk_interface"),
                "sdk_python_path": LaunchConfiguration("sdk_python_path"),
                "capture_command": LaunchConfiguration("capture_command"),
                "execution_enabled": LaunchConfiguration("execution_enabled"),
            }],
        ),
    ])
