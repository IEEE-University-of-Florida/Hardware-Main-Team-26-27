from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    rviz_config = str(Path(__file__).resolve().with_name('otos_debug.rviz'))
    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='/dev/ttyACM0'),
        ExecuteProcess(
            cmd=['ros2', 'run', 'micro_ros_agent', 'micro_ros_agent', 'serial',
                 '--dev', LaunchConfiguration('port')],
            output='screen',
        ),
        Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_config]),
    ])
