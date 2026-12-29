"""Inspect frame geometry using mock controllers and optional RViz."""

import sys
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    share = Path(get_package_share_directory('planar_scara_test'))
    return LaunchDescription([
        DeclareLaunchArgument('square', default_value='a8'),
        DeclareLaunchArgument('diagnostic_rviz', default_value='true'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / 'launch/planar.launch.py')),
            launch_arguments={'gui': 'false', 'rviz': 'false'}.items(),
        ),
        ExecuteProcess(
            cmd=['rviz2', '-d', str(share / 'rviz/frame_diagnostics.rviz')],
            condition=IfCondition(LaunchConfiguration('diagnostic_rviz')),
            output='screen',
        ),
        ExecuteProcess(
            cmd=[
                sys.executable, '-m', 'planar_scara_test.frame_diagnostics',
                '--ros-args', '-p', ['square:=', LaunchConfiguration('square')],
            ],
            output='screen',
        ),
    ])
