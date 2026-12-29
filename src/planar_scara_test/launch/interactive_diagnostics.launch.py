"""Run the interactive planar controls with a single RViz instance."""

import os
import sys
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def set_mode(context):
    mode = LaunchConfiguration('mode').perform(context)
    if mode not in ('simulation', 'hardware'):
        raise RuntimeError('mode must be simulation or hardware')
    return [SetEnvironmentVariable('SCARA_BRIDGE_MODE', mode.upper())]


def generate_launch_description():
    share = Path(get_package_share_directory('planar_scara_test'))
    planar_arguments = {'gui': 'true', 'rviz': 'false'}
    geometry_file = os.environ.get('SCARA_GEOMETRY_FILE')
    if geometry_file:
        planar_arguments['geometry_file'] = geometry_file

    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='simulation'),
        OpaqueFunction(function=set_mode),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / 'launch/planar.launch.py')),
            launch_arguments=planar_arguments.items(),
        ),
        ExecuteProcess(
            cmd=['rviz2', '-d', str(share / 'rviz/frame_diagnostics.rviz')],
            output='screen',
        ),
        ExecuteProcess(
            cmd=[sys.executable, '-m', 'planar_scara_test.frame_diagnostics'],
            output='screen',
        ),
    ])
