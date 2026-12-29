"""Standalone diagnostics atop existing mock launch; production launch unchanged."""
import os,sys
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription,ExecuteProcess,DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition
from ament_index_python.packages import get_package_share_directory
def generate_launch_description():
    root=os.path.dirname(os.path.abspath(__file__))
    return LaunchDescription([DeclareLaunchArgument('square',default_value='a8'),DeclareLaunchArgument('diagnostic_rviz',default_value='true'),IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('planar_scara_test'),'launch','planar.launch.py')),launch_arguments={'gui':'false','rviz':'false'}.items()),ExecuteProcess(cmd=['rviz2','-d',os.path.join(root,'frame_diagnostics.rviz')],condition=IfCondition(LaunchConfiguration('diagnostic_rviz')),output='screen'),ExecuteProcess(cmd=[sys.executable,os.path.join(root,'frame_diagnostics.py'),'--ros-args','-p',['square:=',LaunchConfiguration('square')]],output='screen')])
