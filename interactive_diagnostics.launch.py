"""Unified simulation GUI and frame diagnostics: one MoveIt and one RViz."""
import os,sys
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription,ExecuteProcess,SetEnvironmentVariable,DeclareLaunchArgument,OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory
def generate_launch_description():
    root=os.path.dirname(os.path.abspath(__file__))
    def mode(context):
        value=LaunchConfiguration('mode').perform(context)
        if value not in ('simulation','hardware'):raise RuntimeError('mode must be simulation or hardware')
        return [SetEnvironmentVariable('SCARA_BRIDGE_MODE',value.upper())]
    return LaunchDescription([
        DeclareLaunchArgument('mode',default_value='simulation'),OpaqueFunction(function=mode),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('planar_scara_test'),'launch','planar.launch.py')),launch_arguments={
    'gui':'true',
    'rviz':'false',
    **({'geometry_file': os.environ['SCARA_GEOMETRY_FILE']}
       if os.environ.get('SCARA_GEOMETRY_FILE') else {})
}.items()),
        ExecuteProcess(cmd=['rviz2','-d',os.path.join(root,'frame_diagnostics.rviz')],output='screen'),
        ExecuteProcess(cmd=[sys.executable,os.path.join(root,'frame_diagnostics.py')],output='screen')])
