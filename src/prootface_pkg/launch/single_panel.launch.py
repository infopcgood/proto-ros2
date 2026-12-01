"""One panel using the repository's original 8 x 150 ordered wiring."""
import os
from pathlib import Path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, EnvironmentVariable
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share=FindPackageShare('prootface_pkg')
    arguments=[
        DeclareLaunchArgument('core_root',default_value=str(Path.home()/'prootface')),
        DeclareLaunchArgument('backend',default_value='ws',choices=['ws','opencv','none']),
        DeclareLaunchArgument('input_mode',default_value='replay',choices=['replay','live','demo']),
        DeclareLaunchArgument('start_dispatcher',default_value='true'),
        DeclareLaunchArgument('web_port',default_value='8080'),
        DeclareLaunchArgument('check_smi_devices',default_value='true'),
    ]
    pipeline=IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([share,'launch','face.launch.py'])),
        launch_arguments={
            'backend':LaunchConfiguration('backend'),
            'input_mode':LaunchConfiguration('input_mode'),
            'start_dispatcher':LaunchConfiguration('start_dispatcher'),
            'web_port':LaunchConfiguration('web_port'),
            'check_smi_devices':LaunchConfiguration('check_smi_devices'),
            'panel_map':PathJoinSubstitution([share,'config','single-panel-256x144.json']),
            'driver_strips':'8','side_width':'256','side_height':'144',
        }.items())
    # Select the pure-Python core checkout without replacing the ROS interpreter.
    select_core=SetEnvironmentVariable('PYTHONPATH',value=[
        LaunchConfiguration('core_root'),os.pathsep,EnvironmentVariable('PYTHONPATH',default_value='')])
    explicit_core=SetEnvironmentVariable('PROOTFACE_CORE_ROOT',value=LaunchConfiguration('core_root'))
    return LaunchDescription(arguments+[select_core,explicit_core,pipeline])
