"""One panel using the repository's original 8 x 150 ordered wiring."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share=FindPackageShare('prootface_pkg')
    arguments=[
        DeclareLaunchArgument('backend',default_value='ws',choices=['ws','opencv','none']),
        DeclareLaunchArgument('input_mode',default_value='replay',choices=['replay','live','demo']),
        DeclareLaunchArgument('start_dispatcher',default_value='true'),
        DeclareLaunchArgument('web_port',default_value='8080'),
    ]
    pipeline=IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([share,'launch','face.launch.py'])),
        launch_arguments={
            'backend':LaunchConfiguration('backend'),
            'input_mode':LaunchConfiguration('input_mode'),
            'start_dispatcher':LaunchConfiguration('start_dispatcher'),
            'web_port':LaunchConfiguration('web_port'),
            'panel_map':PathJoinSubstitution([share,'config','single-panel-256x144.json']),
            'driver_strips':'8','side_width':'256','side_height':'144',
        }.items())
    return LaunchDescription(arguments+[pipeline])
