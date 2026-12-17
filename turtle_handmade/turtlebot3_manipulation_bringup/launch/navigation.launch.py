from pathlib import Path
from ament_index_python.packages import get_package_share_directory as share
from nav2_common.launch import ReplaceString, RewrittenYaml
from launch.conditions import IfCondition
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            SetLaunchConfiguration)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from waffle_identity import configure_robot, robot_argument


def configure_navigation(context, params):
    actions = []
    if not IfCondition(LaunchConfiguration('use_sim_time')).evaluate(context):
        name, actions = configure_robot(context)
        if name:
            # ROS domains isolate topics, but AMCL otherwise shares one pose file.
            ros_home = Path(context.environment.get('ROS_HOME') or Path.home() / '.ros').expanduser()
            ros_home.mkdir(parents=True, exist_ok=True)
            params = RewrittenYaml(source_file=params, param_rewrites={
                'amcl.ros__parameters.saved_pose_filepath': str(ros_home / f'{name}_amcl_pose.yaml'),
                'amcl.ros__parameters.initialize_at_saved_pose': 'false',
            }, convert_types=True)
    return [*actions, SetLaunchConfiguration('waffle_nav2_params', params)]


def generate_launch_description():
    params = ReplaceString(
        source_file=str(Path(share('turtlebot3_manipulation_bringup'))/'config/nav2.yaml'),
        replacements={'["voxel_layer", "inflation_layer"]': '["voxel_layer", "nvblox_layer", "inflation_layer"]'},
        condition=IfCondition(LaunchConfiguration('nvblox')))
    return LaunchDescription([
        DeclareLaunchArgument('nvblox', default_value='false'),
        DeclareLaunchArgument('map', description='Absolute path to the saved map YAML'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        robot_argument(),
        OpaqueFunction(function=configure_navigation, args=[params]),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            str(Path(share('nav2_bringup')) / 'launch/bringup_launch.py')), launch_arguments={
                'map': LaunchConfiguration('map'), 'use_sim_time': LaunchConfiguration('use_sim_time'),
                'params_file': LaunchConfiguration('waffle_nav2_params'),
                'use_keepout_zones': 'false', 'use_speed_zones': 'false',
            }.items()),
    ])
