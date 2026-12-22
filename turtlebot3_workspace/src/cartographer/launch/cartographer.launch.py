"""Cartographer 2D SLAM for the TurtleBot3 Waffle Pi bringup.

bringup (odom->base_footprint, /odom) 과 라이다 (/scan) 가 먼저 떠 있어야 함.

Usage:
  ros2 launch tb3_cartographer cartographer.launch.py
  ros2 launch tb3_cartographer cartographer.launch.py rviz:=true
  ros2 launch tb3_cartographer cartographer.launch.py resolution:=0.03 publish_period_sec:=0.5
  ros2 launch tb3_cartographer cartographer.launch.py \
      configuration_directory:=/path/to/dir configuration_basename:=my.lua
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_share = FindPackageShare('tb3_cartographer')

    use_sim_time = LaunchConfiguration('use_sim_time')
    configuration_directory = LaunchConfiguration('configuration_directory')
    configuration_basename = LaunchConfiguration('configuration_basename')
    resolution = LaunchConfiguration('resolution')
    publish_period_sec = LaunchConfiguration('publish_period_sec')
    scan_topic = LaunchConfiguration('scan_topic')
    odom_topic = LaunchConfiguration('odom_topic')
    rviz = LaunchConfiguration('rviz')

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='Use /clock from a simulator'),
        DeclareLaunchArgument(
            'configuration_directory',
            default_value=PathJoinSubstitution([pkg_share, 'config']),
            description='Folder that holds the Cartographer .lua file'),
        DeclareLaunchArgument(
            'configuration_basename', default_value='tb3_2d.lua',
            description='Cartographer .lua file name'),
        DeclareLaunchArgument(
            'resolution', default_value='0.05',
            description='/map cell size (m)'),
        DeclareLaunchArgument(
            'publish_period_sec', default_value='1.0',
            description='/map publish period (s)'),
        DeclareLaunchArgument(
            'scan_topic', default_value='scan',
            description='LaserScan input topic'),
        DeclareLaunchArgument(
            'odom_topic', default_value='odom',
            description='Odometry input topic (use_odometry = true in the .lua)'),
        DeclareLaunchArgument(
            'rviz', default_value='false',
            description='Start RViz (bringup.rviz)'),

        # 1) SLAM: /scan + /odom -> submaps, map->odom TF
        # (our node: the installed cartographer_ros one dies on duplicate gflags)
        Node(
            package='tb3_cartographer',
            executable='cartographer_node',
            name='cartographer_node',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
            arguments=[
                '-configuration_directory', configuration_directory,
                '-configuration_basename', configuration_basename,
            ],
            remappings=[
                ('scan', scan_topic),
                ('odom', odom_topic),
            ],
        ),

        # 2) Submaps -> /map (OccupancyGrid)
        Node(
            package='cartographer_ros',
            executable='cartographer_occupancy_grid_node',
            name='cartographer_occupancy_grid_node',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
            arguments=[
                '-resolution', resolution,
                '-publish_period_sec', publish_period_sec,
            ],
        ),

        # 3) Visualization (add a Map display on /map)
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', PathJoinSubstitution(
                [FindPackageShare('bringup'), 'rviz', 'bringup.rviz'])],
            parameters=[{'use_sim_time': use_sim_time}],
            condition=IfCondition(rviz),
        ),
    ])
