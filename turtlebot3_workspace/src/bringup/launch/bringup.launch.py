"""Bring up the robot: description + base driver (+ optional RViz).

Usage:
  ros2 launch bringup bringup.launch.py
  ros2 launch bringup bringup.launch.py rviz:=true
  ros2 launch bringup bringup.launch.py params_file:=/path/to/my.yaml
  ros2 launch bringup bringup.launch.py hardware:=opencr port:=/dev/ttyACM0
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_share = FindPackageShare('bringup')

    use_sim_time = LaunchConfiguration('use_sim_time')
    params_file = LaunchConfiguration('params_file')
    rviz = LaunchConfiguration('rviz')
    hardware = LaunchConfiguration('hardware')
    port = LaunchConfiguration('port')

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='Use /clock from a simulator'),
        DeclareLaunchArgument(
            'params_file',
            default_value=PathJoinSubstitution([pkg_share, 'config', 'base_driver.yaml']),
            description='Parameter file for the base driver'),
        DeclareLaunchArgument(
            'rviz', default_value='false',
            description='Start RViz'),
        DeclareLaunchArgument(
            'hardware', default_value='fake',
            description='fake (PC only) or opencr (firmware/opencr_base)'),
        DeclareLaunchArgument(
            'port', default_value='/dev/ttyACM0',
            description='OpenCR USB serial port (hardware:=opencr)'),

        # 1) Robot description + static TF
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([pkg_share, 'launch', 'robot_state_publisher.launch.py'])),
            launch_arguments={'use_sim_time': use_sim_time}.items(),
        ),

        # 2) Base driver: /cmd_vel -> wheels, /odom, odom->base_footprint, /joint_states, /imu
        Node(
            package='bringup',
            executable='base_driver_node',
            name='base_driver',
            output='screen',
            parameters=[params_file, {
                'use_sim_time': use_sim_time,
                'hardware': hardware,
                'port': port,
            }],
        ),

        # 3) Sensors: add the lidar / IMU / camera driver nodes for your hardware here.

        # 4) Visualization
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', PathJoinSubstitution([pkg_share, 'rviz', 'bringup.rviz'])],
            parameters=[{'use_sim_time': use_sim_time}],
            condition=IfCondition(rviz),
        ),
    ])
