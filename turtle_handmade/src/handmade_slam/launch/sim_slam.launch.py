"""Gazebo(TurtleBot3 Waffle Pi + turtlebot3_world) + SLAM + RViz 를 한 번에.

  ros2 launch handmade_slam sim_slam.launch.py
  ros2 launch handmade_slam sim_slam.launch.py gui:=false        # Gazebo 창 없이

다른 터미널에서 조종 :  ros2 run handmade_gazebo teleop_key.py
지도 저장           :  ros2 run handmade_slam save_map.sh <저장 경로/이름>
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(Path(share('handmade_gazebo')) / 'launch' / 'sim.launch.py')),
        launch_arguments={
            'world': LaunchConfiguration('world'),
            'gui': LaunchConfiguration('gui'),
            'x_pose': LaunchConfiguration('x_pose'),
            'y_pose': LaunchConfiguration('y_pose'),
            'yaw': LaunchConfiguration('yaw'),
        }.items(),
    )

    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(Path(share('handmade_slam')) / 'launch' / 'slam.launch.py')),
        launch_arguments={'use_sim_time': 'true', 'rviz': LaunchConfiguration('rviz')}.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='turtlebot3_world.world'),
        DeclareLaunchArgument('gui', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('x_pose', default_value='-2.0'),
        DeclareLaunchArgument('y_pose', default_value='-0.5'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        sim, slam,
    ])
