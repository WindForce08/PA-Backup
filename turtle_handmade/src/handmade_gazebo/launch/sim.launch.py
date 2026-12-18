"""TurtleBot3 Waffle Pi 를 Gazebo(gz sim)의 turtlebot3_world 에 띄우고 ROS 2 와 연결한다.

공식 turtlebot3_gazebo 의 turtlebot3_world.launch.py + spawn_turtlebot3.launch.py
+ robot_state_publisher.launch.py 를 한 파일로 합친 것 (TURTLEBOT3_MODEL=waffle_pi 고정).

실행하는 것
  1. gz sim                : worlds/turtlebot3_world.world (models/ 를 GZ_SIM_RESOURCE_PATH 에 추가)
  2. robot_state_publisher : urdf/turtlebot3_waffle_pi.urdf → /robot_description, /tf_static, 바퀴 /tf
  3. create                : models/turtlebot3_waffle_pi/model.sdf 를 Gazebo 에 스폰
  4. parameter_bridge      : gz ↔ ROS 토픽 (config/turtlebot3_waffle_pi_bridge.yaml)
  5. image_bridge          : 카메라 영상 /camera/image_raw

사용 예
  ros2 launch handmade_gazebo sim.launch.py
  ros2 launch handmade_gazebo sim.launch.py gui:=false            # 창 없이 (서버만)
  ros2 launch handmade_gazebo sim.launch.py x_pose:=0.5 y_pose:=0.5
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            IncludeLaunchDescription, OpaqueFunction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

MODEL = 'waffle_pi'


def start(context):
    def arg(name):  # 런치 인자의 실제 값(문자열)
        return LaunchConfiguration(name).perform(context)

    pkg = Path(share('handmade_gazebo'))

    # world 인자는 worlds/ 안의 파일 이름 또는 절대 경로
    world = Path(arg('world'))
    if not world.is_absolute():
        world = pkg / 'worlds' / world
    if not world.is_file():
        raise FileNotFoundError(f'월드 파일이 없습니다: {world}')

    # -r : 바로 재생 / -v2 : 로그 수준 / -s : 서버만 (GUI 없음)
    gz_args = f'-r -v2 {world}'
    if arg('gui').lower() != 'true':
        gz_args = f'-s --headless-rendering {gz_args}'  # 창 없이도 LiDAR·카메라 렌더링은 돈다

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(Path(share('ros_gz_sim')) / 'launch' / 'gz_sim.launch.py')),
        launch_arguments={'gz_args': gz_args, 'on_exit_shutdown': 'true'}.items(),
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'robot_description': (pkg / 'urdf' / f'turtlebot3_{MODEL}.urdf').read_text(),
        }],
    )

    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        arguments=[
            '-name', MODEL,
            '-file', str(pkg / 'models' / f'turtlebot3_{MODEL}' / 'model.sdf'),
            '-x', arg('x_pose'), '-y', arg('y_pose'), '-z', '0.01',
            '-Y', arg('yaw'),
        ],
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        output='screen',
        parameters=[{
            'config_file': str(pkg / 'config' / f'turtlebot3_{MODEL}_bridge.yaml'),
            'use_sim_time': True,
        }],
    )

    image_bridge = Node(
        package='ros_gz_image',
        executable='image_bridge',
        arguments=['/camera/image_raw'],
        parameters=[{'use_sim_time': True}],
        output='screen',
    )

    return [gazebo, robot_state_publisher, spawn, bridge, image_bridge]


def generate_launch_description():
    models = str(Path(share('handmade_gazebo')) / 'models')
    return LaunchDescription([
        # model://turtlebot3_world, model://turtlebot3_common 을 찾을 수 있게
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', models),
        DeclareLaunchArgument('world', default_value='turtlebot3_world.world',
                              description='worlds/ 안의 파일 이름 또는 월드 절대 경로'),
        DeclareLaunchArgument('gui', default_value='true', choices=['true', 'false'],
                              description='Gazebo 창을 띄울지'),
        DeclareLaunchArgument('x_pose', default_value='-2.0', description='시작 x (m), 공식 기본값'),
        DeclareLaunchArgument('y_pose', default_value='-0.5', description='시작 y (m), 공식 기본값'),
        DeclareLaunchArgument('yaw', default_value='0.0', description='시작 방향 (rad)'),
        OpaqueFunction(function=start),
    ])
