"""slam_toolbox (online async) + RViz.

/scan 과 odom → base_footprint TF 만 있으면 어디서든 돈다 (Gazebo 든 실물이든).
  입력 : /scan, /tf (odom → base_footprint, base_footprint → base_scan)
  출력 : /map, /tf (map → odom)

사용 예
  ros2 launch handmade_slam slam.launch.py                       # 시뮬레이터가 이미 떠 있을 때
  ros2 launch handmade_slam slam.launch.py use_sim_time:=false   # 실물 로봇
  ros2 launch handmade_slam slam.launch.py rviz:=false
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, LogInfo, RegisterEventHandler
from launch.conditions import IfCondition
from launch.events import matches_action
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from lifecycle_msgs.msg import Transition


def generate_launch_description():
    pkg = Path(share('handmade_slam'))
    use_sim_time = LaunchConfiguration('use_sim_time')

    # slam_toolbox 는 lifecycle 노드라서 켜진 뒤 configure → activate 를 직접 보내야 동작한다
    slam = LifecycleNode(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        namespace='',
        output='screen',
        parameters=[LaunchConfiguration('slam_params_file'),
                    {'use_sim_time': use_sim_time, 'use_lifecycle_manager': False}],
    )

    configure = EmitEvent(event=ChangeState(
        lifecycle_node_matcher=matches_action(slam),
        transition_id=Transition.TRANSITION_CONFIGURE,
    ))

    # configure 가 끝나 inactive 가 되면 activate
    activate = RegisterEventHandler(OnStateTransition(
        target_lifecycle_node=slam,
        start_state='configuring',
        goal_state='inactive',
        entities=[
            LogInfo(msg='[handmade_slam] slam_toolbox 활성화'),
            EmitEvent(event=ChangeState(
                lifecycle_node_matcher=matches_action(slam),
                transition_id=Transition.TRANSITION_ACTIVATE,
            )),
        ],
    ))

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', str(pkg / 'rviz' / 'slam.rviz')],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(LaunchConfiguration('rviz')),
        output='log',
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true',
                              description='Gazebo 시계(/clock) 사용 여부. 실물이면 false'),
        DeclareLaunchArgument('slam_params_file',
                              default_value=str(pkg / 'config' / 'slam_toolbox.yaml'),
                              description='slam_toolbox 파라미터 파일'),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
        slam, configure, activate, rviz,
    ])
