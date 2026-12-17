"""Start the Waffle MPX controllers and the hardware for the selected backend."""
# ─────────────────────────────────────────────────────────────────────────────
# robot.launch.py : Waffle MPX(터틀봇3 + 오픈매니퓰레이터-X) 로봇 bringup 런치 파일
#
#   mode 인자 하나로 세 가지 "백엔드" 중 하나를 고른다.
#     - hardware : 실물 로봇 (OpenCR 모터·IMU + 라이다 + RealSense 카메라까지 실행)
#     - mock     : 가짜 하드웨어 (명령한 값이 그대로 상태로 돌아옴, 센서 없음)
#     - isaac    : Isaac Sim 시뮬레이터와 연결 (시뮬레이터 시계 /clock 사용)
#
#   공통으로 실행되는 것 : robot_state_publisher(URDF → TF),
#                         ros2_control_node(컨트롤러 매니저), spawner(컨트롤러 켜기)
#   hardware 에서만 추가 : imu_broadcaster, 라이다 드라이버, RealSense 카메라 런치
#
#   사용 예) ros2 launch turtlebot3_manipulation_bringup robot.launch.py mode:=mock
# ─────────────────────────────────────────────────────────────────────────────

from pathlib import Path  # 파일 경로를 문자열 대신 객체로 다루기 위한 표준 라이브러리 (경로 / '하위경로' 로 이어 붙임)

import xacro  # .xacro(매크로가 들어간 URDF) 파일을 실제 URDF(XML) 문자열로 풀어 주는 라이브러리
from ament_index_python.packages import get_package_share_directory as share  # 설치된 패키지의 share 폴더 경로를 찾는 함수 (짧게 share 로 부름)
from launch import LaunchDescription  # 런치 파일이 "무엇을 실행할지" 담아 돌려주는 목록 객체
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction  # 인자 선언 / 다른 런치 파일 포함 / 파이썬 함수 실행 액션
from launch.launch_description_sources import PythonLaunchDescriptionSource  # 포함할 런치 파일이 파이썬(.launch.py)임을 알려 주는 소스 클래스
from launch.substitutions import LaunchConfiguration  # 실행 시점에 정해지는 런치 인자 값을 가리키는 치환자
from launch_ros.actions import Node  # ROS 2 노드 하나를 실행하는 액션
from launch_ros.parameter_descriptions import ParameterValue  # 파라미터 값의 타입을 직접 지정할 때 쓰는 클래스
from waffle_identity import configure_robot, publisher_name, robot_argument  # 같은 패키지의 waffle_identity.py : 실물 로봇 4대(waffle1~4) 이름·도메인 규칙


# ── 카메라(RealSense D435) 실행 옵션 만들기 ──────────────────────────────────
#   rs_launch.py 에 넘길 launch_arguments 딕셔너리를 만들어 돌려준다.
#   config_dir : 이 패키지의 config 폴더 경로
#   mode       : hardware / mock / isaac
#   project3   : 'true' 면 D435 가 팔 손목에 달린 구성 (project3_cameras 인자)
#   stereo     : 'true' 면 적외선(infra1·infra2) 스테레오 영상도 켬
#   wrist_near : 'true' 면 손목 카메라를 근거리(가까운 물체 집기)용으로 설정
def camera_options(config_dir, mode, project3, stereo, wrist_near):
    near = wrist_near == 'true'  # 문자열 'true' 인지 보고 근거리 모드 여부를 bool 로 바꿈 (선택지가 'false'/'true' 뿐이라 소문자 비교만 함)
    # 근거리 모드는 "실물 + 손목 카메라 + 스테레오 끔" 조합에서만 의미가 있으므로, 다른 조합이면 바로 오류를 내서 잘못된 실행을 막는다
    if near and (mode != 'hardware' or project3.lower() != 'true' or stereo.lower() != 'false'):
        raise ValueError('wrist_near requires mode:=hardware project3_cameras:=true stereo:=false')  # 실행을 멈추고 필요한 인자 조합을 알려 줌
    options = {  # rs_launch.py 의 인자 이름 → 값 (모두 문자열로 넘김)
        'camera_namespace': '', 'camera_name': 'camera',  # 네임스페이스 없이 /camera/... 토픽 이름을 쓰도록 함
        'align_depth.enable': 'true', 'enable_sync': 'true',  # 깊이 영상을 컬러 영상 시점에 맞춰 정렬 + 컬러·깊이 프레임 동기화
        'config_file': str(config_dir / 'd435_stereo.yaml') if stereo.lower() == 'true' else "''",  # 스테레오면 적외선 패턴(emitter)을 끄는 yaml 사용, 아니면 빈 문자열('') = 설정 파일 없음
        'enable_infra1': stereo, 'enable_infra2': stereo,  # 좌·우 적외선 영상 스트림 켜기/끄기 (stereo 값을 그대로 전달)
        'depth_module.infra_profile': '640,480,30',  # 적외선 영상 해상도·FPS : 640x480, 30 fps
        'depth_module.depth_profile': '424,240,30' if near else '640,480,30',  # 깊이 영상 : 근거리면 424x240 (가까운 거리도 잡히도록), 아니면 640x480
        'rgb_camera.color_profile': '1280,720,30' if near else '640,480,30',  # 컬러 영상 : 근거리면 1280x720 고해상도, 아니면 640x480
    }
    if near:  # 근거리 모드일 때만 추가 설정 파일(JSON 프리셋)을 붙인다
        preset = config_dir / 'd435_wrist_near.json'  # 근거리 프리셋 (disparity shift 값으로 최소 측정 거리를 줄임)
        if not preset.is_file():  # 빌드 때 share 폴더로 복사가 안 됐으면 파일이 없을 수 있음
            raise FileNotFoundError(f'{preset} is missing. Rebuild turtlebot3_manipulation_bringup.')  # 패키지를 다시 빌드하라고 안내하며 중단
        options['json_file_path'] = str(preset)  # rs_launch.py 의 json_file_path 인자로 프리셋 경로 전달
    return options  # 완성된 카메라 옵션 딕셔너리 반환


# ── 실제로 실행할 노드 목록을 만드는 함수 ────────────────────────────────────
#   OpaqueFunction 으로 불리기 때문에, 이 안에서는 런치 인자의 "실제 값(문자열)"을
#   꺼내서 파이썬 if 문으로 분기할 수 있다. (일반 런치 액션만으로는 어려운 부분)
#   context : 런치 시스템이 넘겨주는 실행 문맥 (인자 값·환경 변수가 들어 있음)
def start(context):
    def arg(name):  # 런치 인자 이름을 받아 그 값을 문자열로 돌려주는 작은 도우미 함수
        return LaunchConfiguration(name).perform(context)  # perform() = 치환자를 지금 실제 값으로 계산

    mode = arg('mode')  # 백엔드 종류 : 'hardware' / 'mock' / 'isaac'
    # 실물일 때만 로봇 이름(waffle1~4)을 확인하고 ROS_DOMAIN_ID 등 환경 변수 설정 액션을 받음
    # name  : 로봇 이름 (없으면 '')
    # setup : 환경 변수 설정·로그 출력 액션 목록 (없으면 빈 리스트)
    name, setup = configure_robot(context) if mode == 'hardware' else ('', [])
    config_dir = Path(share('turtlebot3_manipulation_bringup')) / 'config'  # 이 패키지의 설치된 config 폴더 경로
    camera = camera_options(config_dir, mode, arg('project3_cameras'), arg('stereo'), arg('wrist_near'))  # 위 함수로 카메라 옵션 계산 (잘못된 조합이면 여기서 오류)
    simulated = mode == 'isaac'  # Isaac 시뮬레이션이면 True (시뮬레이터 시간 사용 여부 판단에 씀)
    description = Path(share('turtlebot3_manipulation_description'))  # 로봇 모델(URDF·메쉬)이 들어 있는 description 패키지 경로
    # xacro 파일을 풀어서 완성된 URDF XML 문자열(model)을 만든다. mappings = xacro 안의 <xacro:arg> 값들
    model = xacro.process_file(str(description / 'urdf/turtlebot3_manipulation.urdf.xacro'), mappings={
        'use_sim': str(simulated).lower(),  # 'true'/'false' : 시뮬레이터용 하드웨어 인터페이스 사용 여부
        'use_fake_hardware': str(mode == 'mock').lower(),  # 'true'/'false' : mock 이면 가짜 하드웨어(mock_components) 사용
        'opencr_port': arg('opencr_port'),  # OpenCR 보드(모터·IMU)가 연결된 시리얼 포트
        'project3_cameras': arg('project3_cameras'),  # 'true' 면 손목 D435 + 몸체 Pi 카메라 구성으로 모델 생성
        'camera_mount_xyz': arg('camera_mount_xyz'),  # (project3 가 아닐 때) 몸체 D435 장착 위치 x y z [m]
        'camera_mount_rpy': arg('camera_mount_rpy'),  # (project3 가 아닐 때) 몸체 D435 장착 각도 roll pitch yaw [rad]
    }).toxml()  # 처리 결과(XML 문서 객체)를 문자열로 변환
    clock = {'use_sim_time': simulated}  # 노드 공통 파라미터 : Isaac 이면 /clock(시뮬레이터 시간)을 따름
    config = str(config_dir / 'hardware_controller_manager.yaml')  # 컨트롤러 매니저·각 컨트롤러 설정 파일 (갱신 주기, 바퀴 간격, 관절 이름 등)
    param_files = ['--param-file', config]  # spawner 에 넘길 컨트롤러 파라미터 파일 인자
    if mode == 'hardware':  # real-robot odometry calibration, applied after the shared values
        # 실물 전용 오도메트리 보정 파일을 뒤에 추가 → 앞 파일의 공통 값을 덮어씀 (wheel_separation_multiplier 로 회전량 과대 계산 보정)
        param_files += ['--param-file', str(config_dir / 'hardware_odometry.yaml')]
    controllers = ['joint_state_broadcaster', 'diff_drive_controller', 'arm_controller', 'gripper_controller']  # 모든 모드에서 켤 컨트롤러 (관절 상태 발행 / 바퀴 / 팔 / 그리퍼)
    nodes = [  # 반환할 실행 항목 목록
        *setup,  # (실물일 때) 환경 변수 설정 액션을 맨 앞에 둠 → 뒤에 실행되는 노드들이 그 ROS_DOMAIN_ID 를 물려받음
        # robot_state_publisher : URDF 를 /robot_description 으로 발행하고, 관절 상태로 TF(링크 좌표계 관계)를 계산해 발행
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             name=publisher_name(name) if name else None,  # 로봇 이름이 있으면 'waffleN_state_publisher' 로 이름 붙임, 없으면 None = 기본 이름
             parameters=[clock, {'robot_description': ParameterValue(model, value_type=str)}]),  # URDF 문자열을 str 타입으로 고정해 넘김 (YAML 로 잘못 해석되는 것 방지)
        # ros2_control_node : 컨트롤러 매니저. 하드웨어 인터페이스(실물/가짜/Isaac)를 불러오고 컨트롤러를 주기적으로 실행
        Node(package='controller_manager', executable='ros2_control_node', parameters=[clock, config]),
    ]
    if mode == 'hardware':  # 실물 로봇에만 있는 장치들을 추가
        controllers.append('imu_broadcaster')  # OpenCR 의 IMU 값을 토픽으로 내보내는 컨트롤러 추가
        nodes.extend([  # 센서 드라이버 두 개를 목록에 덧붙임
            # 라이다 드라이버 (COIN D4) 노드
            Node(package='coin_d4_driver', executable='single_coin_d4_node',
                 parameters=[str(Path(share('coin_d4_driver')) / 'params/single_lidar_node.yaml'),  # 드라이버 패키지 기본 파라미터 파일
                             {'port': arg('lidar_port'), 'frame_id': 'base_scan'}]),  # 라이다 USB 포트, 스캔 데이터의 좌표계 이름을 덮어씀
            # RealSense 카메라 : 공식 rs_launch.py 를 그대로 포함하고, 위에서 만든 카메라 옵션을 인자로 전달
            IncludeLaunchDescription(PythonLaunchDescriptionSource(
                str(Path(share('realsense2_camera')) / 'launch/rs_launch.py')),  # 포함할 런치 파일 경로
                launch_arguments=camera.items()),  # 딕셔너리 → (이름, 값) 쌍 목록으로 넘김
        ])
    # spawner : 컨트롤러 매니저에 컨트롤러를 등록(load)·설정(configure)·활성화(activate)하는 일회성 노드
    nodes.append(Node(package='controller_manager', executable='spawner',
                      arguments=[*controllers, *param_files, '--activate-as-group', '--switch-timeout', '120',  # 켤 컨트롤러들 + 파라미터 파일 / 전부 한꺼번에 활성화 / 전환 대기 최대 120 초
                                 '--service-call-timeout', '30',  # 컨트롤러 매니저 서비스 호출 대기 최대 30 초 (매니저가 늦게 떠도 기다림)
                                 '--controller-ros-args',  # 아래 문자열을 각 컨트롤러의 ROS 인자로 전달
                                 # 토픽 이름 바꾸기(-r 원래:=새것) : 컨트롤러 이름이 붙은 토픽을 표준 이름 /cmd_vel, /odom, /imu 로 맞춤 (Nav2·텔레옵이 그대로 쓸 수 있게)
                                 '-r /diff_drive_controller/cmd_vel:=/cmd_vel -r /diff_drive_controller/odom:=/odom -r /imu_broadcaster/imu:=/imu']))
    return nodes  # OpaqueFunction 은 이 목록의 액션들을 실행함


# ── 런치 파일 진입점 ─────────────────────────────────────────────────────────
#   ros2 launch 가 이 함수를 불러서 LaunchDescription 을 받아 간다.
#   여기서는 인자만 선언하고, 실제 노드 구성은 OpaqueFunction(start) 에 맡긴다.
def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='hardware', choices=['hardware', 'mock', 'isaac']),  # 백엔드 선택 (기본 실물), 선택지 밖 값이면 실행 거부
        robot_argument(),  # 'robot_name' 인자 선언 ('' 또는 waffle1~4, 비우면 환경 변수 WAFFLE_NAME 사용)
        DeclareLaunchArgument('stereo', default_value='false'),  # 적외선 스테레오 영상 켜기 여부
        DeclareLaunchArgument('opencr_port', default_value='/dev/ttyACM0'),  # OpenCR 시리얼 포트
        DeclareLaunchArgument('lidar_port', default_value='/dev/ttyUSB0'),  # 라이다 시리얼 포트
        DeclareLaunchArgument('project3_cameras', default_value='false'),  # 'true' 면 손목 D435 + Pi 카메라 구성 (URDF 와 카메라 옵션에 반영)
        DeclareLaunchArgument('wrist_near', default_value='false', choices=['false', 'true'],  # 손목 카메라 근거리 모드
                              description='R6 wrist D435 only. Short-range depth for stationary grasping.'),  # 설명 : 손목 D435 전용, 멈춘 상태에서 집을 때 쓰는 근거리 깊이
        DeclareLaunchArgument('camera_mount_xyz', default_value='0.1061547 0 0.065'),  # 몸체 D435 장착 위치 기본값 (base 기준 앞 약 10.6 cm, 위 6.5 cm)
        DeclareLaunchArgument('camera_mount_rpy', default_value='0 0 0'),  # 몸체 D435 장착 각도 기본값 (기울기 없음)
        OpaqueFunction(function=start),  # 인자 값이 정해진 뒤 start(context) 를 호출해 노드 목록을 만들고 실행
    ])
