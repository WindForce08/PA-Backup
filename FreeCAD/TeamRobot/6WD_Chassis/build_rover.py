# -*- coding: utf-8 -*-
"""TeamRobot 6륜 로버 하판 조립 모델 생성 스크립트 (FreeCAD 1.1.4, GUI 모듈 필요).

실행 (창 없이, 색상/표시 상태까지 저장):
    S=$(mktemp -d); mkdir -p $S/fchome
    cd $S && FREECAD_USER_HOME=$S/fchome QT_QPA_PLATFORM=offscreen \\
      ~/Application/FreeCAD_1.1.4-Linux-x86_64-py311.AppImage <이 폴더>/build_rover.py
    -> build_rover.log, build_report.json, TeamRobot_6WD_Chassis.FCStd/.step, STL/*.stl (출력 부품), preview_*.png
    (print 출력은 보이지 않으므로 build_rover.log 로 확인. 소요 약 2~4 분, 메모리 최대 약 4 GB)

좌표계: 원점 = 하판 중심, 하판 윗면 Z = 0 (하판은 Z -9 ~ 0)
        +X = 로버 오른쪽, +Y = 로버 전방, +Z = 위 (오른손 좌표계)

원본 STEP 파일은 읽기만 한다 (실행 전후 SHA-256 비교).
"""
import os, math, time, json, hashlib, traceback
from collections import Counter, OrderedDict
from types import SimpleNamespace

import FreeCAD as App
import FreeCADGui as Gui
import Part
import Mesh
import Sketcher
import ImportGui

HERE = os.path.dirname(os.path.abspath(__file__))
OUT_FCSTD = os.path.join(HERE, 'TeamRobot_6WD_Chassis.FCStd')
OUT_STEP = os.path.join(HERE, 'TeamRobot_6WD_Chassis.step')
OUT_STL = os.path.join(HERE, 'STL')          # 출력 부품 STL (권장 출력 자세, 베드 원점 기준)
LOG = os.path.join(HERE, 'build_rover.log')
REPORT = os.path.join(HERE, 'build_report.json')
URDF_SRC = os.path.join(HERE, '..', 'URDF', 'urdf_source.json')   # ../URDF/make_urdf.py 가 읽는 링크·질량·관절 원천 데이터
DOWNLOADS = os.path.expanduser('~/Downloads')


def find_file(env, rel_candidates, extra=()):
    """환경 변수 -> 이 폴더/STEP -> 이 폴더 -> ~/Downloads -> extra 순서로 찾는다."""
    c = [os.environ.get(env)] if os.environ.get(env) else []
    for r in rel_candidates:
        c += [os.path.join(HERE, 'STEP', os.path.basename(r)), os.path.join(HERE, os.path.basename(r)),
              os.path.join(DOWNLOADS, r)]
    c += list(extra)
    for p in c:
        if p and os.path.isfile(p):
            return os.path.realpath(p)
    raise FileNotFoundError(f'{env}: {c}')


# ROBOTIS 공식 XM430 STEP (https://www.robotis.com/service/download.php?no=158 -> XM_H-430_idler.stp, 2026-07-10 작성)
DXL_STEP = find_file('TEAMROBOT_DXL_STEP', ['XM_H-430_idler.stp'])
JET_STEP = find_file('TEAMROBOT_JETSON_STEP',
                     ['Jetson_Orin_Nano_DevKit_3D_STEP_Model/P3766-P3768SKU4-P3767ENVELOPE.stp'])
# ROBOTIS OpenMANIPULATOR-X RM-X52-TNM 공식 STEP (AOM_A01_OPEN_ASM, 2019-01-24). 사용자가 TeamRobot/Assembly 에 둔 파일
ARM_STEP = find_file('TEAMROBOT_ARM_STEP', ['rm-x52.stp'], extra=[os.path.join(HERE, '..', 'Assembly', 'rm-x52.stp')])
# 퍽 보관 컵: 사용자 FreeCAD 파일 (TeamRobot/Assembly/Fucking_CUP.FCStd, Body '몸통' = Pad 40 x 40 x 40 - Pocket 38 x 38 x 35). 읽기만 함
CUP_FC = find_file('TEAMROBOT_CUP_FC', ['Fucking_CUP.FCStd'], extra=[os.path.join(HERE, '..', 'Assembly', 'Fucking_CUP.FCStd')])
# (2026-10-21, 사용자 지시) RM-X52 집게 위 Arducam UC-684_B0201 카메라 + PLA 브래킷 병합.
#   브래킷 설계와 자세한 검사(나사 물림, J4 회전, 시야)는 ../Gripper_Camera/make_gripper_cam_bracket.py 가 한다 (사용자 배치 ../ArduCam_TF.FCStd 기준).
#   여기서는 그 결과물 (브래킷 STEP + 장착 정보 JSON, 둘 다 RM-X52 STEP 좌표)을 읽어 팔에 그대로 붙이고 차체 전체 검사에 넣는다
GC_DIR = os.path.realpath(os.environ.get('TEAMROBOT_GRIPCAM_DIR', os.path.join(HERE, '..', 'Gripper_Camera')))
GC_MOUNT = os.path.join(GC_DIR, 'GripperCam_Mount.json')
GC_BRACKET = os.path.join(GC_DIR, 'GripperCam_Bracket.step')
GC_CAM_STEP = find_file('TEAMROBOT_GRIPCAM_STEP', ['UC-684_B0201.step'], extra=[os.path.join(HERE, '..', 'UC-684_B0201.step')])
# (2026-10-21, 사용자 지시) 손목 롤: J4 브래킷 FR12_H104 와 집게 사이에 XM430-W350-T + 사용자 RW-01 롤 컵 브래킷 (커넥터 창 추가).
#   설계·검사는 ../Wrist_Roll/make_wrist_roll.py. 여기서는 결과물 (장착 정보 JSON + RW-01 STEP, RM-X52 STEP 좌표)을 읽어
#   집게 쪽 부품을 앞으로 옮기고 (집게 카메라도 같이) 롤 모터·RW-01·나사를 붙인다
WR_DIR = os.path.realpath(os.environ.get('TEAMROBOT_WRISTROLL_DIR', os.path.join(HERE, '..', 'Wrist_Roll')))
WR_MOUNT = os.path.join(WR_DIR, 'Wrist_Roll_Mount.json')
WR_BRACKET = os.path.join(WR_DIR, 'RW-01_roll_cup_bracket_conn.step')
# (2026-10-21, 사용자 제공) 실제 바퀴 (고무 타이어 + 휠, 왼쪽/오른쪽 거울상) 와 OpenCR 1.0 메쉬. 읽기만 함.
#   겉모양은 이 메쉬를 그대로 쓰고, 간섭·STEP·질량에는 잰 치수로 만든 단순 솔리드를 쓴다 (메쉬 솔리드는 STEP 이 너무 커짐)
WHEEL_STL = {s_: find_file(f'TEAMROBOT_WHEEL_{s_}_STL', [f'{n_}_tire.stl'], extra=[os.path.join(HERE, '..', f'{n_}_tire.stl')])
             for s_, n_ in (('L', 'left'), ('R', 'right'))}
OPENCR_STL = find_file('TEAMROBOT_OPENCR_STL', ['OpenCR_REVH.stl'], extra=[os.path.join(HERE, '..', 'OpenCR_REVH.stl')])
# (2026-10-22, 사용자 제공) 팀원이 만든 RealSense D435 x2 브래킷 STL + 팀원 출력 파일 3MF (Bambu Studio, A1). 읽기만 함.
#   STL 은 닫힌 메쉬 1조각 (삼각형 592, 평면만) -> 그대로 B-rep 솔리드로 바꿔 간섭·STEP·질량에 쓴다
RS_STL = find_file('TEAMROBOT_REALSENSE_STL', ['RealSense_bracket.stl'], extra=[os.path.join(HERE, '..', 'RealSense_bracket.stl')])
RS_3MF = find_file('TEAMROBOT_REALSENSE_3MF', ['RealSense_braket.3mf'], extra=[os.path.join(HERE, '..', 'Assembly', 'RealSense_braket.3mf')])

# =====================================================================================
# 1. 설계 파라미터
#    LIVE  : 스프레드시트 Params 의 별칭. FreeCAD 에서 값을 바꾸면 하판 구멍·부품 배치가 수식으로 갱신됨
#    SCRIPT: 형상 내부 치수. 바꾸면 이 스크립트를 다시 실행해야 함
#    상태 표기: 지시서 / STEP측정 / 공식자료 / 설계제안 / 가정(미확정)
# =====================================================================================
LIVE = OrderedDict()   # name -> (value, unit, status, description)


def live(name, value, unit, status, desc):
    LIVE[name] = (float(value), unit, status, desc)


live('PlateW', 250, 'mm', '지시서', '하판 좌우(X) 폭')
live('PlateL', 270, 'mm', '지시서', '하판 전후(Y) 길이')
live('PlateT', 9, 'mm', '지시서', '하판 두께 (윗면 Z=0, 아랫면 Z=-PlateT)')
live('MotorPitch', 100, 'mm', '설계제안', '모터 출력축 전후 간격 (축 Y = +P, 0, -P)')
live('HornOutset', 3, 'mm', '가정(미확정)', 'XM430 혼 면이 하판 측면보다 바깥으로 나온 거리 (바퀴-하판 틈)')
live('WheelD', 66, 'mm', '사용자 STL', '바퀴 지름 - 지면 높이·지상고 계산용 (바퀴 형상은 STL 측정값으로 고정, 바꾸지 말 것)')
live('WheelW', 18.2, 'mm', '사용자 STL', '바퀴 폭 (참고값, 형상은 STL 측정값으로 고정)')
live('OcrBotX', 0, 'mm', '설계제안', '하단 OpenCR 보드 중심 X')
live('OcrBotY', 0, 'mm', '설계제안', '하단 OpenCR 보드 중심 Y')
live('OcrTopX', 0, 'mm', '설계제안', '상단 OpenCR 보드 중심 X')
live('OcrTopY', 95.5, 'mm', '설계제안', '상단 OpenCR 보드 중심 Y')
live('JetX', 0, 'mm', '설계제안', 'Jetson 하부 프레임 중심 X')
live('JetRearY', -129, 'mm', '설계제안', 'Jetson 하부 프레임 뒤쪽(I/O 쪽) 바깥면 Y')
live('Bat1X', 0, 'mm', '설계제안', 'Battery_1 중심 X')
live('Bat1Y', -10, 'mm', '설계제안', 'Battery_1 중심 Y')
live('Bat2X', 0, 'mm', '설계제안', 'Battery_2 중심 X')
live('Bat2Y', 35, 'mm', '설계제안', 'Battery_2 중심 Y')
live('LidarX', 0, 'mm', '설계제안', 'TFmini Plus 렌즈면 중심 X')
live('LidarRecess', 3, 'mm', '설계제안', 'TFmini Plus 렌즈면이 하판 앞 가장자리보다 안쪽으로 들어간 거리')
live('WallH', 80, 'mm', '지시서', '좌우 벽 높이 (하판 윗면에서)')
live('WallT', 7, 'mm', '지시서', '좌우 벽 두께 (X)')
live('WallInnerX', 88, 'mm', '설계제안', '좌우 벽 안쪽 면 |X| (바깥 면 = WallInnerX + WallT, 모터 나사홀 안쪽에 위치)')
live('ProfileX', 110, 'mm', '설계제안', '2020 프로파일 중심 |X| (좌우 대칭, 벽 바깥 뒤 모서리)')
live('ProfileY', -120.75, 'mm', '설계제안', '2020 프로파일 중심 Y (칼라 뒷면이 하판 뒤 가장자리에서 0.6 안쪽)')
live('CrossbarTopZ', 450, 'mm', '가정(미확정)', '가로 2020 프로파일 윗면 Z (세로 프로파일 위 끝과 같게 가정)')
live('RsBracketX', -2.52, 'mm', '설계제안', 'RealSense 브래킷 클램프 중심 X (카메라 받침판이 클램프보다 +2.52 옆이라, 카메라 몸체가 X 0 에 오게 함. 프로파일 홈을 따라 옮길 수 있음)')
live('SplitY', 12.5, 'mm', '설계제안', '하판 앞·뒤 조각 이음선 Y (가운데 모터와 앞 배터리 크래들 사이)')
live('ArmX', 0, 'mm', '설계제안', 'RM-X52 매니퓰레이터 요축(1번 관절) X (윗판 앞 조각 위, 팔은 +Y 앞을 봄)')
live('ArmY', 100, 'mm', '설계제안', 'RM-X52 요축 Y (상단 OpenCR 바로 위)')

# --- SCRIPT 전용 (형상 치수, 설계 제안값) ---
# 모터 직접 장착: 모터 측면이 하판 아랫면에 닿고, 하판 윗면에서 M2.5 렌치볼트로 XM430 측면 탭에 체결
MOTOR_SCREW_L = 8.0      # ISO 4762 M2.5x8
MOTOR_CB_D, MOTOR_CB_H = 5.5, 3.0   # 하판 윗면 카운터보어 (머리 2.5 가 0.5 묻힘) -> 물림 = 8 - (9 - 3) = 2.0
# (2026-10-19) 공식 XM430 STEP 에서 측면 커넥터 커버가 케이스 측면과 같은 면(돌출 0)임을 확인 -> 하판 아랫면 회피 홈 삭제
# 좌우 벽 고정: 하판 아랫면에서 M3 렌치볼트로 벽 아랫면 탭에 체결 (모터 사이 빈 구간에만)
WALL_SCREW_L = 12.0      # ISO 4762 M3x12
WALL_CB_D, WALL_CB_H = 6.5, 3.4     # 하판 아랫면 카운터보어
WALL_TAP_DEPTH = 10.0    # 벽 아랫면 M3 탭(또는 인서트) 깊이
TOOL_D = 10.0            # 나사 공구 접근 여유 지름 (육각 렌치·볼 드라이버, 가정)
KEY_D = 6.0              # 좁은 곳의 M3 렌치볼트 접근 여유 지름 (2.5 L 렌치 짧은 쪽, 가정)
# (2026-10-19 밤, 사용자 지시) 윗판: 밑판과 같은 크기·두께·분할, 벽 윗면(Z = WallH)에 얹음, 프로파일 관통 + 칼라
#   윗판이 모터 나사·리브 하판 나사 위를 덮으므로 위에서 긴 육각 드라이버가 들어갈 접근 구멍을 둔다
# (2026-10-19 최적화, 사용자 선택) 윗판 모터 접근 구멍 삭제 -> 모터 나사 정비는 가로 프로파일·윗판을 떼고 한다. True 로 되돌릴 수 있음
TOP_MOTOR_ACCESS = False
TOP_ACCESS_D = 8.0       # 윗판 공구 접근 구멍 지름 (TOP_MOTOR_ACCESS = True 일 때)
DRIVER_D = 7.0           # 윗판 구멍을 지나는 긴 육각 드라이버 여유 지름 (검사용, 축 길이 100 이상 가정)
TAP_DEPTH = 7.0          # 하판 M3 탭(또는 열압입 인서트) 구멍 깊이 (반대쪽 면까지 2 mm 남김)
M3_TAP_D = 2.5           # M3 탭 드릴 (금속 부품: 스페이서 암나사)
# (2026-10-19 오후) 하판·벽·브래킷은 PLA 3D 프린팅 -> 출력물의 M3 나사 자리는 모두 열압입 인서트
#   인서트 (일반형 M3, 외경 약 4.5, 길이 4): 구멍 Ø4.0. 모델 형상은 외경 = 구멍 지름, 안지름 = 나사 골지름 2.5 로 단순화
INS = dict(hole_d=4.0, L=4.0, id=2.5)
M3_INS_D = INS['hole_d']
PRINT_BED = 256.0        # 프린터 출력 가능 크기 (X x Y x Z, 사용자 지정 256 x 256 x 256)
M2_TAP_D = 1.6           # M2 탭 드릴
M25_TAP_D = 2.05         # M2.5 탭 드릴
M3_CLEAR_D = 3.4         # ISO 273 medium
M25_CLEAR_D = 2.9
M2_CLEAR_D = 2.4
M5_CLEAR_D = 5.5         # ISO 273 medium
STANDOFF_L = 8.0        # M3 수-암 육각 스페이서 몸통 길이
STANDOFF_STUD = 6.0      # 스페이서 수나사 길이
STANDOFF_AF = 5.5        # 스페이서 육각 대변
# (2026-10-19 최적화, 사용자 선택) 상단 OpenCR: 황동 스페이서 대신 하판과 한 몸인 출력 기둥 (Ø7.5 x STANDOFF_L, 위에 M3 인서트)
OCR_BOSS = dict(d=7.5, hole_depth=7.0)
# (2026-10-20, 사용자 지시) 윗판 뒤 조각 위에 퍽 보관 컵 12개 (사용자 컵 형상 그대로, 윗판 뒤 조각과 한 몸):
#   앞 줄 6개는 윗판 윗면, 뒤 줄 6개는 받침(높이 riser) 위 -> 앞(팔 쪽)이 낮고 뒤가 높은 2단 계단. 컵은 붙여 놓아 옆 벽이 이어짐
#   front_y / rear_y: 줄 가운데 Y. 두 줄 사이 틈에 윗판 나사(버팀벽 3 위 발)와 옮긴 윗판 케이블 장공이 들어감
CUPS = dict(n=6, front_y=-22.0, rear_y=-82.0, riser=40.0)
#   윗판 케이블 장공은 앞 줄 컵이 덮으므로 두 줄 사이 틈으로 옮김 (하판 장공 SLOTS 는 그대로)
TOP_SLOTS = [(-70.0, -52.0, 14.0, 10.0, '윗판 케이블 통과 L (컵 두 줄 사이)'), (70.0, -52.0, 14.0, 10.0, '윗판 케이블 통과 R (컵 두 줄 사이)')]
SLOTS = [(-70.0, -20.0, 30.0, 12.0, '케이블 통과 L (USB/신호: Jetson <-> 하단 OpenCR)'),
         (70.0, -20.0, 30.0, 12.0, '케이블 통과 R (배터리 전원 -> 하단 OpenCR)')]

# 나사 규격 치수 (단순 형상용, ISO 표준 최대값)
M3_PAN = dict(dk=5.6, k=2.4)      # ISO 7045 M3 (PH 냄비머리)
M2_PAN = dict(dk=3.8, k=1.3)      # ISO 7045 M2
M3_SHCS = dict(dk=5.5, k=3.0)     # ISO 4762 M3
M25_SHCS = dict(dk=4.5, k=2.5)    # ISO 4762 M2.5
M5_SHCS = dict(dk=8.5, k=5.0)     # ISO 4762 M5

# 2020 알루미늄 프로파일 2개 (사용자 지시: 길이 450, 좌우 뒤쪽 끝에 수직, 각각 나사 2개로 고정)
#   단순화 단면 (MISUMI HFS5-2020 급): 20x20, 슬롯 입구 6.2 / 립 1.8 / 홈 깊이 6.1, 홈 안쪽은 사다리꼴, 중심 구멍 Ø4.2
#   단면적 공식값 183 mm², 0.5 kg/m (무게 계산은 공식 kg/m 사용)
PROF = dict(a=20.0, L=450.0, slot=6.2, lip=1.8, cav_w=11.0, cav_d=6.1, bore=4.2, kg_m=0.5)
# 프로파일 고정: M5x20 렌치볼트 1개를 하판 아래에서 프로파일 중심 구멍(끝단 M5 탭, 깊이 13 이상)에 체결 -> 프로파일 끝면을
#   하판에 직접 당김 (빠짐·기울어짐). 하판과 한 몸인 칼라의 T홈 키 4개가 회전·흔들림을 잡음
PROFILE_SCREW_L = 20.0   # ISO 4762 M5x20: 하판 9 + 프로파일 물림 11
# (2026-10-19 저녁, 사용자 지시) 클립을 하판과 한 몸으로 출력하는 칼라로 변경, 프로파일은 M5 하나로 고정
#   칼라: 하판 뒤 조각 윗면에서 높이 25, 벽 3.5 (네 면 같음), T홈 키 4개, 위 안쪽 모따기 0.8,
#   밑동 모깎기: 앞면 R3, 좌우 면 R0.8 (벽·하판 옆 가장자리까지 1.35 뿐), 뒷면 없음 (하판 뒤 가장자리까지 0.6)
CLIP = dict(fit=0.15, wall=3.5, h=25.0, key_w=6.0, key_in=8.4, fillet_front=3.0, fillet_side=0.8)
# 가로 2020 프로파일 (세로 프로파일 사이, 사용자 지시) + 2020 코너 브래킷 (끝마다 1개, M5 버튼머리 + T너트)
# (2026-10-20, 사용자 지시) 코너 브래킷을 구매품(알루미늄 20 x 20 x 3) 대신 PLA 출력으로: 두께 t 5, 다리 30, 옆 보강 2장 (두께 3,
#   가장자리에만 두어 가운데 14 에 나사 머리·렌치가 들어감), 다리마다 프로파일 홈에 들어가는 키 (폭 key_w = 칼라 키와 같음,
#   높이 key_h 1.2 < 홈 립 1.8 이라 T너트와 닿지 않음). 나사는 브래킷 5 + 립 1.8 + T너트 3.2 -> M5x10
#   출력: 옆면(보강 면)을 베드에 -> 다리·보강이 모두 층과 나란해 굽힘에 강함
CORNER = dict(leg=30.0, t=5.0, gusset_t=3.0, hole_d=5.5, screw_L=10.0, dk=9.5, k=2.75, key_w=6.0, key_h=1.2, key_end=1.0)
# Intel RealSense D435 x2 (앞·뒤 방향, 사용자 지시). 데이터시트 337029-017 표 3-52: 90 x 25 x 25, 깊이 FOV 87° x 58°. 무게 72 g (2026-10-22 사용자)
#   아랫면 1/4-20 UNC 나사 구멍 (가로 가운데) 기준 치수는 Intel realsense-ros realsense2_description/_d435.urdf.xacro:
#   깊이 25.05, 앞 유리 = 나사 앞 14.9 (d435_cam_mount_from_center_offset) -> 뒷면 = 나사 뒤 10.15,
#   깊이 원점 (왼쪽 IR) = 앞 유리 뒤 4.3, 가운데에서 왼쪽 17.5, 아랫면 위 12.5
D435 = dict(w=90.0, h=25.0, d=25.05, back=10.15, front=14.9, zero_to_front=4.3, ir_left=17.5, fov_h=87.0, fov_v=58.0, fov_L=600.0)
# (2026-10-22) 팀원 RealSense 브래킷 (../RealSense_bracket.stl, 출력 파일 ../Assembly/RealSense_braket.3mf 와 같은 메쉬). STL 측정값 (STL 좌표 mm):
#   가로 2020 을 위에서 덮는 클램프: 등판 (Y 7.5 ~ 12.5, X ±20, Z ±40) 아랫면이 프로파일 윗면에 앉고, 선반 2장 (두께 4, Z ±10 ~ ±14) 이
#   프로파일 앞·뒤 면을 잡는다. 선반 안쪽 면은 등판 쪽 Z ±10 에서 끝 (Y -12.7) ±9.21 로 0.79 좁아지고 끝에 걸림 턱 (프로파일 아랫면 -12.5 보다 0.2 아래)
#   -> 끼울 때 선반이 벌어지는 끼워맞춤 (모델에서는 겹침으로 보임). 등판 가운데 Ø4.0 구멍 1 (X 0, Z 0) -> 프로파일 윗면 홈 T너트.
#   양 끝 (Z ±) 은 35° 기운 받침판 (두께 5, 폭 60 = X -27.48 ~ 32.52, 판 좌표 w 34.2 ~ 67.3) 위에 D435 를 올린다:
#   판 바깥면 v 34.99, Ø6.5 구멍 (1/4-20 통과) 중심 X 2.52 / w 49.397, 턱 2개 (안쪽 w 36.08 ~ 39.08 높이 3, 바깥 w 64.78 ~ 67.28 높이 2.5) 사이 25.7
#   -> 카메라 (깊이 25.05) 뒷면이 안쪽 턱 쪽, 렌즈가 바깥쪽 = 차체 앞·뒤로 35° 아래. 판 좌표: v = 판 법선 (0, cos35, ±sin35), w = 판 따라 바깥 (0, -sin35, ±cos35)
#   차체 배치: STL X -> 차체 X, STL Y -> 차체 +Z (등판 아랫면 7.5 = CrossbarTopZ), STL Z -> 차체 -Y (STL -Z 끝 = 앞 카메라)
RS = dict(volume=50033.5, bbox=(-27.48, 32.52, -14.5, 12.5, -76.039, 76.039), tilt=35.0, seat_y=7.5, top_y=12.5, prof_y0=-12.5,
          shelf_in=10.0, shelf_tip=9.21, shelf_len=20.2, clamp_hole=4.0, plate_v=34.99, plate_t=5.0, hole_u=2.52, hole_w=49.397, hole_d=6.5,
          lip_in=39.08, lip_out=64.78,
          slice_g=37.9, slice_s=5193, slice_set='Bambu Studio 2.08 CLI, 팀원 3MF 설정 (A1 0.4, 0.28mm Extra Draft, 벽 2, 채움 15%), 2026-10-22')
# 카메라 나사: 1/4-20 UNC x 3/8" 소켓 머리 (판 5 + 카메라 물림 4.5. 카메라 나사 구멍 깊이는 공개 자료에서 못 찾음 -> 길면 와셔)
#   클램프 나사: 등판 Ø4.0 -> M3x10 버튼머리 + 2020 M3 T너트 (가정: Ø4.0 은 M4 에는 빡빡함). 머리 위 -> 등판 5 + 홈 립 1.8 + T너트
RS_SCREW = dict(d=6.35, L=9.525, dk=9.53, k=6.35, clamp_d=3.0, clamp_L=10.0, clamp_dk=5.7, clamp_k=1.65)
# 다른 사람이 출력 파일을 가진 부품: STL/·3MF/ 를 만들지 않고 (출력 크기 검사만), 질량 추정값은 그 출력 파일의 슬라이스 값
EXTERNAL_PRINT = {'RealSense_Bracket': f'팀원 출력 파일 ../Assembly/RealSense_braket.3mf (STL ../RealSense_bracket.stl)'}
PLA_SLICE_G = {'RealSense_Bracket': RS['slice_g']}
# 의도한 끼워맞춤 (모델에서 겹침으로 보이는 쌍): 이름 쌍 -> (허용 최대 부피 mm3, 설명). 상한 = 선반 2장 x 쐐기 (프로파일 높이 20, 끝 겹침) x 폭 40 (홈 입구 빼지 않음)
_RS_TAPER = (RS['shelf_in'] - RS['shelf_tip']) * (RS['seat_y'] - RS['prof_y0']) / RS['shelf_len']
# (2026-10-22, 사용자 지시 "이 모양으로 진행, 더 추가할 장치 없음 - 확정") ROBOTIS LDS-03 x2: 윗판 아래에 뒤집어 앞·뒤 가운데.
#   공식 (ROBOTIS e-Manual appendix_lds_03): 54.7 (W, 귀 포함) x 39.7 (D) x 34 (H), 42 g, 360°, 0.9°, 0.05 ~ 12 m. LDS-03 = COIN-D4.
#   도면이 없어 몸체 39.7 x 20 + 머리 Ø36, 스캔면 = 바닥 (장착면) 에서 27.5, 귀 2 (대각, Ø2.7, 두께 4) 는 제품 사진 비율로 가정.
#   몸체 앞면은 윗판 끝에서 inset 안쪽, 커넥터는 차체 안쪽. 장치 0° (x) = 커넥터 반대쪽으로 가정 (실물로 확인)
LDS = dict(body=39.7, body_h=20.0, ear_out=7.5, ear_w=9.0, ear_t=4.0, ear_y=12.0, hole_d=2.7, head_d=36.0, gap_d=33.0, gap_h=1.0,
           H=34.0, scan_z=27.5, inset=2.0)
# 볼트 고정 브래킷 (PLA): 윗판 위 막대 (t_bar) + 윗판 끝 앞 턱 (전체 길이, lip_h 높이) + 가운데 앞면 벽 (t_web) + 아래 판 (t_low, 라이다 장착).
#   막대 아래 위치핀 Ø boss_d x boss_h 가 윗판 기존 카운터보어 (Ø6.5 x 3.4) 에 들어가고, 기존 윗판 나사 M3x12 -> M3x18 (screw_L) 로 같은 인서트에.
#   앞 = 버팀벽 L1/R1 위 발 4개, 뒤 = 벽 뒤 끝 2개. 앞 막대는 RM-X52 맨 아래 서보 (Y 111.3) 앞 front_y0 부터, 뒤 막대는 퍽 컵 받침 앞 1 mm 까지
LDSM = dict(t_bar=4.0, t_web=4.0, t_low=4.0, fit=0.1, lip_h=4.0, w_c=64.0, low_y0=40.0, boss_d=6.3, boss_h=3.3, screw_L=18.0,
            front_bar_x=119.0, front_y0=113.5, rear_y0=103.0, ear_screw_L=8.0)
LDS_SCREW_TAGS = ('FootL1_1', 'FootL1_2', 'FootR1_1', 'FootR1_2', 'LEnd', 'REnd')
RS_SELF_VIEW = ('TopPlate_Front', 'SideWall_L', 'SideWall_R', 'LidarMount_F')     # 앞 D435 시야 맨 아래에 보이는 차체 (자기 가림, [V6] 에 기록)
FIT_OK = {frozenset(('RealSense_Bracket', 'Profile_Cross')):
          (2 * 0.5 * (RS['seat_y'] - RS['prof_y0']) * _RS_TAPER * 40.0, f'RealSense 브래킷 선반이 프로파일 앞·뒤 면을 조이는 끼워맞춤 (프로파일 아랫면에서 한쪽 {_RS_TAPER:.2f})')}
# 하판 분할 (256 베드): 이음선 Y = SplitY, 앞 조각에서 뒤 조각으로 주먹장(도브테일). 출력 틈 한쪽 0.15. 윗판도 같은 모양
#   (2026-10-19 최적화) 크래들 밖 |X| 65, 80 으로 옮겼던 4개를 (2026-10-19 밤, 사용자 지시) 3개 (X 0, ±65) 로 바꿈.
#   가운데 주먹장 자리는 배터리 크래들 1 의 앞 벽이 지나가므로, 그 벽을 주먹장 폭 + 여유만큼 끊음 (CRADLE_TAB_CLEAR)
SPLIT = dict(c=0.15, tabs_x=(-65.0, 0.0, 65.0), neck=10.0, head=14.0, depth=8.0, hole_min=1.5)
CRADLE_TAB_CLEAR = 1.5   # 크래들 벽을 끊는 폭 = 주먹장 머리 + 출력 틈 + 이 값 (양쪽), 이음선 띠 위아래도 같은 여유
#   fit: 프로파일과 클립 안쪽 틈(한쪽), key_in: T홈 키 끝의 중심 거리 (슬롯 립 안쪽 8.2 보다 0.2 바깥)
#   front_limit: 클립 앞면 ~ 뒤 모터 나사 공구 공간 최소 거리. 클립 앞벽 두께는 이 값으로 자동 계산
# (2026-10-19 밤, 사용자 지시) 벽 버팀벽 일체형: 별도 리브 브래킷 대신 벽 바깥 면에 사각 웹 + 위·아래 발을 한 몸으로 출력
#   벽당 3개 (모터 나사 공구 공간 사이 빈 구간, 예전 리브 자리). 아래 발 -> 하판 (하판 아래에서 M3x12), 위 발 -> 윗판 (위에서 M3x12)
#   나사는 웹 중심선 위 (u = 벽 바깥 면에서 8, 18): 아래 나사는 아래 발 속, 위 나사는 위 발 속에서 끝나 웹과 만나지 않음
#   벽 끝 고정은 뒤 끝(프로파일 칼라 옆이라 버팀벽 불가)만 남김: 벽 아랫면·윗면 인서트 1개씩
BT = dict(depth=24.0, web_t=5.0, foot_w=24.0, foot_t=8.0, fillet=3.0, screw_u=(8.0, 18.0), hole_depth=7.0)
# (2026-10-19 밤, 사용자 지시) RM-X52 매니퓰레이터를 윗판 앞 조각에 올림. 브라켓은 윗판과 한 몸 (사용자 3MF 브라켓을 다시 설계)
#   맨 아래 XM430 을 U자 홀더로 잡음: 양옆 귀판 (측면 M2.5 탭 4개씩) + 뒤 벽 (끝면 M2.5 탭 위 줄 2개), 귀판·뒤 벽 안쪽 면은
#   서보에서 fit 만큼 떨어지고 나사 자리의 패드(Ø pad_d)만 서보에 닿음. 패드와 서보 사이 조립 틈 pad_gap (서보를 위에서 밀어 넣고
#   나사를 조이면 귀판이 휘어 닫힘). 귀판 바깥 면 ~ 서보 면 = wall -> M2.5x6 물림 2.0 (탭 깊이 3)
#   gap: 서보 바닥 ~ 윗판 윗면. top: 귀판 윗면 높이 (서보 바닥에서, 위 회전 프레임 FR12-S102 와 7 mm). ear_front: 귀판 앞 끝 (요축 기준 y)
#   측면 커넥터 창 = 서보 커넥터 홈 + notch_margin, 아래는 윗판 윗면까지 열림 (플러그·케이블이 아래 케이블 구멍으로)
#   보강: 밑동 모깎기 (바깥 R fillet_out, 안 R fillet_in), 귀판 앞 끝 바깥 삼각 보강, 뒤 벽 양 끝 뒤쪽 삼각 보강 (gusset_*)
#   케이블 구멍: 윗판에 양쪽 창 바깥 아래 장공 (cable_x, 길이 x 폭) -> 아래 상단 OpenCR
#   팔 무게 0.70 kg (e-Manual), 서보 5개 x 82 g 은 각 몸체 중심, 나사·너트는 강, 나머지는 부피 비례로 맞춤
ARM = dict(gap=2.0, fit=0.25, pad_gap=0.1, wall=4.0, pad_d=6.4, top=29.0, ear_front=4.0, notch_margin=(1.0, 0.5, 1.0),
           fillet_out=3.0, fillet_in=2.0, gusset_t=4.0, gusset_out=12.0, gusset_h=16.0, screw_L=6.0,
           cable_x=27.0, cable_len=14.0, cable_w=10.0, mass_g=700.0, reach=380.0, payloads=(200.0, 500.0),
           sweep_step=15.0)

# --- 부품 데이터 (출처: design_review.md 의 "치수 출처" 표) ---
# XM430-W210-T 공식 도면 "XM430/XH430 (HINGE)" 2019-03-19. 로컬 좌표 = 모터 STEP 로컬 좌표
# (원점 = 출력축 중심, 출력축 = +Z, 케이스 Z -17~17, 축에서 가까운 끝면 = +Y 11.25)
# 아래 도면값은 [2] 에서 공식 STEP 측정값과 비교한다 (측면 탭 위치·깊이, 혼 면). 커넥터 범위는 STEP 측정값으로 덮어씀
XM430 = dict(
    side_taps_yz=[(-4.0, -6.0), (-4.0, 6.0), (-28.0, -6.0), (-28.0, 6.0)],  # M2.5x0.45 DP3.0 max (양 측면)
    tap_depth=3.0,
    horn_face_z=19.0,     # HN12-N101 혼 면 = 케이스 앞면 + 2
    hub_end_z=21.2,       # Ø8 허브 끝 = 혼 면 + 2.2
    conn_y=(-21.75, -7.75), conn_z=(-17.0, -8.5),   # 측면 TTL 커넥터 (도면 축척 근사 -> STEP 커버 범위로 교체)
    mass_g=82.0,          # e-Manual
)
# OpenCR 1.0: e-Manual + 공식 레이아웃 도면 OpenCR_REVH.pdf. 로컬: x = 105 방향(도면 왼->오), y = 75 방향(도면 아래->위),
# z = 부품면 위. 원점 = 보드 중심, PCB 뒷면 z=0
# (2026-10-21) 사용자 OpenCR_REVH.stl 과 비교해 포락을 넓힘: 뒷면 핀 3.81 (이전 3.2), DC 잭 앞 -55.99 (이전 -55.8),
#   구멍 둘레 비움을 모서리 사각에서 원통으로 (실제 부품이 구멍 중심 3.1 mm 까지 옴). 실제 점의 99.2 % -> 구멍 안쪽 빼고 전부 포락 안
OPENCR = dict(L=105.0, W=75.0, T=1.7, hole_d=4.0, holes=[(sx * 48.0, sy * 33.0) for sx in (-1, 1) for sy in (-1, 1)],
              comp_top=14.0, comp_bot=3.9,
              cut_top_r=3.6, cut_top_h=3.5,   # 부품면: 나사 머리·와셔 자리 (r 3.6, 보드 위 3.5 까지)
              cut_top_r2=3.0,                 #   그 위로는 r 3.0 (드라이버 자리, 실제 부품은 r 3.11 부터)
              cut_bot_r=3.9,                  # 뒷면: 스페이서 (육각 외접 3.18)·하판 일체 기둥 (r 3.75). 4.0 이면 포락 모서리 (±52, ±37) 에 접해 불리언 실패
              # 가장자리 돌출 부품 (도면 축척 측정, 근사): (x0, x1, y0, y1, 높이)
              overhang=dict(power_switch=(-56.7, -52.5, -7.0, -1.5, 11.0), dc_jack=(-56.1, -52.5, -28.7, -20.1, 11.0),
                            micro_usb=(52.5, 53.7, -6.1, 2.5, 3.0)),
              # 접근 공간 (설계 여유): (x0, x1, y0, y1, z0, z1)
              zones=dict(DXL_TTL_RS485=(-29.0, 46.0, -57.5, -37.5, 1.7, 13.7),
                         Power_DC_Deans=(-77.5, -52.5, -37.5, 0.0, 1.7, 15.7),
                         MicroUSB=(52.5, 77.5, -8.0, 4.0, 1.7, 9.7)))
# TFmini Plus: Benewake 데이터시트 A07 / 사용자 매뉴얼 Fig.4
TFMINI = dict(W=35.0, H=18.5, D=21.0, hole_dx=28.0, hole_dz=11.5, hole_depth=4.0, fov=3.6, div=6.0,
              gland_from_back=2.7)
# LB-012: ROBOTIS 공식 판매 페이지 (88 x 35 x 26, 106 g). 커넥터 종류·케이블 위치는 미확인
BATTERY = dict(L=88.0, W=35.0, H=26.0)
# 배터리 크래들 (설계 제안)
# (2026-10-19 최적화, 사용자 선택) 배터리 크래들을 하판과 한 몸으로: 바닥판·나사 없음, 배터리는 하판 윗면에 바로 놓임.
#   옆벽 2 + 스토퍼 벽 (높이 13), 스트랩 홈 (폭 16, 깊이 1.5) 은 하판 윗면에 내고 크래들 벽 아래를 지나감
CRADLE = dict(clear=0.3, base=0.0, wall=2.0, wall_h=13.0, strap_w=15.0, strap_t=1.2, groove_w=16.0,
              groove_d=1.5, strap_x=22.0)
# Jetson 코너 클램프 (설계 제안)
JCLAMP = dict(clear=0.3, wall=3.0, arm=10.0, lip=1.0, lip_t=2.0, lip_gap=0.2, tab=9.0, tab_w=9.0, tab_h=4.0)

# --- 무게·무게중심 ---
# 구매 부품 질량 (공식 자료, g): XM430 e-Manual 82 / OpenCR e-Manual 60 / TFmini Plus 데이터시트 A07 12±1 /
# LB-012 판매 페이지 106 / Jetson Orin Nano 개발자 키트 NVIDIA 캐리어 사양서 SP-11324 0.175 kg (JetsonHacks 실측 176 g, 전원 어댑터 제외)
# D435: 데이터시트 337029-017 표 3-52 75 g (±10%) -> 2026-10-22 사용자 값 72 g
# 바퀴 (2026-10-21, 사용자 STL left_tire / right_tire, 무게 36 g 사용자 지정). STL 좌표: 축 = Y, 허브 혼 쪽 면 y = +face (오른쪽) / -face (왼쪽)
#   고무 r 24~33, 휠 r 3.5~31, 허브 원판 y 3~9 (오른쪽), 혼 쪽 면에 Ø8.5 깊이 2 홈 (XM430 Ø8 허브) + Ø6.2 구멍 (Ø4.5 보스) + 반대쪽 Ø8.8 홈,
#   Ø2.0 구멍 4개 PCD 16 (45° 위치 = XM430 혼 M2 탭 8개 중 4개), 바깥쪽 카운터보어 Ø4.6 깊이 4 (나사 머리 자리 y 7)
#   XM430 공식 STEP: Ø8 허브 끝 Z 21.2 (혼 면 + 2.2, 모따기 포함) > 바퀴 홈 깊이 2 -> 바퀴가 혼 면에서 0.2 떠서 앉음 (seat_gap)
#   혼 M2 탭 Ø1.6 은 혼 두께 2.0 (Z 17~19) 를 지나 케이스 면에서 끝남 -> 나사 끝은 혼 면에서 2.0 안쪽까지만
WHEEL = dict(D=66.0, W=18.2, face=9.0, seat_gap=0.2, mass_g=36.0,
             ring=(21.0, 33.0, 9.1), hub=(21.5, 3.0, 9.0), pocket=(8.5, 2.0), bore=6.2, far_pocket=(8.8, 2.0),
             pcd=16.0, hole_d=2.0, cb_d=4.6, seat=7.0, screw_L=3.0, dk=3.8, k=2.0, tap_d=1.6, tap_chamfer=0.3, tool_d=4.0)
WHEEL['center'] = WHEEL['seat_gap'] + WHEEL['face']                         # 혼 면 ~ 바퀴 중심 (축 방향)
WHEEL['engage'] = WHEEL['screw_L'] - (WHEEL['face'] - WHEEL['seat']) - WHEEL['seat_gap']   # 혼 탭 물림 0.8
CATALOG_G = dict(motor=XM430['mass_g'], board=60.0, sensor=12.0, battery=106.0, jetson=176.0, camera=72.0, arm=ARM['mass_g'],
                 wheel=WHEEL['mass_g'], lidar=42.0)
# 집게 카메라 UC-684_B0201 (gripcam): 순수 무게 미공개 -> GripperCam_Mount.json 의 가정값 (보드 + 렌즈, 케이블 제외)을 [11e] 에서 넣음
# 밀도 (g/cm³)
DENS = dict(pla=1.24, al6061=2.70, steel=7.85, brass=8.50, nylon=1.15)
# 프린팅 부품 (하판·벽·브래킷 모두 PLA) 질량: 채움 100% (상한) 와 추정 (외벽 PRINT_SHELL + 채움 PRINT_INFILL)
PRINT_SHELL, PRINT_INFILL = 1.2, 0.25
PRINT_CASES = (('full', 'PLA 채움 100% (상한)'), ('est', f'PLA 추정 (외벽 {PRINT_SHELL:g} + 채움 {PRINT_INFILL * 100:g}%)'))

# =====================================================================================
logf = open(LOG, 'w', encoding='utf-8')
REPORT_DATA = OrderedDict()


def L(*a):
    msg = ' '.join(str(x) for x in a)
    print(msg)
    logf.write(msg + '\n')
    logf.flush()


def rep(key, value):
    REPORT_DATA[key] = value


def fbb(b):
    return (f"X[{b.XMin:.2f},{b.XMax:.2f}] Y[{b.YMin:.2f},{b.YMax:.2f}] Z[{b.ZMin:.2f},{b.ZMax:.2f}] "
            f"({b.XLength:.2f} x {b.YLength:.2f} x {b.ZLength:.2f})")


def bbd(b):
    return [round(v, 3) for v in (b.XMin, b.XMax, b.YMin, b.YMax, b.ZMin, b.ZMax)]


def sha256(p):
    h = hashlib.sha256()
    with open(p, 'rb') as f:
        for blk in iter(lambda: f.read(1 << 20), b''):
            h.update(blk)
    return h.hexdigest()


# ---------- 수식 도우미 ----------
def NS():
    return SimpleNamespace(**{k: v[0] for k, v in LIVE.items()})


def ev(expr):
    return float(eval(str(expr), {'__builtins__': {}}, {'Params': NS()}))


def ex_add(e, v):
    """수식 문자열 e 에 상수 v 를 더한 수식"""
    v = round(float(v), 6)
    e = str(e).strip()
    if e in ('0', '0.0'):
        return f'{v:g}'
    if v == 0:
        return e
    return f'({e}) + {v:g}' if v > 0 else f'({e}) - {-v:g}'


def ex_neg(e):
    e = str(e).strip()
    return '0' if e in ('0', '0.0') else f'-({e})'


def set_place(obj, ex, ey, ez, rot=None):
    obj.Placement = App.Placement(App.Vector(ev(ex), ev(ey), ev(ez)), rot or App.Rotation())
    for k, e in (('x', ex), ('y', ey), ('z', ez)):
        if 'Params.' in str(e):
            obj.setExpression(f'Placement.Base.{k}', str(e))


def rot_from_axes(xm, ym, zm):
    """로컬 x,y,z 축이 각각 월드 xm,ym,zm 으로 가는 회전"""
    assert abs(xm.cross(ym).sub(zm).Length) < 1e-9, 'not right-handed'
    m = App.Matrix(xm.x, ym.x, zm.x, 0, xm.y, ym.y, zm.y, 0, xm.z, ym.z, zm.z, 0, 0, 0, 0, 1)
    return App.Rotation(m)


V = App.Vector
XA, YA, ZA = V(1, 0, 0), V(0, 1, 0), V(0, 0, 1)


# ---------- 형상 도우미 ----------
def gshape(o):
    """STEP 가져오기 객체의 전역 형상 (부모 App::Part Placement 포함)"""
    s = Part.getShape(o, '', needSubElement=False, transform=False).copy()
    s.Placement = o.getGlobalPlacement()
    return s


def shape_of(o):
    return Part.getShape(o, '', needSubElement=False, transform=True)


def box(x0, x1, y0, y1, z0, z1):
    return Part.makeBox(x1 - x0, y1 - y0, z1 - z0, V(x0, y0, z0))


def cyl(d, z0, z1, x=0.0, y=0.0):
    return Part.makeCylinder(d / 2, z1 - z0, V(x, y, z0), ZA)


def cyly(d, y0, y1, x, z):
    return Part.makeCylinder(d / 2, y1 - y0, V(x, y0, z), YA)


def cylx(d, x0, x1, y, z):
    return Part.makeCylinder(d / 2, x1 - x0, V(x0, y, z), XA)


def hexprism(s, z0, z1, x=0.0, y=0.0):
    r = s / math.sqrt(3)
    pts = [V(x + r * math.cos(math.radians(30 + 60 * i)), y + r * math.sin(math.radians(30 + 60 * i)), z0) for i in range(6)]
    return Part.Face(Part.makePolygon(pts + [pts[0]])).extrude(V(0, 0, z1 - z0))


def fuse_all(shapes):
    s = shapes[0]
    for t in shapes[1:]:
        s = s.fuse(t)
    return s.removeSplitter()


def cut_all(s, tools):
    for t in tools:
        s = s.cut(t)
    return s


def screw_pan(x, y, z_head, length, dirn, dk=M3_PAN['dk'], k=M3_PAN['k'], d=3.0):
    """냄비/소켓 머리 나사. z_head = 머리 자리면.
    dirn=-1: 축이 아래로 (머리가 위, z_head 위에 머리). dirn=+1: 축이 위로 (머리가 아래)"""
    if dirn < 0:
        return fuse_all([cyl(dk, z_head, z_head + k, x, y), cyl(d, z_head - length, z_head, x, y)])
    return fuse_all([cyl(dk, z_head - k, z_head, x, y), cyl(d, z_head, z_head + length, x, y)])


def screw_pan_y(x, y_head, z, length, dk, k, d):
    """+Y 방향으로 들어가는 냄비머리 나사 (머리 자리면 y_head)"""
    return fuse_all([cyly(dk, y_head - k, y_head, x, z), cyly(d, y_head, y_head + length, x, z)])


def screw_x(x_head, y, z, length, dirn, dk, k, d):
    """X 방향 렌치볼트. x_head = 머리 자리면, dirn = 축이 들어가는 방향 (+1: +X, -1: -X)"""
    xs = sorted([x_head, x_head + dirn * length])
    xh = sorted([x_head, x_head - dirn * k])
    return fuse_all([cylx(d, xs[0], xs[1], y, z), cylx(dk, xh[0], xh[1], y, z)])


def standoff_mf(x, y, z_face, dirn, body=STANDOFF_L, stud=STANDOFF_STUD, af=STANDOFF_AF):
    """M3 수-암 육각 스페이서. z_face = 하판 면.
    dirn=+1: 하판 위로 서는 스페이서 (수나사가 아래로 하판에 들어감), dirn=-1: 아래로 매달림.
    암나사는 탭 드릴 Ø2.5 로 몸통 전체 관통 단순화"""
    if dirn > 0:
        b = hexprism(af, z_face, z_face + body, x, y).cut(cyl(M3_TAP_D, z_face - 1, z_face + body + 1, x, y))
        s = cyl(3.0, z_face - stud, z_face, x, y)
    else:
        b = hexprism(af, z_face - body, z_face, x, y).cut(cyl(M3_TAP_D, z_face - body - 1, z_face + 1, x, y))
        s = cyl(3.0, z_face, z_face + stud, x, y)
    return b.fuse(s).removeSplitter()


# ---------- 문서 객체 도우미 ----------
DOC = None


def group(name, label=None, parent=None):
    """그룹 이름 = 라벨 (요청 객체 이름 그대로). label 인자는 설명으로 Label2 에 저장"""
    g = DOC.addObject('App::DocumentObjectGroup', name)
    g.Label = name
    if label and label != name:
        g.Label2 = label
    if parent is not None:
        parent.addObject(g)
    return g


def feature(name, shape, grp, color, transp=0, desc='', visible=True):
    o = DOC.addObject('Part::Feature', name)
    o.Label = name
    o.Shape = shape
    if desc:
        o.Label2 = desc
    grp.addObject(o)
    o.ViewObject.ShapeColor = color
    o.ViewObject.Transparency = transp
    o.ViewObject.Visibility = visible
    return o


def import_step(path):
    App.ParamGet('User parameter:BaseApp/Preferences/Mod/Import/hSTEP').SetBool('ReadShowDialogImport', False)
    pi = App.ParamGet('User parameter:BaseApp/Preferences/Mod/Import')
    pi.SetInt('ImportMode', 0)
    pi.SetBool('UseLinkGroup', False)
    before = set(o.Name for o in DOC.Objects)
    t = time.time()
    ImportGui.insert(path, DOC.Name)
    new = [o for o in DOC.Objects if o.Name not in before]
    roots = [o for o in new if o.TypeId == 'App::Part' and not [p for p in o.InList if p in new]]
    L(f"  import {os.path.basename(path)}: {time.time() - t:.1f}s, 새 객체 {len(new)}개, 루트 {[r.Label for r in roots]}")
    assert len(roots) == 1, 'STEP 루트 App::Part 가 1개가 아님'
    return roots[0], new


# ---------- 하판 스케치 도우미 ----------
def plate_sketch(body, name, z_expr, flip):
    """flip=False: 윗면 스케치, 법선 +Z. flip=True: 아랫면 스케치, X축 180° 회전 (스케치 v = -월드 y)"""
    sk = body.newObject('Sketcher::SketchObject', name)
    sk.MapMode = 'Deactivated'
    rot = App.Rotation(XA, 180) if flip else App.Rotation()
    sk.Placement = App.Placement(V(0, 0, ev(z_expr)), rot)
    if 'Params.' in z_expr:
        sk.setExpression('Placement.Base.z', z_expr)
    return sk


def sketch_holes(sk, holes, flip):
    """holes: [(x_expr, y_expr, d, 용도)] 월드 좌표 수식. 지름/위치 구속 + 수식 연결"""
    C = Sketcher.Constraint
    for (xe, ye, d, _) in holes:
        u, v = ev(xe), ev(ye)
        ve = ex_neg(ye) if flip else ye
        if flip:
            v = -v
        i = sk.addGeometry(Part.Circle(V(u, v, 0), ZA, d / 2), False)
        sk.addConstraint(C('Diameter', i, d))
        cx = sk.addConstraint(C('DistanceX', -1, 1, i, 3, u))
        cy = sk.addConstraint(C('DistanceY', -1, 1, i, 3, v))
        if 'Params.' in str(xe):
            sk.setExpression(f'Constraints[{cx}]', str(xe))
        if 'Params.' in str(ve):
            sk.setExpression(f'Constraints[{cy}]', str(ve))


def sketch_slot(sk, cx, cy, length, width, cx_e=None, cy_e=None):
    """Y 방향 장공 (중심 cx,cy, 전체 길이, 폭). 완전 구속. cx_e, cy_e: 중심 위치 수식 (스프레드시트 연결)"""
    r, h = width / 2, length / 2 - width / 2
    C = Sketcher.Constraint
    a1 = sk.addGeometry(Part.ArcOfCircle(Part.Circle(V(cx, cy + h, 0), ZA, r), 0, math.pi), False)
    a2 = sk.addGeometry(Part.ArcOfCircle(Part.Circle(V(cx, cy - h, 0), ZA, r), math.pi, 2 * math.pi), False)
    l1 = sk.addGeometry(Part.LineSegment(V(cx - r, cy + h, 0), V(cx - r, cy - h, 0)), False)
    l2 = sk.addGeometry(Part.LineSegment(V(cx + r, cy - h, 0), V(cx + r, cy + h, 0)), False)
    # 끝점-끝점 접선 구속 (일치 + 접선)
    sk.addConstraint(C('Tangent', a1, 2, l1, 1))
    sk.addConstraint(C('Tangent', l1, 2, a2, 1))
    sk.addConstraint(C('Tangent', a2, 2, l2, 1))
    sk.addConstraint(C('Tangent', l2, 2, a1, 1))
    sk.addConstraint(C('Vertical', l1))
    sk.addConstraint(C('Radius', a1, r))
    sk.addConstraint(C('Equal', a1, a2))
    c1 = sk.addConstraint(C('DistanceX', -1, 1, a1, 3, cx))
    c2 = sk.addConstraint(C('DistanceY', -1, 1, a1, 3, cy + h))
    sk.addConstraint(C('DistanceY', a2, 3, a1, 3, 2 * h))
    if cx_e and 'Params.' in cx_e:
        sk.setExpression(f'Constraints[{c1}]', cx_e)
    if cy_e and 'Params.' in cy_e:
        sk.setExpression(f'Constraints[{c2}]', ex_add(cy_e, h))


def sketch_rect(sk, x0e, x1e, y0e, y1e, flip=False):
    """월드 좌표 수식으로 지정한 사각형 (완전 구속). flip=True 이면 스케치 v = -월드 y"""
    C = Sketcher.Constraint
    if flip:
        v0e, v1e = ex_neg(y1e), ex_neg(y0e)
    else:
        v0e, v1e = y0e, y1e
    x0, x1, v0, v1 = ev(x0e), ev(x1e), ev(v0e), ev(v1e)
    p = [V(x0, v0, 0), V(x1, v0, 0), V(x1, v1, 0), V(x0, v1, 0)]
    ls = [sk.addGeometry(Part.LineSegment(p[i], p[(i + 1) % 4]), False) for i in range(4)]
    for i in range(4):
        sk.addConstraint(C('Coincident', ls[i], 2, ls[(i + 1) % 4], 1))
    sk.addConstraint(C('Horizontal', ls[0])); sk.addConstraint(C('Horizontal', ls[2]))
    sk.addConstraint(C('Vertical', ls[1])); sk.addConstraint(C('Vertical', ls[3]))
    for (gi, pi_, kind, val, e) in ((ls[0], 1, 'DistanceX', x0, x0e), (ls[0], 1, 'DistanceY', v0, v0e),
                                    (ls[1], 2, 'DistanceX', x1, x1e), (ls[1], 2, 'DistanceY', v1, v1e)):
        c = sk.addConstraint(C(kind, -1, 1, gi, pi_, val))
        if 'Params.' in str(e):
            sk.setExpression(f'Constraints[{c}]', str(e))


def pocket(body, name, sk, mode, depth=None):
    pk = body.newObject('PartDesign::Pocket', name)
    pk.Profile = sk
    if mode == 'through':
        pk.Type = 'ThroughAll'
        try:
            pk.SideType = 'Symmetric'
        except Exception:
            pk.Midplane = True
    else:
        pk.Type = 'Length'
        pk.Length = depth
    pk.Refine = False
    sk.ViewObject.Visibility = False
    return pk


# ---------- 검사 도우미 ----------
def overlap_volume(a, b):
    if not a.BoundBox.intersect(b.BoundBox):
        return 0.0
    bs = [s for s in b.Solids if s.BoundBox.intersect(a.BoundBox)]
    tot = 0.0
    for sa in a.Solids:
        if not sa.BoundBox.intersect(b.BoundBox):
            continue
        for sb in bs:
            if sa.BoundBox.intersect(sb.BoundBox):
                tot += sa.common(sb).Volume
    return tot


def bbox_gap(a, b):
    dx = max(0, max(a.XMin, b.XMin) - min(a.XMax, b.XMax))
    dy = max(0, max(a.YMin, b.YMin) - min(a.YMax, b.YMax))
    dz = max(0, max(a.ZMin, b.ZMin) - min(a.ZMax, b.ZMax))
    return (dx * dx + dy * dy + dz * dz) ** 0.5


def min_dist(a, b, max_faces=300):
    """솔리드 쌍별 최소 거리. 면이 많은 쌍은 distToShape 대신 bbox 거리(하한값)를 사용
    (큰 컴파운드끼리 distToShape 는 메모리 폭증 위험)"""
    best, how = 1e9, 'exact'
    for sa in a.Solids:
        for sb in b.Solids:
            g = bbox_gap(sa.BoundBox, sb.BoundBox)
            if g >= best:
                continue
            if len(sa.Faces) + len(sb.Faces) <= max_faces:
                d = sa.distToShape(sb)[0]
            else:
                d, how = g, 'bbox(하한)'
            if d < best:
                best = d
    return best, how


def cyl_centers(shape, d, axis, tol=1e-3, zlen=None):
    """지름 d, 축 방향 axis 인 원통면 중심 (축에 수직한 두 좌표).
    zlen: Z 축 구멍의 깊이(면 높이)로 거름 (지름이 같은 카운터보어와 통과 구멍 구분용)"""
    out = set()
    for f in shape.Faces:
        su = f.Surface
        if zlen is not None and abs(f.BoundBox.ZLength - zlen) > 1e-3:
            continue
        if isinstance(su, Part.Cylinder) and abs(su.Radius * 2 - d) < tol and abs(abs(su.Axis.dot(axis)) - 1) < 1e-6:
            c = su.Center
            if abs(axis.z) > 0.5:
                out.add((round(c.x, 3), round(c.y, 3)))
            elif abs(axis.y) > 0.5:
                out.add((round(c.x, 3), round(c.z, 3)))
            else:
                out.add((round(c.y, 3), round(c.z, 3)))
    return sorted(out)


def match_points(want, have):
    """want 각 점에 대해 have 에서 가장 가까운 점까지의 거리 최대값"""
    if not want:
        return 0.0
    if not have:
        return float('inf')
    return max(min(math.hypot(a[0] - b[0], a[1] - b[1]) for b in have) for a in want)


# =====================================================================================
def main():
    global DOC
    t0 = time.time()
    App.ParamGet('User parameter:BaseApp/Preferences/Document').SetBool('CreateBackupFiles', False)
    L('=== TeamRobot 6WD 하판 조립 모델 생성 ===')
    L('FreeCAD', '.'.join(App.Version()[:3]), App.Version()[3])
    L('시각', time.strftime('%Y-%m-%d %H:%M:%S'))
    rep('freecad_version', '.'.join(App.Version()[:3]))
    rep('generated', time.strftime('%Y-%m-%d %H:%M:%S'))
    L('\n[0] 입력 STEP (읽기 전용)')
    hashes = {}
    for p in (DXL_STEP, JET_STEP, ARM_STEP, CUP_FC, GC_CAM_STEP, GC_BRACKET, GC_MOUNT, WR_MOUNT, WR_BRACKET, WHEEL_STL['L'], WHEEL_STL['R'],
              OPENCR_STL, RS_STL, RS_3MF):
        hashes[p] = sha256(p)
        L(f"  {p}  {os.path.getsize(p)} bytes  sha256={hashes[p]}")
    rep('inputs', {p: {'bytes': os.path.getsize(p), 'sha256': h} for p, h in hashes.items()})
    for outp in (OUT_FCSTD, OUT_STEP):
        assert os.path.realpath(outp) not in hashes, '출력 경로가 원본과 같음'

    DOC = App.newDocument('TeamRobot_6WD_Chassis')
    DOC.Label = 'TeamRobot_6WD_Chassis'
    C = Sketcher.Constraint

    # ---- 스프레드시트 ----
    sp = DOC.addObject('Spreadsheet::Sheet', 'Params')
    sp.Label = 'Params'

    def sheet_row(r, cells, alias=None):
        for col, val in zip('ABCDE', cells):
            sp.set(f'{col}{r}', str(val))
        if alias:
            sp.setAlias(f'B{r}', alias)

    sheet_row(1, ["'LIVE 파라미터 (B열 값을 바꾸고 재계산하면 하판 구멍과 부품 배치가 갱신됨)"])
    sheet_row(2, ['이름', '값', '단위', '상태', '설명'])
    row = 3
    for k, (v, u, st, d) in LIVE.items():
        sheet_row(row, [k, f'{v:g}', u, st, d], alias=k)
        row += 1
    meas_row = row + 1
    sheet_row(meas_row, ["'측정/도면 상수 (수식에서 참조 - 수정 금지)"])
    DOC.recompute()

    # ---- STEP 가져오기 ----
    L('\n[1] STEP 가져오기 (원본 형상은 숨김 그룹에 그대로 보존, 조립은 App::Link 로 배치)')
    g_src = group('STEP_Originals', 'STEP_Originals (숨김, 수정 금지)')
    dxl_root, dxl_new = import_step(DXL_STEP)
    jet_root, jet_new = import_step(JET_STEP)
    arm_root, arm_new = import_step(ARM_STEP)
    gcam_root, gcam_new = import_step(GC_CAM_STEP)
    for r in (dxl_root, jet_root, arm_root, gcam_root):
        g_src.addObject(r)
        r.ViewObject.Visibility = False
    GC = json.load(open(GC_MOUNT, encoding='utf-8'))
    # 집게 윗면 원래 M2.5x5 2개는 브래킷 M2.5x8 로 바뀌므로 팔 조립에서 뺀다 (원본 STEP 파일은 그대로, [11e] 에서 객체 삭제)
    GC_REMOVED = []
    for r_ in GC['removed_arm_screws']:
        ch_ = [c for c in arm_root.Group if c.Label == r_['label']]
        assert len(ch_) == 1 and (ch_[0].Placement.Base - V(*r_['pos'])).Length < 1e-6, f"뺄 팔 나사 {r_['label']} 위치가 장착 정보와 다름"
        GC_REMOVED.append(ch_[0])
    # 손목 롤: 롤 모터 형상 = 옮기기 전 집게 서보 (XM430-W350-T) 복사 + 회전. 그다음 집게 쪽 부품 (FR12_H104 앞 전부) 을 앞으로 DX
    WR = json.load(open(WR_MOUNT, encoding='utf-8'))
    src_ = [c for c in arm_root.Group if c.Label == WR['roll_motor']['source_label']]
    assert len(src_) == 1
    WR_SRC_OBJ, WR_SRC_PL0 = src_[0], App.Placement(src_[0].Placement)       # 롤 모터 = 이 서보 (옮기기 전 위치) 를 MR 로 돌린 링크
    x_src0 = src_[0].Placement.Base.x
    moved_ = 0
    for c in arm_root.Group:
        if c.Label in WR['gripper_children']:
            c.Placement = App.Placement(c.Placement.Base + V(WR['dx'], 0, 0), c.Placement.Rotation)
            moved_ += 1
    DOC.recompute()
    assert moved_ == len(WR['gripper_children']) and abs(src_[0].Placement.Base.x - x_src0 - WR['dx']) < 1e-9, '집게 옮기기 실패'
    WR_SHIFT = App.Matrix()
    WR_SHIFT.move(V(WR['dx'], 0, 0))
    L(f"  손목 롤 ({WR['generated']}): 집게 쪽 RM-X52 부품 {moved_}개를 앞(STEP +X)으로 {WR['dx']:g} mm 옮김 (FR12_H104 와 그 뒤는 그대로)")

    # ---- 2. DYNAMIXEL STEP 측정 ----
    L('\n[2] DYNAMIXEL STEP 측정 (ROBOTIS 공식 XM/XH-430 idler 모델)')
    by = {o.Label: o for o in dxl_new}
    # 공식 모델은 케이스·혼·아이들러를 한 솔리드(DUMMY_DC12_3)로 단순화하고, 케이스 볼트·스페이서·케이블 커버를 따로 둠
    caseM = gshape(by['DUMMY_DC12_3'])
    cb = caseM.BoundBox
    dxl_all = Part.makeCompound([gshape(o) for o in dxl_new if o.TypeId == 'Part::Feature'])
    hub = [f for f in caseM.Faces if isinstance(f.Surface, Part.Cylinder) and abs(f.Surface.Radius - 4.0) < 1e-6
           and f.BoundBox.ZMin > 17.0]
    shaft_axis, shaft_c = hub[0].Surface.Axis, hub[0].Surface.Center
    assert abs(abs(shaft_axis.z) - 1) < 1e-9 and abs(shaft_c.x) < 1e-6 and abs(shaft_c.y) < 1e-6, '출력축이 로컬 Z 가 아님'
    CHX, CY0, CY1 = cb.XMax, cb.YMin, cb.YMax
    # 혼 면 = 출력축 쪽 Ø19.5 원판 윗면 (로컬 Z 17 ~ 20 사이, 폭 15 이상인 Z 법선 평면)
    hf = [f for f in caseM.Faces if isinstance(f.Surface, Part.Plane) and abs(abs(f.Surface.Axis.z) - 1) < 1e-6
          and f.BoundBox.ZLength < 1e-6 and 17.0 < f.BoundBox.ZMin < 20.5 and f.BoundBox.XLength > 15]
    HORN_FACE = max(f.BoundBox.ZMax for f in hf)
    HUB_END = max(f.BoundBox.ZMax for f in hub)
    # Ø8 허브 윗면 (원통 끝 + 모따기, 원통과 Ø4.5 보스 사이 평면) - 바퀴 허브 홈 깊이와 비교
    HUB_TOP = max(f.BoundBox.ZMax for f in caseM.Faces if isinstance(f.Surface, Part.Plane) and f.BoundBox.ZLength < 1e-6
                  and HUB_END - 1e-6 <= f.BoundBox.ZMin < HUB_END + 1.0)
    horn_local = caseM.common(box(-15, 15, -40, 15, 17.0, cb.ZMax + 1))     # 혼 원판 + 허브 (방향 검사용)
    L(f"  STEP 부품: {sorted({o.Label for o in dxl_new if o.TypeId == 'Part::Feature'})}")
    L(f"  케이스 단일 솔리드(혼·아이들러 포함) {fbb(cb)}")
    L(f"  모터 전체 {fbb(dxl_all.BoundBox)}")
    L(f"  출력축: Ø8 허브 원통 축 {tuple(round(c, 4) for c in shaft_axis)} 중심 ({shaft_c.x:.3f},{shaft_c.y:.3f}) -> 로컬 Z")
    L(f"  혼 면 Z={HORN_FACE:.3f} (도면 {XM430['horn_face_z']}), Ø8 허브 끝 Z={HUB_END:.3f} (도면 {XM430['hub_end_z']}), "
      f"축 끝 Ø4.5 보스 Z={cb.ZMax:.3f}, 아이들러 쪽 끝 Z={cb.ZMin:.3f}")
    side = {}
    for f in caseM.Faces:
        su = f.Surface
        if isinstance(su, Part.Cylinder) and abs(su.Radius - 1.025) < 1e-3 and abs(abs(su.Axis.x) - 1) < 1e-6:
            key = (1 if f.BoundBox.Center.x > 0 else -1, round(su.Center.y, 3), round(su.Center.z, 3))
            lo, hi = f.BoundBox.XMin, f.BoundBox.XMax
            a, b = side.get(key, (lo, hi))
            side[key] = (min(a, lo), max(b, hi))
    step_side = sorted({(k[1], k[2]) for k in side})
    step_depth = sorted({round((CHX - v[0]) if k[0] > 0 else (v[1] + CHX), 3) for k, v in side.items()})
    step_entry = sorted({round((CHX - v[1]) if k[0] > 0 else (v[0] + CHX), 3) for k, v in side.items()})
    L(f"  STEP 측면 탭 구멍 Ø2.05 (로컬 Y,Z): {step_side}, 양 측면 {len(side)}개, 깊이 {step_depth} (입구 모따기 {step_entry})")
    L(f"  XM430 공식 도면 측면 탭 M2.5 (로컬 Y,Z): {XM430['side_taps_yz']}, DP{XM430['tap_depth']} max")
    dev = [min(math.hypot(a[0] - b[0], a[1] - b[1]) for b in step_side) for a in XM430['side_taps_yz']]
    L(f"  -> 도면 탭 위치와 STEP 구멍 위치 차이: {[round(d, 4) for d in dev]} mm")
    assert len(side) == 8 and max(dev) < 1e-3, 'XM430 STEP 측면 탭이 도면 위치와 다름 - 하판 구멍 재검토 필요'
    # 나사 물림 기대값: 나사가 케이스로 들어가는 길이 2.0 중 입구 모따기 구간은 겹침이 작다 -> 모따기 깊이만큼 뺀 길이로 비교
    MOTOR_ENGAGE = MOTOR_SCREW_L - (9 - MOTOR_CB_H)
    MOTOR_ENGAGE_CMP = MOTOR_ENGAGE - max(step_entry)
    cvb = gshape(by['DC12_A01_CVR_CABLE_5_1']).BoundBox
    conn_out = max(cvb.XMax - CHX, -cvb.XMin - CHX)
    XM430['conn_y'], XM430['conn_z'] = (cvb.YMin, cvb.YMax), (cvb.ZMin, cvb.ZMax)
    L(f"  측면 TTL 커넥터 커버 {fbb(cvb)} -> 케이스 측면 밖 돌출 {conn_out:.3f} mm (하판 회피 홈 불필요)")
    assert conn_out < 1e-6, '커넥터 커버가 케이스 측면 밖으로 나옴 - 하판 아랫면 회피 홈 필요'
    rep('dxl', dict(step_model='ROBOTIS XM_H-430_idler (XM430/XH430 공식)', case_bbox=bbd(cb), all_bbox=bbd(dxl_all.BoundBox),
                    horn_face_z=HORN_FACE, hub_end_z=HUB_END, shaft_axis='local +Z', step_side_taps_yz=step_side,
                    step_side_tap_depth=step_depth, step_side_tap_entry_chamfer=step_entry,
                    xm430_drawing_side_taps_yz=XM430['side_taps_yz'], drawing_vs_step_offset=[round(d, 4) for d in dev],
                    connector_cover_bbox=bbd(cvb), connector_protrusion=conn_out))
    consts = [('DxlHornFace', HORN_FACE, 'STEP측정', 'XM430 혼 면 로컬 Z (공식 STEP, 도면 17 + 2 와 같음)'),
              ('DxlCaseHalfX', CHX, 'STEP측정', '케이스 로컬 X 반폭 (눕혔을 때 축 높이)')]
    for i, (nm, val, st, d) in enumerate(consts):
        sheet_row(meas_row + 1 + i, [nm, f'{val:g}', 'mm', st, d], alias=nm)
        LIVE[nm] = (float(val), 'mm', st, d)
    sheet_row(meas_row + 4, ["'SCRIPT 전용 파라미터 (변경 시 build_rover.py 재실행)"])
    script_params = [('MOTOR_SCREW_L', MOTOR_SCREW_L), ('MOTOR_CB_H', MOTOR_CB_H), ('WALL_SCREW_L', WALL_SCREW_L),
                     ('WALL_TAP_DEPTH', WALL_TAP_DEPTH), ('TAP_DEPTH', TAP_DEPTH), ('STANDOFF_L', STANDOFF_L),
                     ('STANDOFF_STUD', STANDOFF_STUD), ('PROFILE_L', PROF['L']), ('PROFILE_SCREW_L', PROFILE_SCREW_L),
                     ('COLLAR_H', CLIP['h']), ('BUTTRESS_DEPTH', BT['depth']), ('BUTTRESS_FOOT_T', BT['foot_t']),
                     ('ARM_GAP', ARM['gap']), ('ARM_HOLDER_TOP', ARM['top']), ('ARM_SCREW_L', ARM['screw_L'])]
    for i, (nm, val) in enumerate(script_params):
        sheet_row(meas_row + 5 + i, [nm, f'{val:g}', 'mm', '설계제안', '스크립트 상수'])
    DOC.recompute()

    # ---- 3. Jetson STEP 측정 ----
    L('\n[3] Jetson Orin Nano STEP 측정')
    by2 = {}
    for o in jet_new:
        by2.setdefault(o.Label, []).append(o)
    frame = gshape(by2['375-0137-000'][0])
    pcb = gshape(by2['600-13768-0000-A04'][0])
    fob = frame.optimalBoundingBox()
    jet_local = shape_of(jet_root)
    job = jet_local.optimalBoundingBox()
    pcb_holes = sorted({(round(f.Surface.Center.x, 2), round(f.Surface.Center.y, 2)) for f in pcb.Faces
                        if isinstance(f.Surface, Part.Cylinder) and abs(f.Surface.Radius - 1.375) < 1e-3})
    sink = gshape([o for o in by2['095-0180-000-TS1'] if o.TypeId == 'Part::Feature'][0]).BoundBox
    L(f"  STEP 내용: 개발자 키트 전체 (캐리어 P3768 + 모듈 P3767 + 방열판/팬 + 하부 프레임 375-0137)")
    L(f"  키트 전체(로컬) {fbb(job)}, 솔리드 {len(jet_local.Solids)}개")
    L(f"  하부 프레임 {fbb(fob)} (바닥 개방형 테두리)  캐리어 PCB {fbb(pcb.BoundBox)}")
    L(f"  캐리어 PCB Ø2.75 구멍 중심: {pcb_holes}")
    L(f"  방열판 {fbb(sink)} (핀 = 로컬 XZ 평면과 평행 -> 배기 방향 로컬 ±X)")
    rep('jetson', dict(kit_bbox=bbd(job), frame_bbox=bbd(fob), pcb_bbox=bbd(pcb.BoundBox),
                       pcb_holes_d275=pcb_holes, solids=len(jet_local.Solids), heatsink_bbox=bbd(sink)))
    jfx0, jfx1, jfy0, jfy1, jfz0, jfz1 = fob.XMin, fob.XMax, fob.YMin, fob.YMax, fob.ZMin, fob.ZMax
    JFH = jfz1 - jfz0                  # 프레임 높이 (밑면 ~ 테두리 윗면)
    # 뒤쪽 I/O 커넥터 = 캐리어 PCB 뒤 가장자리(로컬 -Y) 밖으로 0.5 mm 이상 나온 부품 (형상에서 직접 추출)
    pcb_y0 = pcb.BoundBox.YMin
    io_sol = []
    for o in jet_new:
        if o.TypeId != 'Part::Feature' or o.Label == '375-0137-000':      # 하부 프레임 자체는 제외
            continue
        for so in gshape(o).Solids:
            bb_ = so.BoundBox
            if bb_.YMin < pcb_y0 - 0.5 and bb_.ZMax > 1.0:
                io_sol.append(bb_)
    IO = SimpleNamespace(x0=min(b_.XMin for b_ in io_sol), x1=max(b_.XMax for b_ in io_sol),
                         y0=min(b_.YMin for b_ in io_sol), z1=max(b_.ZMax for b_ in io_sol))
    L(f"  뒤쪽 I/O 커넥터 영역 (PCB 뒤 가장자리 밖 돌출 솔리드 {len(io_sol)}개): 로컬 X[{IO.x0:.2f},{IO.x1:.2f}] "
      f"최소 Y {IO.y0:.2f} (프레임 바깥면 {jfy0:.2f}), 최고 Z {IO.z1:.2f}")
    rep('jetson_io', dict(x0=IO.x0, x1=IO.x1, y0=IO.y0, z1=IO.z1, solids=len(io_sol)))
    jcx = (jfx0 + jfx1) / 2

    # ---- 3b. RM-X52 STEP 측정 ----
    L('\n[3b] RM-X52 (OpenMANIPULATOR-X) STEP 측정 (STEP 좌표: X = 팔 앞, Y = 위, Z = 옆. 요축 = X 0, Z 0 의 수직선)')
    arm_top = OrderedDict()          # 최상위 부품 라벨 -> 전역(STEP) 솔리드 목록
    for ch in arm_root.Group:
        leaves = [ch] if ch.TypeId == 'Part::Feature' else [o for o in ch.OutListRecursive if o.TypeId == 'Part::Feature']
        sols = [so for o in leaves for so in gshape(o).Solids]
        if sols:
            arm_top[ch.Label] = sols
    for c_ in GC_REMOVED:                     # 집게 카메라 브래킷 M2.5x8 로 바뀌는 원래 집게 윗면 나사 (질량 분포·회전부에서도 뺌)
        arm_top.pop(c_.Label)
    servo_labels = ['DC12_STD', 'DC12_W-IDLE_ALT1', 'DC12_W-IDLE_ALT001', 'DC12_W-IDLE_ALT002', 'DC12_STD001']
    link_of = {'DC12_STD': 0, 'FR12_S102': 1, 'DC12_W-IDLE_ALT1': 1, 'FR12_H101': 2, 'ILA-A01_OPEN': 2, 'FR12_S101': 2,
               'DC12_W-IDLE_ALT001': 2, 'FR12_H102': 3, 'ILA-A02_OPEN': 3, 'FR12_S103': 3, 'DC12_W-IDLE_ALT002': 3}
    miss = [n for n in list(link_of) + servo_labels if n not in arm_top]
    assert not miss, f'RM-X52 STEP 부품 라벨 없음: {miss}'
    jp = {c.Label: c.Placement.Base for c in arm_root.Group if c.Label in servo_labels}
    J2, J3, J4 = jp['DC12_W-IDLE_ALT1'], jp['DC12_W-IDLE_ALT001'], jp['DC12_W-IDLE_ALT002']
    for nm_, sols in arm_top.items():           # 나머지 = 손목 서보 앞 (집게) - 모두 J4 앞쪽에 있어야 함
        if nm_ not in link_of:
            assert min(s.BoundBox.XMin for s in sols) > J4.x - 5, f'RM-X52 부품 {nm_} 을 관절 링크에 배정할 수 없음'
            link_of[nm_] = 4
    base_body = max(arm_top['DC12_STD'], key=lambda s: s.Volume)
    abb = base_body.BoundBox
    boss = [f for f in base_body.Faces if isinstance(f.Surface, Part.Cylinder) and abs(f.Surface.Radius - 2.25) < 1e-3
            and abs(abs(f.Surface.Axis.y) - 1) < 1e-6 and f.BoundBox.YMin > abb.YMax - 5]
    assert boss and abs(boss[0].Surface.Center.x) < 1e-6 and abs(boss[0].Surface.Center.z) < 1e-6, '요축이 STEP X 0, Z 0 이 아님'
    HWa = abb.ZMax
    st_, et_ = {}, {}
    for f in base_body.Faces:
        su, fb = f.Surface, f.BoundBox
        if not (isinstance(su, Part.Cylinder) and abs(su.Radius - M25_TAP_D / 2) < 1e-3):
            continue
        if abs(abs(su.Axis.z) - 1) < 1e-6:          # 측면 탭 (양쪽)
            e_ = HWa - fb.ZMax if fb.ZMin > 0 else HWa + fb.ZMin
            d_ = HWa - fb.ZMin if fb.ZMin > 0 else HWa + fb.ZMax
            st_.setdefault((round(su.Center.x, 3), round(su.Center.y, 3)), []).append((e_, d_))
        elif abs(abs(su.Axis.x) - 1) < 1e-6 and fb.XMax < abb.XMin + 5:     # 뒤 끝면 탭
            et_.setdefault((round(su.Center.z, 3), round(su.Center.y, 3)), []).append((fb.XMin - abb.XMin, fb.XMax - abb.XMin))
    side_taps, end_taps = sorted(st_), sorted(et_)
    tap_entry = max(e for v in st_.values() for e, _ in v)
    tap_depth = min(d for v in st_.values() for _, d in v)
    end_entry = max(e for v in et_.values() for e, _ in v)
    end_depth = min(d for v in et_.values() for _, d in v)
    ys_, zs_ = sorted({x for x, _ in side_taps}), sorted({y for _, y in side_taps})
    assert len(side_taps) == 4 and len(end_taps) == 4 and abs(ys_[1] - ys_[0] - 24) < 1e-3 and abs(zs_[1] - zs_[0] - 12) < 1e-3, \
        f'RM-X52 맨 아래 서보 탭 배치가 XM430 과 다름: {side_taps} / {end_taps}'
    # 측면 TTL 커넥터 홈 (STEP 단면 측정: X -21 ~ -8, 서보 바닥에서 높이 8.6, 양쪽 측면) - 형상으로 다시 확인
    conn_x, conn_h = (-21.0, -8.0), 8.6
    p_in = box(conn_x[0] + 0.3, conn_x[1] - 0.3, abb.YMin + 0.3, abb.YMin + conn_h - 0.3, HWa - 0.2, HWa)
    p_out = box(conn_x[0] - 2.0, conn_x[0] - 0.5, abb.YMin + 1.0, abb.YMin + conn_h - 1.0, HWa - 0.2, HWa)
    v_in, v_out = base_body.common(p_in).Volume / p_in.Volume, base_body.common(p_out).Volume / p_out.Volume
    assert v_in < 0.02 and v_out > 0.9, f'커넥터 홈 위치가 측정값과 다름 (안 {v_in:.2f}, 밖 {v_out:.2f})'
    # 질량 분포: 서보 82 g x 5 (몸체 중심), 나사·너트 강, 나머지는 부피 비례로 합계 ARM['mass_g'] 에 맞춤
    def cen(sols):
        v = sum(s.Volume for s in sols)
        return sum((s.CenterOfMass * s.Volume for s in sols), V()) * (1.0 / v), v
    rows_ = []
    for nm_, sols in arm_top.items():
        c_, v_ = cen(sols)
        kind = 'servo' if nm_ in servo_labels else ('steel' if nm_.startswith(('WBH', 'NUT2')) else 'rest')
        rows_.append([nm_, kind, v_, c_, link_of[nm_]])
    steel_g = sum(r[2] for r in rows_ if r[1] == 'steel') / 1000 * DENS['steel']
    rest_v = sum(r[2] for r in rows_ if r[1] == 'rest')
    rho_rest = (ARM['mass_g'] - len(servo_labels) * XM430['mass_g'] - steel_g) / rest_v
    ARM_PTS = [((XM430['mass_g'] if k == 'servo' else (v_ / 1000 * DENS['steel'] if k == 'steel' else v_ * rho_rest)), c_, g_)
               for nm_, k, v_, c_, g_ in rows_]
    acg = sum((c_ * m_ for m_, c_, _ in ARM_PTS), V()) * (1.0 / sum(m_ for m_, _, _ in ARM_PTS))
    tip_x = max(s.BoundBox.XMax for nm_, sols in arm_top.items() if link_of[nm_] == 4 for s in sols)
    ARMD = SimpleNamespace(bot=abb.YMin, hw=HWa, y_back=abb.XMin, y_front=abb.XMax, side_taps=side_taps, end_taps=end_taps,
                           tap_entry=tap_entry, tap_depth=tap_depth, end_entry=end_entry, end_depth=end_depth,
                           conn_x=conn_x, conn_h=conn_h, J2=J2, J3=J3, J4=J4, pts=ARM_PTS, cg=acg, tip_x=tip_x,
                           base=base_body, rot=[s for nm_, sols in arm_top.items() if link_of[nm_] > 0 for s in sols],
                           arm_top=arm_top, link_of=dict(link_of), part_mass={r[0]: m_ for r, (m_, _, _) in zip(rows_, ARM_PTS)},
                           child_obj={c.Label: c.Name for c in arm_root.Group})
    L(f"  최상위 부품 {len(arm_top)}개, 솔리드 {sum(len(s) for s in arm_top.values())}개, 전체 {fbb(Part.makeCompound([s for v in arm_top.values() for s in v]).BoundBox)}")
    L(f"  맨 아래 서보 (DC12_STD) 몸체 {fbb(abb)} -> 바닥 Y {abb.YMin:g}, 반폭 {HWa:g}, 요축 = 혼 Ø4.5 보스 축 (0, *, 0)")
    L(f"  측면 M2.5 탭 (STEP X, Y): {side_taps}, 깊이 {tap_depth:.3f}, 입구 모따기 {tap_entry:.3f}")
    L(f"  뒤 끝면 M2.5 탭 (STEP Z, Y): {end_taps}, 깊이 {end_depth:.3f}, 입구 모따기 {end_entry:.3f}")
    L(f"  측면 커넥터 홈 X {conn_x}, 서보 바닥에서 높이 {conn_h} (형상 확인: 홈 안 재료 {v_in:.3f}, 홈 밖 {v_out:.3f})")
    L(f"  관절 축 (서보 원점): J2 ({J2.x:g}, {J2.y:g}), J3 ({J3.x:g}, {J3.y:g}), J4 ({J4.x:g}, {J4.y:g}) - 링크 J2-J3 "
      f"{math.hypot(J3.x - J2.x, J3.y - J2.y):.1f}, J3-J4 {J4.x - J3.x:g} (도면 130 / 124)")
    L(f"  질량: 서보 {len(servo_labels)} x {XM430['mass_g']:g} g + 나사·너트 {steel_g:.1f} g + 나머지 {rest_v:.0f} mm3 x {rho_rest * 1000:.3f} g/cm3 "
      f"= {sum(m_ for m_, _, _ in ARM_PTS):.1f} g (e-Manual 0.70 kg), 무게중심 (STEP) ({acg.x:.1f}, {acg.y:.1f}, {acg.z:.1f})")
    rep('arm_step', dict(parts=len(arm_top), base_bbox=bbd(abb), side_taps=side_taps, end_taps=end_taps, tap_depth=tap_depth,
                         tap_entry=tap_entry, conn_x=conn_x, conn_h=conn_h, joints=[[p.x, p.y, p.z] for p in (J2, J3, J4)],
                         cg_step=[round(acg.x, 2), round(acg.y, 2), round(acg.z, 2)]))

    # ---- 4. 하판 ----
    L('\n[4] 하판 BasePlate (PartDesign Body, 스프레드시트 수식 연결)')
    g_ch = group('Chassis', 'Chassis')
    body = DOC.addObject('PartDesign::Body', 'BasePlate')
    body.Label = 'BasePlate'
    body.Label2 = '하판 250(X) x 270(Y) x 9 단일 솔리드 (재질 미정)'
    g_ch.addObject(body)
    sk = plate_sketch(body, 'PlateOutline', '-Params.PlateT', False)
    W, Lg = ev('Params.PlateW'), ev('Params.PlateL')
    pts = [V(-W / 2, -Lg / 2, 0), V(W / 2, -Lg / 2, 0), V(W / 2, Lg / 2, 0), V(-W / 2, Lg / 2, 0)]
    for i in range(4):
        sk.addGeometry(Part.LineSegment(pts[i], pts[(i + 1) % 4]), False)
    for i in range(4):
        sk.addConstraint(C('Coincident', i, 2, (i + 1) % 4, 1))
    sk.addConstraint(C('Horizontal', 0)); sk.addConstraint(C('Horizontal', 2))
    sk.addConstraint(C('Vertical', 1)); sk.addConstraint(C('Vertical', 3))
    c = sk.addConstraint(C('DistanceX', 0, 1, 0, 2, W)); sk.setExpression(f'Constraints[{c}]', 'Params.PlateW')
    c = sk.addConstraint(C('DistanceY', 1, 1, 1, 2, Lg)); sk.setExpression(f'Constraints[{c}]', 'Params.PlateL')
    sk.addConstraint(C('Symmetric', 0, 1, 1, 2, -1, 1))
    pad = body.newObject('PartDesign::Pad', 'PlatePad')
    pad.Profile = sk
    pad.Length = ev('Params.PlateT')
    pad.setExpression('Length', 'Params.PlateT')
    pad.Refine = False
    sk.ViewObject.Visibility = False
    body.ViewObject.ShapeColor = (0.80, 0.82, 0.86)
    DOC.recompute()

    HOLES_THROUGH, HOLES_TOP_TAP, HOLES_BOT_TAP = [], [], []
    HOLES_MOTOR, HOLES_WALL_CB = [], []     # 모터 M2.5 통과(+윗면 카운터보어), 벽 나사 아랫면 카운터보어
    HOLES_M5 = []                           # 2020 프로파일 M5 통과
    ITEMS = OrderedDict()   # 실제 부품 (간섭 검사 대상)
    ZONES = []              # (feature, 설명, 소유 부품 이름들, 기대: 'free' | 'blocked-ok')

    def item(obj, cat, engage=None, status=''):
        ITEMS[obj.Name] = dict(obj=obj, cat=cat, engage=dict(engage or {}), status=status)
        return obj

    g_mot = group('Motors', 'Motors (DYNAMIXEL x6, STEP 링크)')
    g_bot = group('Bottom_Components', 'Bottom_Components (하판 하단)')
    g_top = group('Top_Components', 'Top_Components (하판 상단)')
    g_br = group('Mounting_Brackets', 'Mounting_Brackets (설계 제안 형상)')
    g_fs = group('Fasteners', 'Fasteners (단순화 나사·너트·스페이서)')
    g_ref = group('Reference', 'Reference (참조/여유 공간 - 실제 부품 아님)')
    g_zone = group('Clearance_Zones', 'Clearance_Zones (접근·배기·시야 여유 공간, 숨김)', g_ref)
    # BasePlate (Body) 는 구멍·수식의 원본. 실제 부품은 [11b] 의 BasePlate_Front / BasePlate_Rear (출력 조각)

    def zone(name, shape, desc, owners, expect='free', color=(0.2, 0.6, 1.0)):
        z = feature(name, shape, g_zone, color, transp=80, desc=desc, visible=False)
        ZONES.append(dict(obj=z, desc=desc, owners=set(owners), expect=expect))
        return z

    g_ins = group('Inserts', 'M3 열압입 인서트 (단순화: 외경 = 구멍 Ø4.0, 안지름 = 나사 골지름 Ø2.5, 길이 4)', g_fs)

    def insert_obj(name, x_e, y_e, z_e, dirv):
        """출력물 구멍 입구 (x_e, y_e, z_e) 에서 dirv 방향(재료 안쪽)으로 들어간 M3 인서트"""
        sh = Part.makeCylinder(INS['hole_d'] / 2, INS['L'], V(0, 0, 0), dirv).cut(
            Part.makeCylinder(INS['id'] / 2, INS['L'] + 2, dirv * -1, dirv))
        o = feature(name, sh, g_ins, (0.85, 0.65, 0.25), desc=f"M3 열압입 인서트 (길이 {INS['L']:g}, 구멍 Ø{INS['hole_d']:g})")
        set_place(o, x_e, y_e, z_e)
        item(o, 'insert', status='구매품 단순화 (황동 인서트)')
        return o

    def ins_engage(ins, pen):
        """나사가 인서트에 물리는 길이 = min(구멍으로 들어간 길이, 인서트 길이)"""
        return {ins.Name: dict(d=3.0, d0=INS['id'], L=min(pen, INS['L']))}

    # ---- 5. 모터 6개 ----
    L('\n[5] DYNAMIXEL 6개: 눕힘(케이스 측면이 위/아래), 출력축 = ±X 바깥, 측면을 하판 아랫면에 직접 체결')
    SX = {-1: '-(Params.PlateW / 2 + Params.HornOutset - Params.DxlHornFace)',
          1: '(Params.PlateW / 2 + Params.HornOutset - Params.DxlHornFace)'}
    SY = {1: 'Params.MotorPitch', 2: '0', 3: '-Params.MotorPitch'}
    SZ = '-Params.PlateT'
    MZ = '-Params.PlateT - Params.DxlCaseHalfX'
    motors = OrderedDict()
    for side_name, sx in (('L', -1), ('R', 1)):
        for idx in (1, 2, 3):
            tag = f'{side_name}{idx}'
            name = f'Motor_{tag}'
            t = -1 if idx == 3 else 1          # 케이스의 긴 쪽(로컬 -Y)이 하판 중앙 쪽을 향하도록 (뒤 모터만 반대)
            zl, yl = V(sx, 0, 0), V(0, t, 0)
            xl = yl.cross(zl)
            rot = rot_from_axes(xl, yl, zl)
            lk = DOC.addObject('App::Link', name)
            lk.LinkedObject = dxl_root
            lk.Label = name
            lk.Label2 = (f'DYNAMIXEL XM430-W210-T (형상: ROBOTIS 공식 XM/XH-430 STEP) / 출력축 '
                         f'{"-X 왼쪽" if sx < 0 else "+X 오른쪽"} 바깥 / 측면을 하판 아랫면에 직접 체결')
            set_place(lk, SX[sx], SY[idx], MZ, rot)
            g_mot.addObject(lk)
            item(lk, 'motor', status='공식 STEP 형상 (XM/XH-430 idler 모델)')
            # 스테이션 상대 좌표: 원점 = (축 X, 축 Y). 로컬(y,z) -> 상대 (X, Y) = (sx*z, t*y)
            taps = [(sx * z, t * y) for (y, z) in XM430['side_taps_yz']]
            gf = group(f'FS_{name}', f'FS_{name}', g_fs)
            for k, (x, y) in enumerate(taps):
                # 머리 자리 = 하판 윗면 - 카운터보어 깊이, 나사 끝 = 모터 측면 아래 (8 - (9 - 3)) = 2.0
                o = feature(f'M25x8_SHCS_{tag}_{k + 1}',
                            screw_pan(x, y, -MOTOR_CB_H, MOTOR_SCREW_L, -1, M25_SHCS['dk'], M25_SHCS['k'], 2.5),
                            gf, (0.25, 0.25, 0.28),
                            desc=f'ISO 4762 M2.5x{MOTOR_SCREW_L:g} (하판 윗면 카운터보어 -> XM430 측면 탭, 물림 2.0)')
                set_place(o, SX[sx], SY[idx], '0')
                item(o, 'fastener', {lk.Name: dict(d=2.5, d0=2.05, L=MOTOR_ENGAGE_CMP,
                                                   note=f'물림 {MOTOR_ENGAGE:g} 중 입구 모따기 {MOTOR_ENGAGE - MOTOR_ENGAGE_CMP:.3f} 제외')})
                HOLES_MOTOR.append((ex_add(SX[sx], x), ex_add(SY[idx], y), M25_CLEAR_D, f'{name} M2.5 통과'))
            # 커넥터 영역 (공식 STEP 케이블 커버 범위): 위쪽 = 하판에 가려짐, 아래쪽 = 플러그 삽입 공간 15 mm
            zx = sorted([sx * XM430['conn_z'][0], sx * XM430['conn_z'][1]])
            zy = sorted([t * XM430['conn_y'][0], t * XM430['conn_y'][1]])
            mz_rel = -2 * CHX   # 모터 아랫면 (하판 아랫면 기준)
            z_up = zone(f'Zone_MotorConnUp_{tag}', box(zx[0], zx[1], zy[0], zy[1], 0, 9),
                        f'{name} 위쪽 측면 TTL 커넥터 플러그 공간 (하판에 가려짐 - 사용 불가)', [name],
                        expect='blocked-ok', color=(1.0, 0.2, 0.2))
            set_place(z_up, SX[sx], SY[idx], SZ)
            z_dn = zone(f'Zone_MotorConnDown_{tag}', box(zx[0], zx[1], zy[0], zy[1], mz_rel - 15, mz_rel),
                        f'{name} 아래쪽 측면 TTL 커넥터 플러그·케이블 굽힘 공간 15 mm', [name])
            set_place(z_dn, SX[sx], SY[idx], SZ)
            # 나사 공구 접근 공간: 윗판 아래 Ø{TOOL_D}, 윗판 접근 구멍 안·위 Ø{DRIVER_D} (긴 육각 드라이버), Z 120 까지
            WH_ = ev('Params.WallH')
            if TOP_MOTOR_ACCESS:
                tool_sh = [c_ for x, y in taps for c_ in (cyl(TOOL_D, 0, WH_, x, y), cyl(DRIVER_D, WH_, 120, x, y))]
                tool_d = f'윗판 아래 Ø{TOOL_D:g}, 윗판 구멍 Ø{DRIVER_D:g}, Z 120 까지'
            else:
                tool_sh = [cyl(TOOL_D, 0, WH_, x, y) for x, y in taps]
                tool_d = f'Ø{TOOL_D:g}, 하판 위 ~ 윗판 아래 (윗판을 떼고 작업)'
            zt_ = zone(f'Zone_MotorScrewTool_{tag}', Part.makeCompound(tool_sh), f'{name} M2.5 나사 공구 접근 공간 ({tool_d})', [],
                       color=(0.3, 1.0, 0.3))
            set_place(zt_, SX[sx], SY[idx], '0')
            motors[name] = dict(link=lk, sx=sx, t=t, idx=idx, rot=rot, taps=taps, tag=tag)
            L(f"  {name}: 축 중심 ({ev(SX[sx]):.2f}, {ev(SY[idx]):.2f}, {ev(MZ):.2f})  로컬Z(축)->{tuple(round(c) for c in zl)} "
              f"로컬Y->{tuple(round(c) for c in yl)} 로컬X->{tuple(round(c) for c in xl)}  "
              f"나사홀 (X,Y) {[(round(ev(SX[sx]) + x, 2), round(ev(SY[idx]) + y, 2)) for x, y in taps]}")

    # ---- 5b. 좌우 벽 ----
    L('\n[5b] 좌우 벽 (높이 WallH, 두께 WallT, 하판 전체 길이) - 모터 나사홀 안쪽에 배치')
    g_wall = group('Side_Walls', '좌우 벽 (PartDesign Body, 스프레드시트 수식 연결)', g_ch)
    # 벽 고정 나사 Y: 모터 케이스 사이 빈 구간의 가운데 (케이스 Y 범위는 STEP 측정값 CY0, CY1)
    #   앞 끝: 앞 모터 케이스 앞(P + CY1) ~ 하판 앞 / 앞-가운데: 가운데 케이스 앞(CY1) ~ 앞 케이스 뒤(P + CY0)
    #   가운데-뒤: 뒤 케이스 앞(-P - CY0) ~ 가운데 케이스 뒤(CY0) -> -P/2 / 뒤 끝: 대칭 (가운데 모터 t=+1 기준)
    wall_y = [f'(Params.MotorPitch + ({CY1:g}) + Params.PlateL / 2) / 2',
              f'(Params.MotorPitch + ({CY0 + CY1:g})) / 2',
              '-Params.MotorPitch / 2',
              f'-(Params.MotorPitch + ({CY1:g}) + Params.PlateL / 2) / 2']
    # 벽 바깥 리브 브래킷 Y: 벽 바깥에서 모터 나사 공구 공간(나사 축 ± TOOL_D/2) 사이 빈 구간의 가운데
    #   모터 측면 탭은 축에서 near(4)·far(28) 떨어진 두 줄. 앞·가운데 모터는 축 - near/far, 뒤 모터는 축 + near/far
    #   앞 끝: 앞 모터 near 줄 공간 ~ 하판 앞 / 앞-가운데: 앞 모터 far 줄 ~ 가운데 모터 near 줄 / 가운데-뒤: 가운데 far 줄 ~ 뒤 far 줄
    t_near = min(abs(y) for y, _ in XM430['side_taps_yz'])
    t_far = max(abs(y) for y, _ in XM430['side_taps_yz'])
    rr = TOOL_D / 2
    rib_y = [f'(Params.MotorPitch + ({rr - t_near:g}) + Params.PlateL / 2) / 2',
             f'(Params.MotorPitch - ({t_far + t_near:g})) / 2',
             '-Params.MotorPitch / 2']
    rib_band = [(ev(f'Params.MotorPitch') - t_near + rr, ev('Params.PlateL') / 2),
                (rr - t_near, ev('Params.MotorPitch') - t_far - rr),
                (-ev('Params.MotorPitch') + t_far + rr, -t_far - rr)]
    side_walls, wall_bases, buttresses = {}, {}, []
    WALL_TOP = []           # 윗판 고정 나사 자리 (벽 뒤 끝 윗면 인서트 + 위 발 인서트)
    y_end = wall_y[3]       # 벽 뒤 끝 고정 나사 Y (버팀벽을 둘 수 없는 구간)
    WH = ev('Params.WallH')
    B_ = BT
    for k, (b0, b1) in enumerate(rib_band):
        L(f"  버팀벽 {k + 1}: 빈 구간 Y {b0:.2f} ~ {b1:.2f} (폭 {b1 - b0:.2f}), 발 폭 {B_['foot_w']:g} -> 양쪽 여유 {(b1 - b0 - B_['foot_w']) / 2:.2f}")
        assert b1 - b0 - B_['foot_w'] >= 2.0, '버팀벽 발이 모터 나사 공구 공간 사이에 들어가지 않음'
    for side_name, sx in (('L', -1), ('R', 1)):
        if sx < 0:
            x0e, x1e = '-(Params.WallInnerX + Params.WallT)', '-Params.WallInnerX'
        else:
            x0e, x1e = 'Params.WallInnerX', 'Params.WallInnerX + Params.WallT'
        xc_e = f'{sx} * (Params.WallInnerX + Params.WallT / 2)'
        xw_e = f'{sx} * (Params.WallInnerX + Params.WallT)'      # 벽 바깥 면
        wb = DOC.addObject('PartDesign::Body', f'SideWall_{side_name}_Base')
        wb.Label = f'SideWall_{side_name}_Base'
        wb.Label2 = f'{"왼쪽" if sx < 0 else "오른쪽"} 벽 판 {ev("Params.WallT"):g} x {ev("Params.PlateL"):g} x 높이 {WH:g} (버팀벽 합치기 전, 숨김)'
        g_wall.addObject(wb)
        wsk = wb.newObject('Sketcher::SketchObject', f'WallOutline_{side_name}')
        wsk.MapMode = 'Deactivated'
        wsk.Placement = App.Placement(V(0, 0, 0), App.Rotation())
        sketch_rect(wsk, x0e, x1e, '-Params.PlateL / 2', 'Params.PlateL / 2')
        wpad = wb.newObject('PartDesign::Pad', f'WallPad_{side_name}')
        wpad.Profile = wsk
        wpad.Length = WH
        wpad.setExpression('Length', 'Params.WallH')
        wpad.Refine = False
        wsk.ViewObject.Visibility = False
        whs = wb.newObject('Sketcher::SketchObject', f'WallTap_{side_name}')
        whs.MapMode = 'Deactivated'
        whs.Placement = App.Placement(V(0, 0, 0), App.Rotation(XA, 180))
        sketch_holes(whs, [(xc_e, y_end, M3_INS_D, f'SideWall_{side_name} 뒤 끝 아랫면 M3 인서트')], True)
        pocket(wb, f'WallTapPocket_{side_name}', whs, 'length', WALL_TAP_DEPTH)
        wts = wb.newObject('Sketcher::SketchObject', f'WallTopTap_{side_name}')
        wts.MapMode = 'Deactivated'
        wts.Placement = App.Placement(V(0, 0, WH), App.Rotation())
        wts.setExpression('Placement.Base.z', 'Params.WallH')
        sketch_holes(wts, [(xc_e, y_end, M3_INS_D, f'SideWall_{side_name} 뒤 끝 윗면 M3 인서트')], False)
        pocket(wb, f'WallTopTapPocket_{side_name}', wts, 'length', WALL_TAP_DEPTH)
        wb.ViewObject.ShapeColor = (0.62, 0.78, 0.92)
        wall_bases[side_name] = wb

        # 버팀벽 (로컬: 원점 = 벽 바깥 면 X, 버팀벽 가운데 Y, Z 0. u = 바깥 방향 거리)
        def bxu(u0, u1, y0, y1, z0, z1):
            xs = sorted([sx * u0, sx * u1])
            return box(xs[0], xs[1], y0, y1, z0, z1)
        hw, wt2, ft, f_, dp = B_['foot_w'] / 2, B_['web_t'] / 2, B_['foot_t'], B_['fillet'], B_['depth']
        parts = [bxu(-0.5, dp, -wt2, wt2, 0, WH),                      # 웹 (벽 안으로 0.5 겹침)
                 bxu(-0.5, dp, -hw, hw, 0, ft), bxu(-0.5, dp, -hw, hw, WH - ft, WH)]   # 아래 발, 위 발
        x_lo, x_hi = sorted([0.0, sx * dp])
        for sy_ in (-1, 1):
            yy = sorted([sy_ * wt2, sy_ * (wt2 + f_)])
            yc = sy_ * (wt2 + f_)
            for z0_, zc_ in ((ft, ft + f_), (WH - ft - f_, WH - ft - f_)):      # 웹-발 모깎기 (X 방향 띠)
                parts.append(box(x_lo, x_hi, yy[0], yy[1], z0_, z0_ + f_).cut(cylx(2 * f_, x_lo - 1, x_hi + 1, yc, zc_)))
            uu = sorted([0.0, sx * f_])
            parts.append(box(uu[0], uu[1], yy[0], yy[1], ft, WH - ft).cut(       # 웹-벽 모깎기 (Z 방향 띠)
                Part.makeCylinder(f_, WH - 2 * ft + 2, V(sx * f_, yc, ft - 1), ZA)))
        bshape = fuse_all(parts)
        bshape = cut_all(bshape, [cyl(M3_INS_D, -1, B_['hole_depth'], sx * u, 0) for u in B_['screw_u']] +
                         [cyl(M3_INS_D, WH - B_['hole_depth'], WH + 1, sx * u, 0) for u in B_['screw_u']]).removeSplitter()
        assert len(bshape.Solids) == 1 and bshape.isValid()
        bl = []
        gfw = group(f'FS_SideWall_{side_name}', f'FS_SideWall_{side_name} (벽 뒤 끝 1 + 버팀벽 아래 발 6)', g_fs)
        for k, ye in enumerate(rib_y):
            bo = feature(f'Buttress_{side_name}{k + 1}', bshape.copy(), g_wall, (0.62, 0.78, 0.92),
                         desc='벽 버팀벽 (벽과 한 몸으로 출력): 웹 5 x 24 x 80, 아래·위 발 24 x 24 x 8, 모깎기 R3', visible=False)
            set_place(bo, xw_e, ye, '0')
            bl.append(bo)
            buttresses.append(bo)
            for j, u in enumerate(B_['screw_u']):
                fx_e = ex_add(xw_e, sx * u)
                tag = f'{side_name}{k + 1}_{j + 1}'
                # 아래 발: 하판 아랫면 카운터보어에 머리, 아래 발 인서트에 물림
                o = feature(f'M3x12_SHCS_Foot{tag}', screw_pan(0.0, 0.0, WALL_CB_H, WALL_SCREW_L, +1, M3_SHCS['dk'], M3_SHCS['k']),
                            gfw, (0.25, 0.25, 0.28), desc='ISO 4762 M3x12 (하판 아랫면 카운터보어 -> 버팀벽 아래 발 인서트)')
                set_place(o, fx_e, ye, SZ)
                ins = insert_obj(f'Insert_Foot{tag}_B', fx_e, ye, '0', ZA)
                item(o, 'fastener', ins_engage(ins, WALL_SCREW_L - (9 - WALL_CB_H)))
                HOLES_THROUGH.append((fx_e, ye, M3_CLEAR_D, f'Buttress_{side_name}{k + 1} 아래 발 M3 통과'))
                HOLES_WALL_CB.append((fx_e, ye, WALL_CB_D, f'Buttress_{side_name}{k + 1} 아래 발 카운터보어'))
                zt_ = zone(f'Zone_FootScrewTool_{tag}', cyl(TOOL_D, -60, 0),
                           f'Buttress_{side_name}{k + 1} 아래 발 나사 공구 접근 공간 (하판 아래 Ø{TOOL_D:g})', [], color=(0.3, 1.0, 0.3))
                set_place(zt_, fx_e, ye, SZ)
                ins_t = insert_obj(f'Insert_Foot{tag}_T', fx_e, ye, 'Params.WallH', ZA * -1)
                WALL_TOP.append(dict(tag=f'Foot{tag}', x_e=fx_e, y_e=ye, ins=ins_t))
        # 벽 뒤 끝 (아래: 하판 아래에서 / 위: 윗판 위에서)
        o = feature(f'M3x12_SHCS_Wall{side_name}_End', screw_pan(0.0, 0.0, WALL_CB_H, WALL_SCREW_L, +1, M3_SHCS['dk'], M3_SHCS['k']),
                    gfw, (0.25, 0.25, 0.28), desc='ISO 4762 M3x12 (하판 아랫면 카운터보어 -> 벽 뒤 끝 아랫면 인서트)')
        set_place(o, xc_e, y_end, SZ)
        ins = insert_obj(f'Insert_Wall{side_name}_End', xc_e, y_end, '0', ZA)
        item(o, 'fastener', ins_engage(ins, WALL_SCREW_L - (9 - WALL_CB_H)))
        HOLES_THROUGH.append((xc_e, y_end, M3_CLEAR_D, f'SideWall_{side_name} 뒤 끝 M3 통과'))
        HOLES_WALL_CB.append((xc_e, y_end, WALL_CB_D, f'SideWall_{side_name} 뒤 끝 카운터보어'))
        zt_ = zone(f'Zone_WallScrewTool_{side_name}End', cyl(TOOL_D, -60, 0),
                   f'SideWall_{side_name} 뒤 끝 나사 공구 접근 공간 (아래 Ø{TOOL_D:g})', [], color=(0.3, 1.0, 0.3))
        set_place(zt_, xc_e, y_end, SZ)
        ins_t = insert_obj(f'Insert_WallTop{side_name}_End', xc_e, y_end, 'Params.WallH', ZA * -1)
        WALL_TOP.append(dict(tag=f'{side_name}End', x_e=xc_e, y_e=y_end, ins=ins_t))
        # 출력 부품 = 벽 판 + 버팀벽 3 (한 몸)
        wm = DOC.addObject('Part::MultiFuse', f'SideWall_{side_name}')
        wm.Label = f'SideWall_{side_name}'
        wm.Label2 = (f'{"왼쪽" if sx < 0 else "오른쪽"} 벽 {ev("Params.WallT"):g} x {ev("Params.PlateL"):g} x 높이 {WH:g} + 버팀벽 3 '
                     f'(한 몸 출력, PLA)')
        wm.Shapes = [wb] + bl
        wm.Refine = False
        g_wall.addObject(wm)
        wm.ViewObject.ShapeColor = (0.62, 0.78, 0.92)
        item(wm, 'wall', status='설계 (높이·두께 지시서, 위치·버팀벽 설계 제안)')
        side_walls[side_name] = wm
    DOC.recompute()
    for nm_, wm in side_walls.items():
        wb = wall_bases[nm_]
        wb.ViewObject.Visibility = False
        assert len(wm.Shape.Solids) == 1, f'SideWall_{nm_}: 버팀벽이 벽과 한 몸이 되지 않음'
        L(f"  SideWall_{nm_}: 벽 판 {fbb(wb.Shape.BoundBox)}, 버팀벽 포함 {fbb(wm.Shape.BoundBox)} valid={wm.Shape.isValid()}, "
          f"버팀벽 Y {[round(ev(y), 2) for y in rib_y]}, 뒤 끝 나사 Y {ev(y_end):.2f}")

    # ---- 5d. 2020 알루미늄 프로파일 2개 + 클립 ----
    L('\n[5d] 2020 알루미늄 프로파일 x2 (길이 450, 벽 바깥 뒤 모서리, 수직) - 하판 일체형 칼라 + M5 1개')
    g_pf = group('Profiles_2020', '2020 알루미늄 프로파일 x2 (길이 450, 수직)', g_ch)
    PF, CL = PROF, CLIP
    a = PF['a'] / 2
    r1, r2 = a - PF['lip'], a - PF['cav_d']           # 슬롯 립 안쪽, 홈 바닥 (중심에서 거리)

    def profile_shape(length, along='z', w0=0.0):
        """2020 단순화 단면을 최종 방향으로 바로 만든다 (회전 변환 없이). along='z': 단면 XY, 길이 Z w0~w0+L /
        along='x': 단면 YZ, 길이 X w0~w0+L"""
        def P3(u, v, w):
            return V(u, v, w) if along == 'z' else V(w, u, v)
        ax = ZA if along == 'z' else XA

        def prism(pts_uv, w_a, w_b):
            return Part.Face(Part.makePolygon([P3(u, v, w_a) for u, v in pts_uv + [pts_uv[0]]])).extrude(ax * (w_b - w_a))
        neck = [(r1 - 0.01, -PF['slot'] / 2), (a + 1, -PF['slot'] / 2), (a + 1, PF['slot'] / 2), (r1 - 0.01, PF['slot'] / 2)]
        cav = [(r1, -PF['cav_w'] / 2), (r1, PF['cav_w'] / 2), (r2, PF['slot'] / 2), (r2, -PF['slot'] / 2)]
        tools = []
        for ang in (0, 90, 180, 270):
            c_, s_ = round(math.cos(math.radians(ang))), round(math.sin(math.radians(ang)))
            for poly in (neck, cav):
                tools.append(prism([(u * c_ - v * s_, u * s_ + v * c_) for u, v in poly], w0 - 1, w0 + length + 1))
        tools.append(Part.makeCylinder(PF['bore'] / 2, length + 2, P3(0, 0, w0 - 1), ax))
        sh = cut_all(prism([(-a, -a), (a, -a), (a, a), (-a, a)], w0, w0 + length), tools).removeSplitter()
        assert len(sh.Solids) == 1 and sh.isValid() and sh.Placement.isIdentity()
        return sh.Solids[0]
    prof_shape = profile_shape(PF['L'])
    L(f"  프로파일 단순화 단면적 {prof_shape.Volume / PF['L']:.1f} mm² (공식 183), 무게는 공식 {PF['kg_m']} kg/m 사용")
    ai = a + CL['fit']
    P_ = NS()
    rear_tool_front = -P_.MotorPitch + t_near - TOOL_D / 2       # 뒤 모터 near 줄 나사 공구 공간의 뒤쪽 끝 Y
    w_, h_, rf, rs = CL['wall'], CL['h'], CL['fillet_front'], CL['fillet_side']
    ao = ai + w_                                                    # 칼라 바깥 반폭
    keys = [box(CL['key_in'], ai + 0.5, -CL['key_w'] / 2, CL['key_w'] / 2, -0.5, h_),
            box(-ai - 0.5, -CL['key_in'], -CL['key_w'] / 2, CL['key_w'] / 2, -0.5, h_),
            box(-CL['key_w'] / 2, CL['key_w'] / 2, CL['key_in'], ai + 0.5, -0.5, h_),
            box(-CL['key_w'] / 2, CL['key_w'] / 2, -ai - 0.5, -CL['key_in'], -0.5, h_)]
    lead = Part.makeLoft([Part.makePolygon([V(-ai, -ai, h_ - 0.8), V(ai, -ai, h_ - 0.8), V(ai, ai, h_ - 0.8),
                                            V(-ai, ai, h_ - 0.8), V(-ai, -ai, h_ - 0.8)]),
                          Part.makePolygon([V(-ai - 0.8, -ai - 0.8, h_), V(ai + 0.8, -ai - 0.8, h_),
                                            V(ai + 0.8, ai + 0.8, h_), V(-ai - 0.8, ai + 0.8, h_),
                                            V(-ai - 0.8, -ai - 0.8, h_)])], True)
    # 밑동 모깎기 (오목 1/4 원): 칼라 바깥 면에 붙은 띠에서 원기둥을 뺌. 아래로 0.5 는 하판 안으로 겹쳐 한 몸이 되게 함
    fil = [box(-ao, ao, ao - 0.1, ao + rf, -0.5, rf).cut(cylx(2 * rf, -ao - 1, ao + 1, ao + rf, rf))]
    for sg in (-1, 1):
        xs_ = sorted([sg * (ao - 0.1), sg * (ao + rs)])
        fil.append(box(xs_[0], xs_[1], -ao, ao, -0.5, rs).cut(
            Part.makeCylinder(rs, 2 * ao + 2, V(sg * (ao + rs), -ao - 1, rs), YA)))
    ring = box(-ao, ao, -ao, ao, -0.5, h_).cut(box(-ai, ai, -ai, ai, -1, h_ + 1))
    collar_shape = cut_all(fuse_all([ring] + keys + fil), [lead]).removeSplitter()
    assert len(collar_shape.Solids) == 1 and collar_shape.isValid()
    L(f"  칼라 (하판 뒤 조각과 한 몸): 안쪽 {2 * ai:.2f} 정사각 (틈 {CL['fit']}), 벽 {w_} (네 면), 높이 {h_}, 밑동 모깎기 앞 R{rf:g} / "
      f"좌우 R{rs:g} / 뒤 없음. 앞 모깎기 끝 Y {P_.ProfileY + ao + rf:.2f} -> 뒤 모터 나사 공구 공간({rear_tool_front:.2f})까지 "
      f"{rear_tool_front - (P_.ProfileY + ao + rf):.2f} mm")
    assert rear_tool_front - (P_.ProfileY + ao + rf) >= 0.5, '칼라가 뒤 모터 나사 공구 공간에 너무 가까움'
    g_col = group('Profile_Collars', '프로파일 칼라 (하판·윗판 Master 에 합쳐 각 뒤 조각과 한 몸으로 출력, 숨김)', g_ch)
    profiles, collars = {}, {}
    for side_name, sx in (('L', -1), ('R', 1)):
        px_e, py_e = f'{sx} * Params.ProfileX', 'Params.ProfileY'
        pf = feature(f'Profile_{side_name}', prof_shape.copy(), g_pf, (0.78, 0.80, 0.84),
                     desc=f'2020 알루미늄 프로파일 {PF["L"]:g} (단순화 단면, HFS5-2020 급). 아래 끝 M5 탭 (깊이 13 이상) 가공 필요')
        set_place(pf, px_e, py_e, '0')
        item(pf, 'profile', status='구매품 단순화 단면 (2020, 길이 지시서)')
        co_ = feature(f'Profile_Collar_{side_name}', collar_shape.copy(), g_col, (0.70, 0.74, 0.80),
                      desc='프로파일 칼라 (하판 뒤 조각과 한 몸, PLA): 바닥 없음, T홈 키 4개, 높이 25', visible=False)
        set_place(co_, px_e, py_e, '0')
        gfp = group(f'FS_Profile_{side_name}', f'FS_Profile_{side_name} (M5 1개)', g_fs)
        m5 = feature(f'M5x20_SHCS_Profile_{side_name}', screw_pan(0.0, 0.0, 0.0, PROFILE_SCREW_L, +1, M5_SHCS['dk'], M5_SHCS['k'], 5.0),
                     gfp, (0.25, 0.25, 0.28), desc='ISO 4762 M5x20 (하판 아래 -> 프로파일 중심 구멍 M5 탭, 물림 11). 머리 아래 큰 와셔 권장')
        set_place(m5, px_e, py_e, SZ)
        item(m5, 'fastener', {pf.Name: dict(d=5.0, d0=PF['bore'], L=PROFILE_SCREW_L - 9)})
        HOLES_M5.append((px_e, py_e, M5_CLEAR_D, f'Profile_{side_name} M5 통과'))
        zt_ = zone(f'Zone_ProfileM5Tool_{side_name}', cyl(TOOL_D, -M5_SHCS['k'] - 60, -M5_SHCS['k']),
                   f'Profile_{side_name} M5 나사 공구 접근 공간 (하판 아래 Ø{TOOL_D:g} x 60)', [], color=(0.3, 1.0, 0.3))
        set_place(zt_, px_e, py_e, SZ)
        profiles[side_name], collars[side_name] = pf, co_
    DOC.recompute()
    for side_name, sx in (('L', -1), ('R', 1)):
        L(f"  Profile_{side_name}: {fbb(profiles[side_name].Shape.BoundBox)}")
        L(f"  Profile_Collar_{side_name}: {fbb(collars[side_name].Shape.BoundBox)} 부피 {collars[side_name].Shape.Volume:.0f} mm3")

    # ---- 5e. 가로 2020 프로파일 + 코너 브래킷 + RealSense D435 x2 (팀원 브래킷) ----
    L('\n[5e] 가로 2020 프로파일 (세로 프로파일 사이) + 2020 코너 브래킷 2 + RealSense D435 x2 (팀원 브래킷: 가로 프로파일 위, 앞·뒤 35° 아래)')
    XLEN = 2 * (P_.ProfileX - a)
    xbar = feature('Profile_Cross', profile_shape(XLEN, 'x', -XLEN / 2), g_pf, (0.78, 0.80, 0.84),
                   desc=f'가로 2020 알루미늄 프로파일 {XLEN:g} (세로 프로파일 안쪽 면 사이, 윗면 = CrossbarTopZ 가정)')
    set_place(xbar, '0', 'Params.ProfileY', f'Params.CrossbarTopZ - {a:g}')
    item(xbar, 'profile', status='구매품 단순화 단면 (2020, 길이 = 세로 프로파일 사이)')
    CO = CORNER
    corners_ = []
    for side_name, sx in (('L', -1), ('R', 1)):
        def bu(u0, u1, y0, y1, z0, z1):
            xs = sorted([-sx * u0, -sx * u1])       # u = 세로 프로파일 안쪽 면에서 가운데 쪽 거리
            return box(xs[0], xs[1], y0, y1, z0, z1)
        t_, lg = CO['t'], CO['leg']
        gus = []
        for y0 in (-a, a - CO['gusset_t']):
            gus.append(Part.Face(Part.makePolygon([V(-sx * (t_ - 0.3), y0, -t_ + 0.3), V(-sx * lg, y0, -t_ + 0.3),
                                                   V(-sx * (t_ - 0.3), y0, -lg), V(-sx * (t_ - 0.3), y0, -t_ + 0.3)]))
                       .extrude(V(0, CO['gusset_t'], 0)))
        kw2, kh, ke = CO['key_w'] / 2, CO['key_h'], CO['key_end']
        keys = [bu(-kh, 0.3, -kw2, kw2, -lg + ke, -ke),                                  # 세로 다리 바깥 면 -> 세로 프로파일 안쪽 홈
                box(*sorted([-sx * ke, -sx * (lg - ke)]), -kw2, kw2, -0.3, kh)]          # 가로 다리 윗면 -> 가로 프로파일 아랫면 홈
        cs = fuse_all([bu(0, t_, -a, a, -lg, 0), bu(0, lg, -a, a, -t_, 0)] + gus + keys)
        hv_u, hh_u = (t_ + lg) / 2, (t_ + lg) / 2
        cs = cut_all(cs, [cylx(CO['hole_d'], *sorted([-sx * -(kh + 1), -sx * (t_ + 1)]), 0, -hv_u),
                          cyl(CO['hole_d'], -t_ - 1, kh + 1, -sx * hh_u, 0)]).removeSplitter()
        assert len(cs.Solids) == 1
        nm = f'Corner_Bracket_{side_name}'
        co = feature(nm, cs.Solids[0], g_br, (0.55, 0.57, 0.62),
                     desc=f'2020 코너 브래킷 (PLA 출력): 두께 {t_:g}, 다리 {lg:g}, 옆 보강 2 (두께 {CO["gusset_t"]:g}), 홈 키 {CO["key_w"]:g} x {kh:g} - '
                          '세로 프로파일 안쪽 면 + 가로 프로파일 아랫면, M5 버튼머리 + T너트 2개')
        px_in = f'{sx} * (Params.ProfileX - {a:g})'
        set_place(co, px_in, 'Params.ProfileY', f'Params.CrossbarTopZ - {2 * a:g}')
        item(co, 'bracket', status='설계 제안 (PLA 출력 2020 코너 브래킷)')
        corners_.append(co)
        gfc = group(f'FS_{nm}', f'FS_{nm} (M5 버튼머리 2, T너트는 모델 생략)', g_fs)
        s1 = feature(f'M5x10_BHCS_{nm}_V', screw_x(-sx * t_, 0, -hv_u, CO['screw_L'], sx, CO['dk'], CO['k'], 5.0), gfc, (0.25, 0.25, 0.28),
                     desc=f'ISO 7380 M5x{CO["screw_L"]:g} (코너 브래킷 -> 세로 프로파일 안쪽 슬롯 T너트)')
        set_place(s1, px_in, 'Params.ProfileY', f'Params.CrossbarTopZ - {2 * a:g}')
        item(s1, 'fastener')
        s2 = feature(f'M5x10_BHCS_{nm}_H', screw_pan(-sx * hh_u, 0, -t_, CO['screw_L'], +1, CO['dk'], CO['k'], 5.0), gfc, (0.25, 0.25, 0.28),
                     desc=f'ISO 7380 M5x{CO["screw_L"]:g} (코너 브래킷 -> 가로 프로파일 아랫면 슬롯 T너트)')
        set_place(s2, px_in, 'Params.ProfileY', f'Params.CrossbarTopZ - {2 * a:g}')
        item(s2, 'fastener')
    # ---- RealSense D435 x2 + 팀원 브래킷 (2026-10-22): 브래킷 STL -> 솔리드, 카메라는 35° 받침판 위 (판 구멍 축 = 카메라 1/4-20 축) ----
    DC, R_ = D435, RS
    rs_mesh = Mesh.Mesh(RS_STL)
    mb_ = rs_mesh.BoundBox
    assert rs_mesh.isSolid() and not rs_mesh.hasNonManifolds() and rs_mesh.CountFacets == 592, 'RealSense 브래킷 STL 이 분석한 파일과 다름'
    assert abs(rs_mesh.Volume - R_['volume']) < 1.0 and \
        max(abs(p_ - q_) for p_, q_ in zip((mb_.XMin, mb_.XMax, mb_.YMin, mb_.YMax, mb_.ZMin, mb_.ZMax), R_['bbox'])) < 0.01, \
        f'RealSense 브래킷 STL 치수가 분석값과 다름: {rs_mesh.Volume:.1f} mm3, {fbb(mb_)}'
    rs_sh = Part.Shape()
    rs_sh.makeShapeFromMesh(rs_mesh.Topology, 0.01)
    rs_sol = Part.Solid(Part.Shell(rs_sh.Faces)).removeSplitter()
    assert rs_sol.isValid() and len(rs_sol.Solids) == 1 and abs(rs_sol.Volume - R_['volume']) < 1.0, 'RealSense 브래킷 솔리드 변환 실패'
    RS_ROT = App.Rotation(XA, 90)                  # STL Y -> 차체 +Z, STL Z -> 차체 -Y (STL -Z 끝 = 앞)
    rs_ex, rs_ey, rs_ez = 'Params.RsBracketX', 'Params.ProfileY', f'Params.CrossbarTopZ - {R_["seat_y"]:g}'
    g_cam = group('RealSense', 'RealSense D435 x2 + 팀원 브래킷 (가로 프로파일 위 클램프, 카메라 앞·뒤 35° 아래)', g_top)
    rsb = feature('RealSense_Bracket', rs_sol.Solids[0], g_cam, (0.25, 0.50, 0.85),
                  desc=f'팀원 RealSense 브래킷 (PLA, STL 그대로 {len(rs_sol.Faces)}면): 가로 2020 위 끼워맞춤 클램프 + 등판 Ø{R_["clamp_hole"]:g} 1 + '
                       f'{R_["tilt"]:g}° 받침판 2 (Ø{R_["hole_d"]:g} 1/4-20). 출력 파일 ../Assembly/{os.path.basename(RS_3MF)}')
    set_place(rsb, rs_ex, rs_ey, rs_ez, RS_ROT)
    item(rsb, 'bracket', status='팀원 설계 (PLA 출력, STL 그대로)')

    def on_rs(o, pl_local=None):
        """브래킷 STL 좌표의 Placement 를 차체에 (RsBracketX, ProfileY, CrossbarTopZ 수식을 따라감)"""
        pl_local = pl_local or App.Placement()
        off = RS_ROT.multVec(pl_local.Base)
        set_place(o, ex_add(rs_ex, off.x), ex_add(rs_ey, off.y), ex_add(rs_ez, off.z), RS_ROT.multiply(pl_local.Rotation))

    g_frs = group('FS_RealSense', 'FS_RealSense (1/4-20 UNC x 3/8" 소켓 머리 2 = 카메라, M3x10 버튼머리 1 = 클램프, T너트는 모델 생략)', g_fs)
    S_ = RS_SCREW
    cs_ = Part.makeCylinder(S_['clamp_dk'] / 2, S_['clamp_k'], V(0, R_['top_y'], 0), YA).fuse(
        Part.makeCylinder(S_['clamp_d'] / 2, S_['clamp_L'], V(0, R_['top_y'], 0), YA * -1)).removeSplitter()
    rs_clamp = feature('M3x10_BHCS_RealSense', cs_, g_frs, (0.25, 0.25, 0.28),
                       desc=f'ISO 7380 M3x{S_["clamp_L"]:g} 버튼머리 (브래킷 등판 Ø{R_["clamp_hole"]:g} -> 가로 프로파일 윗면 홈 M3 T너트, 가정)')
    on_rs(rs_clamp)
    item(rs_clamp, 'fastener')
    zt_ = zone('Zone_RealSenseClampTool', Part.makeCylinder(KEY_D / 2, 60.0, V(0, R_['top_y'] + S_['clamp_k'], 0), YA),
               f'RealSense 브래킷 클램프 나사 공구 접근 공간 (위 Ø{KEY_D:g} x 60)', [], color=(0.3, 1.0, 0.3))
    on_rs(zt_)
    c35, s35 = math.cos(math.radians(R_['tilt'])), math.sin(math.radians(R_['tilt']))
    hw1 = DC['w'] / 2 + DC['fov_L'] * math.tan(math.radians(DC['fov_h'] / 2))
    hh1 = 3.0 + DC['fov_L'] * math.tan(math.radians(DC['fov_v'] / 2))
    zc_ = DC['h'] / 2
    rect = lambda yy, hw, hh: Part.makePolygon([V(-hw, yy, zc_ - hh), V(hw, yy, zc_ - hh), V(hw, yy, zc_ + hh), V(-hw, yy, zc_ + hh), V(-hw, yy, zc_ - hh)])
    cams, RS_CAM_PL, RS_NAMES = {}, {}, [rsb.Name, rs_clamp.Name]
    for nm, s in (('D435_Front', -1), ('D435_Rear', 1)):         # STL -Z 끝 = 차체 앞
        n_ = V(0, c35, s * s35)                                    # 받침판 바깥면 법선 = 카메라 위
        f_ = V(0, -s35, s * c35)                                   # 판을 따라 바깥 = 렌즈 방향 (수평 아래 35°)
        p_ = V(R_['hole_u'], 0, 0) + n_ * R_['plate_v'] + f_ * R_['hole_w']     # 1/4-20 구멍 축이 판 바깥면과 만나는 점
        pl = App.Placement(p_, rot_from_axes(f_.cross(n_), f_, n_))           # 카메라 좌표: x 오른쪽, y 렌즈, z 위, 원점 = 아랫면 나사 구멍
        RS_CAM_PL[nm] = pl
        co = feature(nm, box(-DC['w'] / 2, DC['w'] / 2, -DC['back'], DC['front'], 0, DC['h']), g_cam, (0.20, 0.20, 0.22),
                     desc=f'Intel RealSense D435 단순화 박스 {DC["w"]:g}x{DC["d"]:g}x{DC["h"]:g} ({CATALOG_G["camera"]:g} g, 사용자). 렌즈 {"앞 +Y" if s < 0 else "뒤 -Y"}, '
                          f'수평 아래 {R_["tilt"]:g}° (팀원 브래킷 받침판). 아랫면 1/4-20 구멍 = 뒷면에서 {DC["back"]:g}')
        on_rs(co, pl)
        item(co, 'camera', status=f'단순화 형상 (외형 공식, 무게 {CATALOG_G["camera"]:g} g 사용자), 위치 = 팀원 브래킷')
        cams[nm] = co
        hz = -(R_['plate_t'] + 0.01)                               # 받침판 아랫면 (머리 자리, 0.01 틈)
        sc_ = Part.makeCylinder(S_['dk'] / 2, S_['k'], V(0, 0, hz - S_['k'])).fuse(
            Part.makeCylinder(S_['d'] / 2, S_['L'], V(0, 0, hz))).removeSplitter()
        eng_ = S_['L'] + hz
        so = feature(f'UNC14x38_SHCS_{nm}', sc_, g_frs, (0.25, 0.25, 0.28),
                     desc=f'1/4-20 UNC x 3/8" 소켓 머리 (받침판 아래 -> D435 아랫면 삼각대 구멍, 물림 {eng_:.2f}. 구멍 깊이 미확인 -> 길면 와셔)')
        on_rs(so, pl)
        item(so, 'fastener', {co.Name: dict(d=S_['d'], d0=None, L=eng_, note='카메라 단순화 박스 (구멍 없음) 안 길이')})
        zt_ = zone(f'Zone_{nm}_ScrewTool', Part.makeCylinder(KEY_D / 2, 60.0, V(0, 0, hz - S_['k']), ZA * -1),
                   f'{nm} 1/4-20 나사 공구 접근 공간 (받침판 아래 Ø{KEY_D:g} x 60, 3/16" 육각 렌치)', [], color=(0.3, 1.0, 0.3))
        on_rs(zt_, pl)
        # 깊이 시야: 앞 유리 면의 렌즈 높이 띠 (가로 = 몸체 폭, 세로 = 렌즈 높이 ±3) 에서 87° x 58° 로 넓어짐 (보수적 근사)
        fov = Part.makeLoft([rect(DC['front'], DC['w'] / 2, 3.0), rect(DC['front'] + DC['fov_L'], hw1, hh1)], True)
        # 앞 카메라: 35° 아래 시야의 맨 아래 가장자리에 윗판 앞 끝·벽 앞 끝 윗부분이 들어옴 (브래킷 각도가 만드는 실제 자기 가림)
        #   -> 시야 검사에서 빼고 [V6] 에 부피·각도를 따로 기록
        z = zone(f'Zone_{nm}_FOV', fov, f'{nm} 깊이 시야 {DC["fov_h"]:g}° x {DC["fov_v"]:g}° ({DC["fov_L"]:g} mm, 수평 아래 {R_["tilt"]:g}°)',
                 [nm] + (list(RS_SELF_VIEW) if s < 0 else []), color=(1.0, 0.85, 0.1))
        on_rs(z, pl)
        RS_NAMES += [co.Name, so.Name]
    DOC.recompute()
    L(f"  Profile_Cross: {fbb(xbar.Shape.BoundBox)} (길이 {XLEN:g})")
    for o in corners_:
        L(f"  {o.Name}: {fbb(o.Shape.BoundBox)}")
    L(f"  RealSense_Bracket (팀원 STL {os.path.basename(RS_STL)} -> 솔리드 {len(rs_sol.Faces)}면, {rs_sol.Volume:.1f} mm3): {fbb(rsb.Shape.BoundBox)}, "
      f"클램프 X {ev(rs_ex):g}")
    for nm, co in cams.items():
        pl_ = co.Placement
        org = pl_.multVec(V(-DC['ir_left'], DC['front'] - DC['zero_to_front'], DC['h'] / 2))
        fw_ = pl_.Rotation.multVec(YA)
        L(f"  {nm}: {fbb(co.Shape.BoundBox)}, 깊이 원점 (왼쪽 IR) ({org.x:.2f}, {org.y:.2f}, {org.z:.2f}), 광축 ({fw_.x:.3f}, {fw_.y:.3f}, {fw_.z:.3f}) "
          f"= 수평 아래 {math.degrees(math.asin(-fw_.z)):.2f}°, 틈: 뒷면 ~ 안쪽 턱 {R_['hole_w'] - R_['lip_in'] - DC['back']:.2f} / 앞면 ~ 바깥 턱 "
          f"{R_['lip_out'] - R_['hole_w'] - DC['front']:.2f} mm")
    # 팀원 브래킷이 실제 형상으로 들어왔으므로 가정 질량 없음 (이전: D435 브래킷 25 g x 2 가정)
    EXTRA_MASS = []

    # 바퀴 (2026-10-21, 사용자 STL): 검사·STEP·질량 = 잰 치수로 만든 단순 솔리드 (트레드·바퀴살 생략, 포락), 겉모양 = 실제 메쉬.
    #   STL 좌표 (축 Y) 그대로 만들고 z 축 +90° 회전 (STL +Y -> 차체 -X, STL X -> 차체 +Y) 해서 허브 혼 쪽 면을 혼 면 + seat_gap 에 둔다
    L('\n[5f] 바퀴 6개 (사용자 STL: 왼쪽 L1~L3 = left_tire, 오른쪽 R1~R3 = right_tire) + 혼 고정 나사 M2')
    W_ = WHEEL
    g_whl = group('Wheels', f'Wheels (사용자 STL 바퀴 Ø{W_["D"]:g} x {W_["W"]:g}, {W_["mass_g"]:g} g: 메쉬 = 겉모양, 솔리드 = 검사·STEP)')
    WHEEL_MESH = {k: Mesh.Mesh(p_) for k, p_ in WHEEL_STL.items()}
    for k, mm_ in WHEEL_MESH.items():
        b_ = mm_.BoundBox
        assert abs(b_.XLength - W_['D']) < 0.01 and abs(b_.YLength - W_['W']) < 0.01 and abs(b_.ZLength - W_['D']) < 0.01, f'바퀴 STL 크기 {b_}'
    rot_w = App.Rotation(ZA, 90)

    def wheel_solid(sd):
        s_ = 1 if sd == 'R' else -1
        ys = lambda a, b: sorted([s_ * a, s_ * b])
        r_in, r_out, hw = W_['ring']
        ring = cyly(2 * r_out, -hw, hw, 0, 0).cut(cyly(2 * r_in, -hw - 1, hw + 1, 0, 0))
        hr, h0, h1 = W_['hub']
        hub = cyly(2 * hr, *ys(h0, h1), 0, 0)
        pd_, pdep = W_['pocket']
        fd_, fdep = W_['far_pocket']
        tools = [cyly(pd_, *ys(h1 - pdep, h1 + 0.01), 0, 0), cyly(W_['bore'], *ys(h0 - 0.01, h1 + 0.01), 0, 0),
                 cyly(fd_, *ys(h0 - 0.01, h0 + fdep), 0, 0)]
        for a_ in (45, 135, 225, 315):
            x_, z_ = W_['pcd'] / 2 * math.cos(math.radians(a_)), W_['pcd'] / 2 * math.sin(math.radians(a_))
            tools += [cyly(W_['hole_d'], *ys(h0 - 0.01, h1 + 0.01), x_, z_), cyly(W_['cb_d'], *ys(h0 - 0.01, W_['seat']), x_, z_)]
        sol = ring.fuse(cut_all(hub, tools)).removeSplitter()
        assert len(sol.Solids) == 1 and sol.isValid(), '바퀴 솔리드 오류'
        return sol.Solids[0]

    def wheel_screws(sd):
        s_ = 1 if sd == 'R' else -1
        out = []
        for a_ in (45, 135, 225, 315):
            x_, z_ = W_['pcd'] / 2 * math.cos(math.radians(a_)), W_['pcd'] / 2 * math.sin(math.radians(a_))
            hd = cyly(W_['dk'], *sorted([s_ * W_['seat'], s_ * (W_['seat'] - W_['k'])]), x_, z_)
            sh_ = cyly(2.0, *sorted([s_ * W_['seat'], s_ * (W_['seat'] + W_['screw_L'])]), x_, z_)
            tl = cyly(W_['tool_d'], *sorted([s_ * (W_['seat'] - W_['k']), s_ * (W_['seat'] - W_['k'] - 50)]), x_, z_)
            out.append((a_, hd.fuse(sh_).removeSplitter(), tl))
        return out

    WSOL = {sd: wheel_solid(sd) for sd in ('L', 'R')}
    L(f"  바퀴 솔리드 (검사·STEP): 부피 {WSOL['R'].Volume:.0f} mm3 (포락), 메쉬 부피 {WHEEL_MESH['R'].Volume:.0f} mm3, 무게 {W_['mass_g']:g} g (사용자 지정), "
      f"허브 혼 쪽 면 = 혼 면 + {W_['seat_gap']:g} (XM430 Ø8 허브 윗면 혼 면 + {HUB_TOP - HORN_FACE:.2f} (모따기 포함) > 바퀴 홈 깊이 {W_['pocket'][1]:g})")
    assert abs(W_['seat_gap'] - (HUB_TOP - HORN_FACE - W_['pocket'][1])) < 1e-6, f'바퀴 seat_gap 재검토 (허브 윗면 {HUB_TOP})'
    L(f"  바퀴 나사 M2x{W_['screw_L']:g} 4개/바퀴 (머리 = 카운터보어 바닥, 허브 벽 {W_['face'] - W_['seat']:g} + 틈 {W_['seat_gap']:g} -> 혼 탭 물림 "
      f"{W_['engage']:.1f}, 탭 끝 (케이스 면) 까지 {2.0 - W_['engage']:.1f} 남음. M2x4 면 물림 {W_['engage'] + 1:.1f} / 남음 {1.0 - W_['engage']:.1f})")
    for name, m in motors.items():
        sx, tag = m['sx'], m['tag']
        sd = 'L' if sx < 0 else 'R'
        wx = f'{sx} * (Params.PlateW / 2 + Params.HornOutset + {W_["center"]:g})'
        wo = feature(f'Wheel_{tag}', WSOL[sd].copy(), g_whl, (0.12, 0.12, 0.12),     # copy: 같은 형상을 공유하면 STEP 에 한 번만 써짐
                     desc=f'바퀴 {tag} 검사·STEP 용 단순 솔리드 (사용자 {os.path.basename(WHEEL_STL[sd])} 치수, 트레드·바퀴살 생략). 겉모양은 Wheel_{tag}_Mesh',
                     visible=False)
        set_place(wo, wx, SY[m['idx']], MZ, rot_w)
        item(wo, 'wheel', status=f'사용자 STL 바퀴 (Ø{W_["D"]:g} x {W_["W"]:g}, {W_["mass_g"]:g} g)')
        mo = DOC.addObject('Mesh::Feature', f'Wheel_{tag}_Mesh')
        mo.Mesh = WHEEL_MESH[sd]
        mo.Label2 = f'바퀴 {tag} 실제 형상 (사용자 {os.path.basename(WHEEL_STL[sd])}, 겉모양 전용)'
        g_whl.addObject(mo)
        set_place(mo, wx, SY[m['idx']], MZ, rot_w)
        mo.ViewObject.ShapeColor = (0.15, 0.15, 0.16)
        gf = group(f'FS_Wheel_{tag}', f'FS_Wheel_{tag}', g_fs)
        for a_, sh_, tl in wheel_screws(sd):
            so = feature(f'M2x{W_["screw_L"]:g}_SHCS_Wheel_{tag}_{a_}', sh_, gf, (0.25, 0.25, 0.28),
                         desc=f'ISO 4762 M2x{W_["screw_L"]:g} (바퀴 허브 카운터보어 -> XM430 혼 M2 탭, 물림 {W_["engage"]:.1f})')
            set_place(so, wx, SY[m['idx']], MZ, rot_w)
            item(so, 'fastener', {m['link'].Name: dict(d=2.0, d0=W_['tap_d'], L=W_['engage'] - W_['tap_chamfer'],
                                                       note=f'물림 {W_["engage"]:.1f} 중 혼 탭 입구 모따기 {W_["tap_chamfer"]:g} 제외')})
            zt = zone(f'Zone_WheelScrewTool_{tag}_{a_}', tl, f'바퀴 {tag} M2 나사 공구 공간 (Ø{W_["tool_d"]:g}, 바퀴 바깥에서)',
                      [wo.Name, so.Name, f'Wheel_{tag}_Mesh'], color=(0.3, 1.0, 0.3))
            set_place(zt, wx, SY[m['idx']], MZ, rot_w)
        m['wheel'] = wo
        ar = fuse_all([Part.makeCylinder(0.8, 50, V(0, 0, 0), V(sx, 0, 0)),
                       Part.makeCone(2.5, 0, 8, V(50 * sx, 0, 0), V(sx, 0, 0))])
        a = feature(f'ShaftDir_{tag}', ar, g_ref, (0.9, 0.05, 0.05), desc='출력축 방향 표시 (실제 부품 아님)')
        set_place(a, SX[sx], SY[m['idx']], MZ)
    DOC.recompute()
    for name, m in motors.items():
        L(f"  Wheel_{m['tag']}: {fbb(m['wheel'].Shape.BoundBox)}")

    g_padd = group('Plate_Integrated', '하판과 한 몸으로 출력하는 형상 (OpenCR 기둥, 배터리 크래들 - BasePlate_Master 에 합침, 숨김)', g_ch)
    PLATE_ADDONS = []       # BasePlate_Master 에 합칠 형상
    STRAP_GROOVES = []      # 하판 윗면 스트랩 홈 (x0, x1, y0, y1 수식)

    # ---- 6. 하단 OpenCR ----
    L('\n[6] 하단 OpenCR 1.0 (단순화 형상: 공식 외형·구멍·두께 + 부품 높이 포락)')
    O = OPENCR

    def make_opencr():
        T = O['T']
        hx, hy = O['L'] / 2, O['W'] / 2
        pcb_s = cut_all(box(-hx, hx, -hy, hy, 0, T), [cyl(O['hole_d'], -1, T + 1, x, y) for x, y in O['holes']])
        top = box(-hx + 0.5, hx - 0.5, -hy + 0.5, hy - 0.5, T, T + O['comp_top'])
        for (x0, x1, y0, y1, h) in O['overhang'].values():
            # 보드 안쪽으로 0.6 겹쳐서 포락 솔리드와 하나로 합침
            ob = box(x0, x1 + 0.6, y0, y1, T, T + h) if x0 < 0 else box(x0 - 0.6, x1, y0, y1, T, T + h)
            top = top.fuse(ob)
        # 구멍 둘레만 비움 (2026-10-21, 실제 보드 STL 기준): 부품면 = 나사 머리·와셔 r 3.6 (보드 위 3.5 까지) + 그 위 드라이버 r 3.0,
        #   뒷면 = 스페이서·하판 일체 기둥 r 3.9
        top = cut_all(top, [c_ for x, y in O['holes'] for c_ in (cyl(2 * O['cut_top_r'], T - 1, T + O['cut_top_h'], x, y),
                                                                  cyl(2 * O['cut_top_r2'], T - 1, T + O['comp_top'] + 1, x, y))]).removeSplitter()
        bot = box(-hx + 0.5, hx - 0.5, -hy + 0.5, hy - 0.5, -O['comp_bot'], 0)
        bot = cut_all(bot, [cyl(2 * O['cut_bot_r'], -O['comp_bot'] - 1, 1, x, y) for x, y in O['holes']]).removeSplitter()
        # 한 솔리드로 합침 (STEP 에서 부품 이름 하나로 유지)
        one = pcb_s.fuse([top, bot]).removeSplitter()
        assert len(one.Solids) == 1, f'OpenCR 형상 솔리드 {len(one.Solids)}개'
        return one.Solids[0]

    # 실제 보드 메쉬 (사용자 OpenCR_REVH.stl): STL X = 75 방향, Y = 105 방향, PCB 윗면 z = 0 (뒷면 -1.65).
    #   로컬 (x = 105 방향, y = 75 방향, PCB 뒷면 z = 0) 로: z 축 -90° 회전 후 보드 중심을 원점으로. 부품 배치로 방향 확인
    #   (DC 잭·전원 스위치 = 로컬 -x 짧은 변, micro USB = +x, DYNAMIXEL 포트 7개 = -y 긴 변 -> 이 스크립트의 OPENCR 정의와 같음)
    OCR_MESH = Mesh.Mesh(OPENCR_STL)
    ob_ = OCR_MESH.BoundBox
    ocx, ocy, pcb_t = (ob_.XMin + ob_.XMax) / 2, ob_.YMax - O['L'] / 2, 1.65
    assert abs(ob_.XLength - O['W']) < 0.01 and abs(ob_.ZMax - 13.9) < 0.01, f'OpenCR STL 크기가 예상과 다름 {ob_}'
    m_ = App.Matrix()
    m_.move(V(-ocx, -ocy, pcb_t))
    m_.rotateZ(math.radians(-90))
    OCR_MESH.transform(m_)
    mb_ = OCR_MESH.BoundBox
    L(f"  실제 보드 메쉬 {os.path.basename(OPENCR_STL)}: 삼각형 {OCR_MESH.CountFacets}, 보드 중심 (STL) ({ocx:.3f}, {ocy:.3f}), "
      f"로컬로 옮긴 범위 {fbb(mb_)} (겉모양만, 열린 조각이 있어 솔리드로 쓰지 않음)")

    def opencr_assembly(name, cx_e, cy_e, cz_e, rot, side):
        """side = 'bottom' (부품면 아래, 하판 아래 매달림) | 'top'"""
        grp = g_bot if side == 'bottom' else g_top
        ob = feature(name, make_opencr(), grp, (0.10, 0.55, 0.25),
                     desc=f'OpenCR 1.0 포락 형상 (검사·STEP 용): 105x75x1.7, Ø4 구멍 96x66 (공식), 부품 높이 {O["comp_top"]:g} / 뒷면 '
                          f'{O["comp_bot"]:g} (실제 보드 STL 을 덮음). 겉모양은 {name}_Mesh', visible=False)
        set_place(ob, cx_e, cy_e, cz_e, rot)
        mo = DOC.addObject('Mesh::Feature', f'{name}_Mesh')
        mo.Mesh = OCR_MESH
        mo.Label2 = f'OpenCR 1.0 실제 형상 (사용자 {os.path.basename(OPENCR_STL)}, 겉모양 전용 - 검사는 {name} 포락)'
        grp.addObject(mo)
        set_place(mo, cx_e, cy_e, cz_e, rot)
        mo.ViewObject.ShapeColor = (0.10, 0.45, 0.22)
        item(ob, 'board', status='단순화 형상 (외형·구멍 공식, 부품 포락 근사)')
        for zn, (x0, x1, y0, y1, z0, z1) in O['zones'].items():
            z = zone(f'Zone_{name}_{zn}', box(x0, x1, y0, y1, z0, z1), f'{name} {zn} 커넥터 접근 공간 (설계 여유)', [name])
            set_place(z, cx_e, cy_e, cz_e, rot)
        gf = group(f'FS_{name}', f'FS_{name}', g_fs)
        holes_w = [(round(rot.multVec(V(x, y, 0)).x, 6), round(rot.multVec(V(x, y, 0)).y, 6)) for x, y in O['holes']]
        for k, (x, y) in enumerate(holes_w):
            if side == 'bottom':
                so = standoff_mf(x, y, 0.0, -1)
                sc = screw_pan(x, y, -STANDOFF_L - O['T'], 8.0, +1)
                HOLES_BOT_TAP.append((ex_add(cx_e, x), ex_add(cy_e, y), M3_INS_D, f'{name} 스페이서 M3 인서트'))
                ins = insert_obj(f'Insert_{name}_{k + 1}', ex_add(cx_e, x), ex_add(cy_e, y), SZ, ZA)
                s1 = feature(f'Standoff_M3_{name}_{k + 1}', so, gf, (0.80, 0.70, 0.30),
                             desc=f'M3 수-암 육각 스페이서 {STANDOFF_L:g}+{STANDOFF_STUD:g} (설계 제안)')
                set_place(s1, cx_e, cy_e, SZ)
                item(s1, 'fastener', ins_engage(ins, STANDOFF_STUD))
                s2 = feature(f'PH_M3x8_{name}_{k + 1}', sc, gf, (0.75, 0.75, 0.78),
                             desc='PH M3x8 (ISO 7045) 지시서 지정 나사 - 보드 -> 스페이서 암나사')
                set_place(s2, cx_e, cy_e, SZ)
                item(s2, 'fastener', {s1.Name: dict(d=3.0, d0=M3_TAP_D, L=8.0 - O['T'])})
            else:
                # 하판과 한 몸인 출력 기둥 위 인서트 -> PH M3x8 (보드 1.7 + 기둥 안 6.3, 인서트 물림 4)
                sc = screw_pan(x, y, STANDOFF_L + O['T'], 8.0, -1)
                ins = insert_obj(f'Insert_{name}_{k + 1}', ex_add(cx_e, x), ex_add(cy_e, y), f'{STANDOFF_L:g}', ZA * -1)
                s2 = feature(f'PH_M3x8_{name}_{k + 1}', sc, gf, (0.75, 0.75, 0.78),
                             desc='PH M3x8 (ISO 7045) - 보드 -> 하판 일체 기둥 위 M3 인서트')
                set_place(s2, cx_e, cy_e, '0')
                item(s2, 'fastener', ins_engage(ins, 8.0 - O['T']))
        if side == 'top':
            bsh = fuse_all([cyl(OCR_BOSS['d'], -0.5, STANDOFF_L, x, y) for x, y in holes_w])
            bsh = cut_all(bsh, [cyl(M3_INS_D, STANDOFF_L - OCR_BOSS['hole_depth'], STANDOFF_L + 1, x, y) for x, y in holes_w])
            bo = feature(f'{name}_Bosses', bsh, g_padd, (0.80, 0.82, 0.86),
                         desc=f'{name} 기둥 4개 (하판과 한 몸, Ø{OCR_BOSS["d"]:g} x {STANDOFF_L:g}, 위 M3 인서트)', visible=False)
            set_place(bo, cx_e, cy_e, '0')
            PLATE_ADDONS.append(bo)
        return ob

    ocr_bot = opencr_assembly('OpenCR_Bottom', 'Params.OcrBotX', 'Params.OcrBotY', f'-Params.PlateT - {STANDOFF_L:g}',
                              App.Rotation(YA, 180), 'bottom')
    L(f"  OpenCR_Bottom: {fbb(ocr_bot.Shape.BoundBox)} (부품면 아래, DXL 커넥터 변 = 뒤(-Y), 전원 변 = 오른쪽(+X), USB = 왼쪽)")

    # ---- 7. TFmini Plus ----
    L('\n[7] TFmini Plus (단순화 형상: 공식 외형 35x18.5x21, 뒷면 M2 탭 2개 28x11.5)')
    TF = TFMINI
    LX, LYe = 'Params.LidarX', 'Params.PlateL / 2 - Params.LidarRecess'
    tf_top = -3.0                                    # 센서 윗면 = 하판 아랫면 - 3 (브래킷 플랜지 두께)
    tf_zc = tf_top - TF['H'] / 2                     # 렌즈면 중심 높이 (하판 아랫면 기준)
    tf_holes = [(-TF['hole_dx'] / 2, tf_zc + TF['hole_dz'] / 2), (TF['hole_dx'] / 2, tf_zc - TF['hole_dz'] / 2)]
    tf = box(-TF['W'] / 2, TF['W'] / 2, -TF['D'], 0, tf_top - TF['H'], tf_top)
    tf = cut_all(tf, [cyly(M2_TAP_D, -TF['D'] - 1, -TF['D'] + TF['hole_depth'], x, z) for x, z in tf_holes] +
                 [box(-TF['W'] / 2 + 2, -1, -0.3, 0.1, tf_top - TF['H'] + 2, tf_top - 2),
                  box(1, TF['W'] / 2 - 2, -0.3, 0.1, tf_top - TF['H'] + 2, tf_top - 2)])
    tfo = feature('TFmini_Front', tf, g_bot, (0.10, 0.20, 0.45),
                  desc='TFmini Plus 단순화 형상 (외형·M2 탭 공식). 렌즈 창은 앞면 좌우 반쪽(치수 미기재 -> 표시용 0.3 홈)')
    set_place(tfo, LX, LYe, SZ)
    item(tfo, 'sensor', status='단순화 형상 (외형·체결 홀 공식)')
    br = fuse_all([box(-20, 20, -TF['D'] - 3, -TF['D'], tf_top - TF['H'], 0),
                   box(-20, 20, -TF['D'] - 25, -TF['D'], -3, 0)])
    br_m3 = [(-12.0, -TF['D'] - 14.5), (12.0, -TF['D'] - 14.5)]
    br = cut_all(br, [cyl(M3_CLEAR_D, -4, 1, x, y) for x, y in br_m3] +
                 [cyly(M2_CLEAR_D, -TF['D'] - 4, -TF['D'] + 1, x, z) for x, z in tf_holes])
    bro = feature('Lidar_Bracket', br, g_br, (0.95, 0.55, 0.15),
                  desc='TFmini Plus 브래킷 - 시제품용 제안 형상 (Γ형, t3, 하판에 M3 2개 / 센서 뒷면 M2 2개)')
    set_place(bro, LX, LYe, SZ)
    item(bro, 'bracket', status='설계 제안 (시제품용)')
    gf = group('FS_TFmini', 'FS_TFmini', g_fs)
    for k, (x, y) in enumerate(br_m3):
        o = feature(f'PH_M3x8_Lidar_{k + 1}', screw_pan(x, y, -3.0, 8.0, +1), gf, (0.75, 0.75, 0.78),
                    desc='M3x8 냄비머리 (브래킷 -> 하판 아랫면 탭)')
        set_place(o, LX, LYe, SZ)
        ins = insert_obj(f'Insert_Lidar_{k + 1}', ex_add(LX, x), ex_add(LYe, y), SZ, ZA)
        item(o, 'fastener', ins_engage(ins, 5.0))
        HOLES_BOT_TAP.append((ex_add(LX, x), ex_add(LYe, y), M3_INS_D, 'Lidar_Bracket M3 인서트'))
    for k, (x, z) in enumerate(tf_holes):
        o = feature(f'PH_M2x6_Lidar_{k + 1}', screw_pan_y(x, -TF['D'] - 3, z, 6.0, M2_PAN['dk'], M2_PAN['k'], 2.0),
                    gf, (0.75, 0.75, 0.78), desc='M2x6 냄비머리 (브래킷 -> 센서 뒷면 M2 탭, 물림 3 / 탭 깊이 4)')
        set_place(o, LX, LYe, SZ)
        item(o, 'fastener', {tfo.Name: dict(d=2.0, d0=M2_TAP_D, L=3.0)})
    # 시야 (FOV 3.6°, 이론 발산각 6°) - 렌즈면 전체 높이에서 시작하는 원뿔대 1.5 m
    r0 = TF['H'] / 2
    fovs = {}
    for nm, ang in (('FOV36', TF['fov']), ('DIV60', TF['div'])):
        cone = Part.makeCone(r0, r0 + 1500 * math.tan(math.radians(ang / 2)), 1500, V(0, 0, tf_zc), YA)
        z = zone(f'Zone_TFmini_{nm}', cone, f'TFmini Plus 시야 원뿔 (전각 {ang}°, 1.5 m)', ['TFmini_Front'],
                 color=(1.0, 0.85, 0.1))
        set_place(z, LX, LYe, SZ)
        fovs[nm] = (z, ang)
    disp = feature('TFmini_FOV_Display', Part.makeCone(r0, r0 + 150 * math.tan(math.radians(TF['fov'] / 2)), 150,
                                                       V(0, 0, tf_zc), YA), g_ref, (1.0, 0.85, 0.1), transp=60,
                   desc='TFmini 시야 표시 (150 mm, 전각 3.6°)')
    set_place(disp, LX, LYe, SZ)
    zg = zone('Zone_TFmini_Cable', box(-4, 4, -TF['D'] + TF['gland_from_back'] - 3, -TF['D'] + TF['gland_from_back'] + 3,
                                       tf_top - TF['H'] - 12, tf_top - TF['H']),
              'TFmini 케이블 출구(아랫면, 뒷면에서 2.7) 굽힘 공간 12 mm', ['TFmini_Front'])
    set_place(zg, LX, LYe, SZ)
    L(f"  TFmini_Front: {fbb(tfo.Shape.BoundBox)}  렌즈면 Y={ev(LYe):.2f}, 렌즈 중심 Z={ev(SZ) + tf_zc:.2f}")

    # ---- 8. 상단: Jetson ----
    L('\n[8] Jetson Orin Nano 개발자 키트 (STEP 링크, 하부 프레임째 + 코너 클램프 4개)')
    JX, JY = 'Params.JetX', 'Params.JetRearY'
    jet = DOC.addObject('App::Link', 'Jetson_Top')
    jet.LinkedObject = jet_root
    jet.Label = 'Jetson_Top'
    jet.Label2 = 'Jetson Orin Nano 개발자 키트 STEP (원본 형상). I/O 변 = 뒤(-Y), 방열 배기 = 좌우(±X)'
    set_place(jet, ex_add(JX, -jcx), ex_add(JY, -jfy0), f'{-jfz0:g}')
    g_top.addObject(jet)
    item(jet, 'jetson', status='STEP 원본 형상 (개발자 키트)')
    # 클램프: 코너 (상대 좌표, 원점 = (JetX, JetRearY, 0))
    corners = {'RL': (jfx0 - jcx, 0.0, -1, -1), 'RR': (jfx1 - jcx, 0.0, 1, -1),
               'FL': (jfx0 - jcx, jfy1 - jfy0, -1, 1), 'FR': (jfx1 - jcx, jfy1 - jfy0, 1, 1)}
    J = JCLAMP
    jw = lambda lx: lx - jcx                    # 로컬 X -> 상대 X
    jy = lambda ly: ly - jfy0                   # 로컬 Y -> 상대 Y
    jz = lambda lz: lz - jfz0
    io_x0, io_x1 = jw(IO.x0) - 1, jw(IO.x1) + 1      # I/O 플러그 접근 공간 (커넥터 폭 + 1)
    # 뒤쪽 클램프의 X 방향 팔은 I/O 접근 공간에서 0.5 mm 떨어지도록 자동 단축
    arm_x = {'RL': min(J['arm'], io_x0 - 0.5 - jw(jfx0)), 'RR': min(J['arm'], jw(jfx1) - io_x1 - 0.5)}
    L(f"  뒤쪽 클램프 X 방향 팔 길이 (I/O 회피): RL {arm_x['RL']:.2f}, RR {arm_x['RR']:.2f} mm")
    assert min(arm_x.values()) > 1.0, 'I/O 커넥터가 프레임 모서리에 너무 가까움'
    gfj = group('FS_Jetson', 'FS_Jetson', g_fs)
    for cn, (cx0, cy0, ox, oy) in corners.items():
        c_, w_ = J['clear'], J['wall']
        zt = JFH + J['lip_gap'] + J['lip_t']
        zl0 = JFH + J['lip_gap']
        aX = arm_x.get(cn, J['arm'])
        aY = J['arm']
        def bx(u0, u1, v0, v1, z0, z1):
            # 코너 기준 (u = 바깥 X 방향, v = 바깥 Y 방향) 범위를 상대 좌표 상자로 (거울 변환 없이 직접 생성)
            xs = sorted([cx0 + ox * u0, cx0 + ox * u1])
            ys = sorted([cy0 + oy * v0, cy0 + oy * v1])
            return box(xs[0], xs[1], ys[0], ys[1], z0, z1)
        parts = [bx(c_, c_ + w_, -aY, c_ + w_, 0, zt),             # 벽 A (프레임 X 면 바깥, Y 방향)
                 bx(-aX, c_ + w_, c_, c_ + w_, 0, zt),             # 벽 B (프레임 Y 면 바깥, X 방향)
                 bx(-J['lip'], c_, -aY, c_, zl0, zt),              # 립 A
                 bx(-aX, c_, -J['lip'], c_, zl0, zt),              # 립 B
                 bx(c_ + w_, c_ + w_ + J['tab'], c_ + w_ - J['tab_w'], c_ + w_, 0, J['tab_h'])]   # 나사 탭 (X 바깥)
        hole_uv = (c_ + w_ + J['tab'] / 2, c_ + w_ - J['tab_w'] / 2)
        hx_, hy_ = cx0 + ox * hole_uv[0], cy0 + oy * hole_uv[1]
        shp = fuse_all(parts).cut(cyl(M3_CLEAR_D, -1, J['tab_h'] + 1, hx_, hy_))
        o = feature(f'Jetson_Clamp_{cn}', shp, g_br, (0.95, 0.55, 0.15),
                    desc='Jetson 하부 프레임 코너 클램프 (설계 제안): 벽으로 위치 고정 + 립이 테두리 윗면을 0.2 틈으로 눌러 들림 방지')
        set_place(o, JX, JY, '0')
        item(o, 'bracket', status='설계 제안')
        s = feature(f'PH_M3x8_JetClamp_{cn}', screw_pan(hx_, hy_, J['tab_h'], 8.0, -1), gfj, (0.75, 0.75, 0.78),
                    desc='M3x8 냄비머리 (클램프 -> 하판 윗면 탭)')
        set_place(s, JX, JY, '0')
        ins = insert_obj(f'Insert_JetClamp_{cn}', ex_add(JX, hx_), ex_add(JY, hy_), '0', ZA * -1)
        item(s, 'fastener', ins_engage(ins, 8.0 - J['tab_h']))
        HOLES_TOP_TAP.append((ex_add(JX, hx_), ex_add(JY, hy_), M3_INS_D, f'Jetson_Clamp_{cn} M3 인서트'))
    # Jetson 여유 공간 (월드 좌표 기준 상대)
    z = zone('Zone_Jetson_IO', box(io_x0, io_x1, jy(IO.y0) - 35, jy(IO.y0), 0, jz(IO.z1) + 1),
             'Jetson 뒤쪽 I/O(DC 잭·DP·USB·RJ45 등, STEP 에서 추출) 플러그 접근 공간 35 mm', ['Jetson_Top'])
    set_place(z, JX, JY, '0')
    for sgn, nm in ((-1, 'L'), (1, 'R')):
        xa = jw(jfx0) if sgn < 0 else jw(jfx1)
        z = zone(f'Zone_Jetson_Exhaust_{nm}', box(min(xa, xa + 20 * sgn), max(xa, xa + 20 * sgn), jy(sink.YMin), jy(sink.YMax),
                                                   jz(1.6), jz(sink.ZMax)),
                 f'Jetson 방열판 배기 공간 ({"왼쪽" if sgn < 0 else "오른쪽"} 20 mm, 가정)', ['Jetson_Top'], color=(1.0, 0.5, 0.3))
        set_place(z, JX, JY, '0')
    z = zone('Zone_Jetson_FanTop', box(jw(sink.XMin), jw(sink.XMax), jy(sink.YMin), jy(sink.YMax), jz(job.ZMax), jz(job.ZMax) + 20),
             'Jetson 팬 흡기 공간 (위 20 mm, 가정)', ['Jetson_Top'], color=(1.0, 0.5, 0.3))
    set_place(z, JX, JY, '0')

    # ---- 9. 상단 OpenCR ----
    L('\n[9] 상단 OpenCR 1.0')
    ocr_top = opencr_assembly('OpenCR_Top', 'Params.OcrTopX', 'Params.OcrTopY', f'{STANDOFF_L:g}', App.Rotation(ZA, 180), 'top')
    L(f"  OpenCR_Top: {fbb(ocr_top.Shape.BoundBox)} (부품면 위, DXL 커넥터 변 = 앞(+Y), 전원 변 = 오른쪽(+X))")

    # ---- 10. 배터리 2개 + 하판 일체 크래들 + 스트랩 ----
    L('\n[10] Li-Po LB-012 x2 (단순화 박스 88x35x26, 공식) + 하판과 한 몸인 크래들 (나사 없음) + 벨크로 스트랩 (하판 윗면 홈)')
    B, Cr = BATTERY, CRADLE
    hl, hw = B['L'] / 2, B['W'] / 2
    ix0, ix1 = -hl - Cr['clear'], hl + Cr['clear']          # 안쪽 길이 (−X 끝 = 스토퍼 벽, +X 끝 = 케이블 쪽 개방)
    iy = hw + Cr['clear']
    oy = iy + Cr['wall']
    bz0 = Cr['base']                                         # 0: 배터리가 하판 윗면에 바로 놓임
    gd = Cr['groove_d']
    gy = oy + Cr['strap_t'] + 0.5                            # 스트랩 홈 끝 (벽 바깥으로 스트랩 두께 + 0.5)
    for bi in (1, 2):
        BX, BY = f'Params.Bat{bi}X', f'Params.Bat{bi}Y'
        bat = feature(f'Battery_{bi}', box(-hl, hl, -hw, hw, bz0, bz0 + B['H']), g_top, (0.15, 0.35, 0.80),
                      desc='LB-012 11.1V 1800mAh 단순화 박스 (외형 88x35x26 공식). 케이블 출구 = +X 끝면 가정(미확인)')
        set_place(bat, BX, BY, '0')
        item(bat, 'battery', status='단순화 형상 (외형 공식, 케이블 위치 미확인)')
        # 크래들 벽 (하판 안으로 0.5 겹쳐 한 몸, 스트랩 홈 자리는 겹침을 빼서 홈이 막히지 않게)
        walls = [box(ix0 - Cr['wall'], ix1, iy, oy, -0.5, bz0 + Cr['wall_h']),
                 box(ix0 - Cr['wall'], ix1, -oy, -iy, -0.5, bz0 + Cr['wall_h']),
                 box(ix0 - Cr['wall'], ix0, -oy, oy, -0.5, bz0 + Cr['wall_h'])]
        grooves = [box(sxp * Cr['strap_x'] - Cr['groove_w'] / 2, sxp * Cr['strap_x'] + Cr['groove_w'] / 2, -gy, gy, -gd - 0.1, 0)
                   for sxp in (-1, 1)]
        # 주먹장 자리 (이음선 띠 안) 의 크래들 벽은 끊음 - 앞 조각 주먹장이 위에서 끼워질 수 있게
        bx_, by_, sy0 = ev(BX), ev(BY), ev('Params.SplitY')
        tw_ = SPLIT['head'] / 2 + SPLIT['c'] + CRADLE_TAB_CLEAR
        tab_cut = [box(tx - tw_ - bx_, tx + tw_ - bx_, sy0 - SPLIT['depth'] - CRADLE_TAB_CLEAR - by_, sy0 + CRADLE_TAB_CLEAR - by_,
                       -1.0, bz0 + Cr['wall_h'] + 1.0) for tx in SPLIT['tabs_x']]
        cr0 = cut_all(fuse_all(walls), grooves)
        cr = cut_all(cr0, tab_cut).removeSplitter()
        cut_v = cr0.Volume - cr.Volume
        if cut_v > 1e-6:
            L(f"  Battery_Cradle_{bi}: 주먹장 자리 벽 끊음 (폭 {2 * tw_:g}, 부피 {cut_v:.0f} mm3), 솔리드 {len(cr.Solids)}개 (하판과 합쳐 한 몸)")
        cro = feature(f'Battery_Cradle_{bi}', cr, g_padd, (0.80, 0.82, 0.86),
                      desc='배터리 크래들 벽 (하판과 한 몸): 옆벽 2 + 스토퍼 벽, 높이 13, +X 끝 열림 (주먹장 자리는 끊음)', visible=False)
        set_place(cro, BX, BY, '0')
        PLATE_ADDONS.append(cro)
        for sxp in (-1, 1):
            STRAP_GROOVES.append((ex_add(BX, sxp * Cr['strap_x'] - Cr['groove_w'] / 2), ex_add(BX, sxp * Cr['strap_x'] + Cr['groove_w'] / 2),
                                  ex_add(BY, -gy), ex_add(BY, gy), f'Battery_{bi} 스트랩 홈'))
        for k, sxp in enumerate((-1, 1)):
            st, so = Cr['strap_t'], oy + 0.05
            zb = -gd + 0.15                                   # 스트랩 아랫면 (홈 바닥 위 0.15)
            outer = box(sxp * Cr['strap_x'] - Cr['strap_w'] / 2, sxp * Cr['strap_x'] + Cr['strap_w'] / 2,
                        -(so + st), so + st, zb, bz0 + B['H'] + 0.05 + st)
            inner = box(sxp * Cr['strap_x'] - Cr['strap_w'] / 2 - 1, sxp * Cr['strap_x'] + Cr['strap_w'] / 2 + 1,
                        -so, so, zb + st, bz0 + B['H'] + 0.05)
            so_ = feature(f'Battery_Strap_{bi}{"ab"[k]}', outer.cut(inner), g_br, (0.15, 0.15, 0.15),
                          desc='벨크로 스트랩 15x1.2 (단순화) - 하판 윗면 홈으로 배터리·크래들 벽 아래를 지나 배터리를 감쌈')
            set_place(so_, BX, BY, '0')
            item(so_, 'bracket', status='구매품 단순화')
        z = zone(f'Zone_Battery_{bi}_Cable', box(hl, hl + 30, -12, 12, bz0, bz0 + B['H']),
                 f'Battery_{bi} 케이블·커넥터 공간 (+X 끝 30 mm, 위치 미확인 가정)', [f'Battery_{bi}'])
        set_place(z, BX, BY, '0')

    # ---- 11. 하판 구멍 / 케이블 통과 장공 ----
    L('\n[11] 하판 구멍 (스케치 구속 = 스프레드시트 수식)')
    sk1 = plate_sketch(body, 'Holes_Through_M3', '0', False)
    sketch_holes(sk1, HOLES_THROUGH, False)
    pocket(body, 'Pocket_Through_M3', sk1, 'through')
    sk5 = plate_sketch(body, 'Holes_Motor_M25', '0', False)
    sketch_holes(sk5, HOLES_MOTOR, False)
    pocket(body, 'Pocket_Motor_M25', sk5, 'through')
    sk6 = plate_sketch(body, 'CBore_Motor_Top', '0', False)
    sketch_holes(sk6, [(x, y, MOTOR_CB_D, u) for x, y, _, u in HOLES_MOTOR], False)
    pocket(body, 'Pocket_CBore_Motor', sk6, 'length', MOTOR_CB_H)
    sk7 = plate_sketch(body, 'CBore_Wall_Bottom', '-Params.PlateT', True)
    sketch_holes(sk7, HOLES_WALL_CB, True)
    pocket(body, 'Pocket_CBore_Wall', sk7, 'length', WALL_CB_H)
    sk8 = plate_sketch(body, 'Holes_Through_M5', '0', False)
    sketch_holes(sk8, HOLES_M5, False)
    pocket(body, 'Pocket_Through_M5', sk8, 'through')
    sk9 = plate_sketch(body, 'Strap_Grooves_Top', '0', False)
    for (x0e, x1e, y0e, y1e, _) in STRAP_GROOVES:
        sketch_rect(sk9, x0e, x1e, y0e, y1e)
    pocket(body, 'Pocket_Strap_Grooves', sk9, 'length', CRADLE['groove_d'])
    sk2 = plate_sketch(body, 'Holes_TopTap_M3', '0', False)
    sketch_holes(sk2, HOLES_TOP_TAP, False)
    pocket(body, 'Pocket_TopTap_M3', sk2, 'length', TAP_DEPTH)
    sk3 = plate_sketch(body, 'Holes_BottomTap_M3', '-Params.PlateT', True)
    sketch_holes(sk3, HOLES_BOT_TAP, True)
    pocket(body, 'Pocket_BottomTap_M3', sk3, 'length', TAP_DEPTH)
    sk4 = plate_sketch(body, 'Cable_Slots', '0', False)
    for (cx_, cy_, ln, wd, _) in SLOTS:
        sketch_slot(sk4, cx_, cy_, ln, wd)
    pocket(body, 'Pocket_Cable_Slots', sk4, 'through')
    DOC.recompute()
    for s_ in (sk, sk1, sk2, sk3, sk4, sk5, sk6, sk7, sk8, sk9):
        L(f"  {s_.Name}: 형상 {len(s_.Geometry)}, 구속 {len(s_.Constraints)}, 완전구속={getattr(s_, 'FullyConstrained', 'n/a')}, 상태 {s_.State}")
    L(f"  통과 M3 {len(HOLES_THROUGH)}개(벽), 모터 M2.5 {len(HOLES_MOTOR)}개(+윗면 카운터보어), 윗면 탭 {len(HOLES_TOP_TAP)}개, "
      f"아랫면 탭 {len(HOLES_BOT_TAP)}개, 장공 {len(SLOTS)}개, 프로파일 M5 통과 {len(HOLES_M5)}개")

    # ---- 11b. 하판 앞·뒤 2조각 분할 (PLA 출력, 베드 256 x 256 x 256) ----
    L(f'\n[11b] 하판 분할: 이음선 Y = SplitY, 앞 조각 -> 뒤 조각 주먹장 {len(SPLIT["tabs_x"])}개 (X {SPLIT["tabs_x"]}), 출력 틈 {SPLIT["c"]:g} (250 x 270 은 256 베드에 어떤 각도로도 안 들어감)')
    SP = SPLIT

    def seam_face(grow):
        """로컬 (이음선 y = 0) 앞 조각 영역 = y >= 0 반평면 + 뒤로 나온 주먹장. grow = 바깥 오프셋 (뒤 조각 쪽 틈)"""
        pts = [V(-1000, 1000, 0), V(-1000, 0, 0)]
        for tx in sorted(SP['tabs_x']):
            pts += [V(tx - SP['neck'] / 2, 0, 0), V(tx - SP['head'] / 2, -SP['depth'], 0),
                    V(tx + SP['head'] / 2, -SP['depth'], 0), V(tx + SP['neck'] / 2, 0, 0)]
        pts += [V(1000, 0, 0), V(1000, 1000, 0), V(-1000, 1000, 0)]
        f = Part.Face(Part.makePolygon(pts))
        if grow > 0:
            f = f.Faces[0].makeOffset2D(grow, join=2)
        return f.Faces[0]
    fF, fC = seam_face(0.0), seam_face(SP['c'])
    g_split = group('Plate_Split_Tools', '하판 분할 도구 (숨김, Placement.y = Params.SplitY)', g_ref)
    tF = feature('SplitTool_Front', Part.Face(fF.OuterWire).extrude(V(0, 0, 200)), g_split, (0.9, 0.9, 0.2), transp=80,
                 desc='앞 조각 영역 (주먹장 포함)', visible=False)
    tC = feature('SplitTool_Clear', Part.Face(fC.OuterWire).extrude(V(0, 0, 200)), g_split, (0.9, 0.5, 0.2), transp=80,
                 desc='앞 조각 영역 + 출력 틈 (뒤 조각에서 빼는 도구)', visible=False)
    for t_ in (tF, tC):
        set_place(t_, '0', 'Params.SplitY', '-100')
    master = DOC.addObject('Part::MultiFuse', 'BasePlate_Master')
    master.Label, master.Label2 = 'BasePlate_Master', '하판 원본 + 프로파일 칼라 2 + 배터리 크래들 2 + OpenCR 기둥 (분할 전, 숨김)'
    master.Shapes = [body, collars['L'], collars['R']] + PLATE_ADDONS
    master.Refine = False
    g_ch.addObject(master)
    pf = DOC.addObject('Part::Common', 'BasePlate_Front')
    pf.Base, pf.Tool = master, tF
    pr = DOC.addObject('Part::Cut', 'BasePlate_Rear')
    pr.Base, pr.Tool = master, tC
    for o, col, d_ in ((pf, (0.80, 0.82, 0.86), f'하판 앞 조각 (PLA 출력, 주먹장 {len(SPLIT["tabs_x"])}개가 뒤 조각에 끼움)'),
                       (pr, (0.70, 0.74, 0.80), f'하판 뒤 조각 + 프로파일 칼라 2 (PLA 한 몸 출력, 주먹장 소켓 {len(SPLIT["tabs_x"])}개)')):
        o.Label, o.Label2 = o.Name, d_
        o.Refine = False
        g_ch.addObject(o)
        o.ViewObject.ShapeColor = col
    DOC.recompute()
    for o in [body, master, collars['L'], collars['R']] + PLATE_ADDONS:
        o.ViewObject.Visibility = False
    assert len(master.Shape.Solids) == 1, '칼라가 하판과 한 몸이 되지 않음'
    for o in (pf, pr):
        item(o, 'plate', status='설계 (지시서 치수 하판을 출력용 2조각으로 분할)')
        L(f"  {o.Name}: {fbb(o.Shape.BoundBox)} 솔리드 {len(o.Shape.Solids)} valid={o.Shape.isValid()} 부피 {o.Shape.Volume:.1f}")
    # 이음선 주변 구멍 검사: 모든 하판 구멍 가장자리 ~ 이음 틈 영역 >= hole_min
    gap2d = Part.Face(fC.OuterWire).cut(Part.Face(fF.OuterWire))
    sy_ = ev('Params.SplitY')
    hole_pts = [(ev(x), ev(y), d) for x, y, d, _ in HOLES_THROUGH + HOLES_TOP_TAP + HOLES_BOT_TAP + HOLES_M5 + HOLES_WALL_CB] + \
        [(ev(x), ev(y), MOTOR_CB_D) for x, y, _, _ in HOLES_MOTOR] + \
        [(cx_, cy_ + sg * (ln / 2 - wd / 2), wd) for (cx_, cy_, ln, wd, _) in SLOTS for sg in (-1, 1)]
    seam_clear = min(Part.Vertex(V(x, y - sy_, 0)).distToShape(gap2d)[0] - d / 2 for x, y, d in hole_pts)
    L(f"  이음 틈 ~ 가장 가까운 하판 구멍 가장자리 {seam_clear:.2f} mm (기준 >= {SP['hole_min']})")
    assert seam_clear >= SP['hole_min'], '하판 구멍이 이음선에 너무 가까움 (SplitY 또는 주먹장 위치 조정)'
    rep('plate_split', dict(split_y=sy_, tabs_x=list(SP['tabs_x']), clearance=SP['c'], seam_hole_clear=round(seam_clear, 3),
                            front_bbox=bbd(pf.Shape.BoundBox), rear_bbox=bbd(pr.Shape.BoundBox)))

    # ---- 11c. 윗판 (밑판과 같은 크기·두께·이음선, 벽 윗면 위) ----
    L('\n[11c] 윗판 TopPlate: 250 x 270 x 9 (Z = WallH ~ WallH + PlateT), 밑판과 같은 이음선·주먹장, 프로파일 관통 + 위 칼라')
    PT = ev('Params.PlateT')
    tb = DOC.addObject('PartDesign::Body', 'TopPlate')
    tb.Label, tb.Label2 = 'TopPlate', '윗판 원본 250 x 270 x 9 (구멍·수식, 숨김). 실제 부품은 TopPlate_Front / TopPlate_Rear'
    g_ch.addObject(tb)
    tsk = plate_sketch(tb, 'TopOutline', 'Params.WallH', False)
    sketch_rect(tsk, '-Params.PlateW / 2', 'Params.PlateW / 2', '-Params.PlateL / 2', 'Params.PlateL / 2')
    tpad = tb.newObject('PartDesign::Pad', 'TopPad')
    tpad.Profile = tsk
    tpad.Length = PT
    tpad.setExpression('Length', 'Params.PlateT')
    tpad.Refine = False
    tsk.ViewObject.Visibility = False
    TOP_THROUGH = [(w['x_e'], w['y_e'], M3_CLEAR_D, 'TopPlate 벽 고정 M3 통과') for w in WALL_TOP]
    TOP_CB = [(w['x_e'], w['y_e'], WALL_CB_D, 'TopPlate 벽 고정 카운터보어 (윗면)') for w in WALL_TOP]
    TOP_ACC = [(x, y, TOP_ACCESS_D, '모터 나사 공구 접근') for x, y, _, _ in HOLES_MOTOR] if TOP_MOTOR_ACCESS else []
    ztop = 'Params.WallH + Params.PlateT'
    ts1 = plate_sketch(tb, 'TopHoles_M3', ztop, False)
    sketch_holes(ts1, TOP_THROUGH, False)
    pocket(tb, 'TopPocket_M3', ts1, 'through')
    ts2 = plate_sketch(tb, 'TopCBore_Wall', ztop, False)
    sketch_holes(ts2, TOP_CB, False)
    pocket(tb, 'TopPocket_CBore_Wall', ts2, 'length', WALL_CB_H)
    if TOP_ACC:
        ts3 = plate_sketch(tb, 'TopHoles_Access', ztop, False)
        sketch_holes(ts3, TOP_ACC, False)
        pocket(tb, 'TopPocket_Access', ts3, 'through')
    ts4 = plate_sketch(tb, 'TopCable_Slots', ztop, False)
    for (cx_, cy_, ln, wd, _) in TOP_SLOTS:
        sketch_slot(ts4, cx_, cy_, ln, wd)
    pocket(tb, 'TopPocket_Cable_Slots', ts4, 'through')
    # RM-X52 홀더 (윗판 앞 조각과 한 몸). 로컬: 원점 = 요축, 윗판 윗면 z 0, x = 월드 X (STEP Z), y = 월드 Y (STEP X)
    A_ = ARM
    ag = A_['gap']
    HWs, YB = ARMD.hw, ARMD.y_back
    xi, xo = HWs + A_['fit'], HWs + A_['wall']               # 귀판 안쪽 면 (서보에서 fit), 바깥 면
    ybi, ybo = YB - A_['fit'], YB - A_['wall']               # 뒤 벽 안쪽 면, 바깥 면
    zt_h, yf = ag + A_['top'], A_['ear_front']
    side_l = [(y, z - ARMD.bot + ag) for (y, z) in ARMD.side_taps]                          # 귀판 나사 (y, z)
    ztop_end = max(z for _, z in ARMD.end_taps)
    end_l = [(x, z - ARMD.bot + ag) for (x, z) in ARMD.end_taps if abs(z - ztop_end) < 1e-6]  # 뒤 벽 나사 (x, z), 위 줄
    ny0 = ARMD.conn_x[0] - A_['notch_margin'][0]
    ny1 = ARMD.conn_x[1] + A_['notch_margin'][1]
    nz1 = ag + ARMD.conn_h + A_['notch_margin'][2]
    ycab = (ny0 + ny1) / 2
    assert A_['cable_len'] <= ny1 - ny0 and A_['cable_x'] - A_['cable_w'] / 2 > xo + A_['fillet_out'], '케이블 구멍이 홀더와 겹침'
    ts5 = plate_sketch(tb, 'TopArm_Cable_Slots', ztop, False)
    for s in (-1, 1):
        sketch_slot(ts5, ev('Params.ArmX') + s * A_['cable_x'], ev('Params.ArmY') + ycab, A_['cable_len'], A_['cable_w'],
                    ex_add('Params.ArmX', s * A_['cable_x']), ex_add('Params.ArmY', ycab))
    pocket(tb, 'TopPocket_Arm_Cable', ts5, 'through')
    Ro, Ri = A_['fillet_out'], A_['fillet_in']
    hp = [box(-xo, xo, ybo, ybi, -0.5, zt_h),                                                         # 뒤 벽
          box(-xo, xo, ybo - Ro, ybo, -0.5, Ro).cut(cylx(2 * Ro, -xo - 1, xo + 1, ybo - Ro, Ro)),       # 뒤 벽 바깥 모깎기
          box(-xi, xi, ybi, ybi + Ri, -0.5, Ri).cut(cylx(2 * Ri, -xi - 1, xi + 1, ybi + Ri, Ri))]       # 뒤 벽 안 모깎기
    hcut = []
    gt, go, gh = A_['gusset_t'], A_['gusset_out'], A_['gusset_h']
    for s in (-1, 1):
        xs = sorted([s * xi, s * xo])
        hp.append(box(xs[0], xs[1], ybo, yf, -0.5, zt_h))                                            # 귀판
        xr = sorted([s * xo, s * (xo + Ro)])
        hp.append(box(xr[0], xr[1], ybo, yf, -0.5, Ro).cut(cyly(2 * Ro, ybo - 1, yf + 1, s * (xo + Ro), Ro)))   # 바깥 모깎기
        xr = sorted([s * (xi - Ri), s * xi])
        hp.append(box(xr[0], xr[1], ybi, yf, -0.5, Ri).cut(cyly(2 * Ri, ybi - 1, yf + 1, s * (xi - Ri), Ri)))   # 안 모깎기
        hp.append(Part.Face(Part.makePolygon([V(s * (xo - 0.5), yf - gt, -0.5), V(s * (xo + go), yf - gt, -0.5),
                                              V(s * (xo - 0.5), yf - gt, gh), V(s * (xo - 0.5), yf - gt, -0.5)])).extrude(V(0, gt, 0)))
        hp.append(Part.Face(Part.makePolygon([V(s * xi, ybo + 0.5, -0.5), V(s * xi, ybo - go, -0.5),
                                              V(s * xi, ybo + 0.5, gh), V(s * xi, ybo + 0.5, -0.5)])).extrude(V(s * (xo - xi), 0, 0)))
        pg = A_['pad_gap']
        xp = sorted([s * (HWs + pg), s * xi])
        for (y, z) in side_l:                                                                          # 패드 (서보 면에서 pad_gap)
            hp.append(Part.makeCylinder(A_['pad_d'] / 2, xi - HWs - pg, V(xp[0], y, z), XA))
            xh = sorted([s * (HWs - 1.0), s * (xo + 1.0)])
            hcut.append(cylx(M25_CLEAR_D, xh[0], xh[1], y, z))
        xn = sorted([s * (xi - Ri - 0.1), s * (xo + Ro + 0.1)])
        hcut.append(box(xn[0], xn[1], ny0, ny1, -0.6, nz1))                                            # 커넥터 창 (아래 열림)
    for (x, z) in end_l:
        hp.append(Part.makeCylinder(A_['pad_d'] / 2, YB - A_['pad_gap'] - ybi, V(x, ybi, z), YA))
        hcut.append(cyly(M25_CLEAR_D, ybo - 1.0, YB + 1.0, x, z))
    holder_shape = cut_all(fuse_all(hp), hcut).removeSplitter()
    assert len(holder_shape.Solids) == 1 and holder_shape.isValid(), f'RM-X52 홀더 솔리드 {len(holder_shape.Solids)}개'
    g_tadd = group('TopPlate_Integrated', '윗판과 한 몸으로 출력하는 형상 (RM-X52 홀더 - TopPlate_Master 에 합침, 숨김)', g_ch)
    holder = feature('Arm_Holder', holder_shape, g_tadd, (0.86, 0.80, 0.70),
                     desc='RM-X52 맨 아래 XM430 홀더 (윗판 앞 조각과 한 몸, PLA): 귀판 2 + 뒤 벽 (U자), 패드 접촉, 커넥터 창, 보강', visible=False)
    set_place(holder, 'Params.ArmX', 'Params.ArmY', ztop)
    tb.ViewObject.ShapeColor = (0.80, 0.82, 0.86)
    DOC.recompute()
    hb_ = holder.Shape.BoundBox
    L(f"  Arm_Holder (윗판 앞 조각과 한 몸): {fbb(hb_)}, 귀판 {xo - xi:g} + 패드 {xi - HWs - A_['pad_gap']:g}, 높이 {zt_h:g} (윗판 윗면에서), "
      f"커넥터 창 y {ny0:g} ~ {ny1:g} / z 0 ~ {nz1:g} (요축 기준), 나사 구멍 귀판 {2 * len(side_l)} + 뒤 벽 {len(end_l)}, "
      f"패드 ~ 서보 조립 틈 {A_['pad_gap']:g} (조이면 닫힘)")
    assert hb_.YMin > ev('Params.SplitY') + 2, 'RM-X52 홀더가 윗판 이음선을 넘음'
    for s_ in [tsk, ts1, ts2, ts4, ts5] + ([ts3] if TOP_ACC else []):
        L(f"  {s_.Name}: 형상 {len(s_.Geometry)}, 구속 {len(s_.Constraints)}, 완전구속={getattr(s_, 'FullyConstrained', 'n/a')}")
    # 프로파일 관통 구멍 = 칼라 안쪽과 같은 키 달린 사각 (+ 아랫면 입구 모따기 0.8)
    kw = CL['key_w'] / 2
    kz = [box(CL['key_in'], ai + 1, -kw, kw, -2, PT + 2), box(-ai - 1, -CL['key_in'], -kw, kw, -2, PT + 2),
          box(-kw, kw, CL['key_in'], ai + 1, -2, PT + 2), box(-kw, kw, -ai - 1, -CL['key_in'], -2, PT + 2)]
    lead_b = Part.makeLoft([Part.makePolygon([V(-ai - 0.8, -ai - 0.8, 0), V(ai + 0.8, -ai - 0.8, 0), V(ai + 0.8, ai + 0.8, 0),
                                              V(-ai - 0.8, ai + 0.8, 0), V(-ai - 0.8, -ai - 0.8, 0)]),
                            Part.makePolygon([V(-ai, -ai, 0.8), V(ai, -ai, 0.8), V(ai, ai, 0.8), V(-ai, ai, 0.8), V(-ai, -ai, 0.8)])],
                           True)
    hole_t = box(-ai, ai, -ai, ai, -1, PT + 1).cut(fuse_all(kz)).fuse(lead_b).fuse(box(-ai - 0.8, ai + 0.8, -ai - 0.8, ai + 0.8, -1, 0))
    hole_t = hole_t.removeSplitter()
    hT, tcol = {}, {}
    for side_name, sx in (('L', -1), ('R', 1)):
        px_e = f'{sx} * Params.ProfileX'
        o = feature(f'TopProfileHole_{side_name}', hole_t.copy(), g_split, (0.9, 0.9, 0.2), transp=80,
                    desc='윗판 프로파일 관통 구멍 도구 (키 달린 사각 20.3 + 아래 입구 모따기)', visible=False)
        set_place(o, px_e, 'Params.ProfileY', 'Params.WallH')
        hT[side_name] = o
        co_ = feature(f'TopProfile_Collar_{side_name}', collar_shape.copy(), g_col, (0.70, 0.74, 0.80),
                      desc='윗판 위 프로파일 칼라 (윗판 뒤 조각과 한 몸, PLA): 밑판 칼라와 같은 형상, 높이 25', visible=False)
        set_place(co_, px_e, 'Params.ProfileY', ztop)
        tcol[side_name] = co_
    tc1 = DOC.addObject('Part::Cut', 'TopPlate_CutL')
    tc1.Base, tc1.Tool = tb, hT['L']
    tc2 = DOC.addObject('Part::Cut', 'TopPlate_Holed')
    tc2.Base, tc2.Tool = tc1, hT['R']
    tmaster = DOC.addObject('Part::MultiFuse', 'TopPlate_Master')
    # 퍽 보관 컵 12개 + 뒤 줄 받침 (윗판 뒤 조각과 한 몸). 로컬: 윗판 윗면 z 0
    import zipfile
    with zipfile.ZipFile(CUP_FC) as zf:
        cup = Part.Shape()
        cup.importBrepFromString(zf.read('Body.Shape.brp').decode('ascii'))
    cup = Part.makeCompound(cup.Solids).Solids[0] if len(cup.Solids) == 1 else None
    assert cup is not None and cup.isValid(), '컵 파일의 Body 형상이 솔리드 하나가 아님'
    cub = cup.BoundBox
    cw_, ch_ = cub.XLength, cub.ZLength
    floor_z = min(f.BoundBox.ZMin for f in cup.Faces if isinstance(f.Surface, Part.Plane) and f.BoundBox.ZLength < 1e-6
                  and f.BoundBox.ZMin > cub.ZMin + 1e-6) - cub.ZMin
    inner_w = max(f.BoundBox.XLength for f in cup.Faces if f.BoundBox.ZMin > cub.ZMin + 1e-6 and f.BoundBox.XLength < cw_ - 1e-6)
    floor_w = max(f.BoundBox.XLength for f in cup.Faces if isinstance(f.Surface, Part.Plane) and f.BoundBox.ZLength < 1e-6
                  and abs(f.BoundBox.ZMin - cub.ZMin - floor_z) < 1e-6)      # 안쪽이 아래로 좁아짐 (Pocket 기울기)
    taper = math.degrees(math.atan((inner_w - floor_w) / 2 / (ch_ - floor_z)))
    assert abs(cw_ - cub.YLength) < 1e-6 and cw_ * CUPS['n'] <= ev('Params.PlateW'), '컵 6개가 윗판 폭에 들어가지 않음'
    CU = CUPS
    half = CU['n'] * cw_ / 2
    xs_c = [(i - (CU['n'] - 1) / 2) * cw_ for i in range(CU['n'])]
    cparts = [box(-half, half, CU['rear_y'] - cw_ / 2, CU['rear_y'] + cw_ / 2, -0.5, CU['riser'] + 0.5),      # 뒤 줄 받침
              box(-half, half, CU['front_y'] - cw_ / 2, CU['front_y'] + cw_ / 2, -0.5, 0.5)]                # 앞 줄을 윗판에 겹침
    cup_xy = []
    for yc, zb in ((CU['front_y'], 0.0), (CU['rear_y'], CU['riser'])):
        for x in xs_c:
            m_ = App.Matrix()
            m_.move(V(x - cub.Center.x, yc - cub.Center.y, zb - cub.ZMin))
            cparts.append(cup.transformed(m_, True))
            cup_xy.append((x, yc, zb))
    cups_shape = fuse_all(cparts)
    assert len(cups_shape.Solids) == 2 and cups_shape.isValid(), f'컵 앞 줄·뒤 줄(+받침) 솔리드 {len(cups_shape.Solids)}개 (2개여야 함, 윗판과 합쳐 한 몸)'
    cups_f = feature('Puck_Cups', cups_shape, g_tadd, (0.80, 0.74, 0.64),
                     desc=f'퍽 보관 컵 {len(cup_xy)}개 (사용자 Fucking_CUP 형상) + 뒤 줄 받침 {CU["riser"]:g} - 윗판 뒤 조각과 한 몸', visible=False)
    set_place(cups_f, '0', '0', ztop)
    L(f"  Puck_Cups: 컵 {cw_:g} x {cub.YLength:g} x {ch_:g} (안쪽 위 {inner_w:g} -> 바닥 {floor_w:g}, 기울기 {taper:.1f}°, 바닥 두께 {floor_z:g}, 깊이 {ch_ - floor_z:g}) x {len(cup_xy)}, "
      f"앞 줄 Y {CU['front_y'] - cw_ / 2:g} ~ {CU['front_y'] + cw_ / 2:g} (윗판 위), 뒤 줄 Y {CU['rear_y'] - cw_ / 2:g} ~ {CU['rear_y'] + cw_ / 2:g} "
      f"(받침 {CU['riser']:g} 위), X ±{half:g}, 맨 위 Z {ev(ztop) + CU['riser'] + ch_:g}")
    for k, (x, yc, zb) in enumerate(cup_xy):
        zc_ = zone(f'Zone_PuckCup_{k + 1}', box(x - inner_w / 2 + 1, x + inner_w / 2 - 1, yc - inner_w / 2 + 1, yc + inner_w / 2 - 1, zb + ch_, zb + ch_ + 60),
                   f'퍽 컵 {k + 1} 위 넣고 빼는 공간 (안쪽 폭 - 2, 위 60)', [], color=(0.3, 1.0, 0.3))
        set_place(zc_, '0', '0', ztop)
    CUPD = SimpleNamespace(xy=cup_xy, w=cw_, h=ch_, inner=inner_w, floor_w=floor_w, taper=taper, floor=floor_z, feat=cups_f)
    tmaster.Label, tmaster.Label2 = 'TopPlate_Master', '윗판 원본 - 프로파일 구멍 + 칼라 2 + RM-X52 홀더 + 퍽 컵 12 (분할 전, 숨김)'
    tmaster.Shapes = [tc2, tcol['L'], tcol['R'], holder, cups_f]
    tmaster.Refine = False
    tF2 = feature('TopSplitTool_Front', Part.Face(fF.OuterWire).extrude(V(0, 0, 1000)), g_split, (0.9, 0.9, 0.2), transp=80,
                  desc='윗판 앞 조각 영역 (밑판과 같은 주먹장)', visible=False)
    tC2 = feature('TopSplitTool_Clear', Part.Face(fC.OuterWire).extrude(V(0, 0, 1000)), g_split, (0.9, 0.5, 0.2), transp=80,
                  desc='윗판 앞 조각 영역 + 출력 틈', visible=False)
    for t_ in (tF2, tC2):
        set_place(t_, '0', 'Params.SplitY', '-500')
    tpf = DOC.addObject('Part::Common', 'TopPlate_Front')
    tpf.Base, tpf.Tool = tmaster, tF2
    tpr = DOC.addObject('Part::Cut', 'TopPlate_Rear')
    tpr.Base, tpr.Tool = tmaster, tC2
    for o, col, d_ in ((tpf, (0.86, 0.80, 0.70), f'윗판 앞 조각 + RM-X52 홀더 (PLA 한 몸 출력, 주먹장 {len(SPLIT["tabs_x"])}개 - 밑판과 같은 모양)'),
                       (tpr, (0.80, 0.74, 0.64), f'윗판 뒤 조각 + 프로파일 칼라 2 + 퍽 컵 {len(cup_xy)} (PLA 한 몸 출력, 주먹장 소켓 {len(SPLIT["tabs_x"])}개)')):
        o.Label, o.Label2 = o.Name, d_
        o.Refine = False
        g_ch.addObject(o)
        o.ViewObject.ShapeColor = col
        o.ViewObject.Transparency = 55
    g_ch.addObject(tmaster)
    DOC.recompute()
    for o in (tb, tc1, tc2, tmaster, tcol['L'], tcol['R'], holder, cups_f):
        o.ViewObject.Visibility = False
    assert len(tmaster.Shape.Solids) == 1, '윗판 칼라가 윗판과 한 몸이 되지 않음'
    for o in (tpf, tpr):
        assert len(o.Shape.Solids) == 1 and o.Shape.isValid(), f'{o.Name} 솔리드 오류'
        item(o, 'plate', status='설계 (밑판과 같은 크기·두께·분할의 윗판)')
        L(f"  {o.Name}: {fbb(o.Shape.BoundBox)} 솔리드 {len(o.Shape.Solids)} valid={o.Shape.isValid()} 부피 {o.Shape.Volume:.1f}")
    # 윗판 -> 벽 윗면 인서트 M3x12 (위에서, 윗면 카운터보어)
    gft = group('FS_TopPlate', f'FS_TopPlate (윗판 -> 버팀벽 위 발·벽 뒤 끝 윗면 인서트, M3x12 {len(WALL_TOP) - len(LDS_SCREW_TAGS)} + M3x18 {len(LDS_SCREW_TAGS)} (LDS-03 브래킷))', g_fs)
    for w in WALL_TOP:
        if w['tag'] in LDS_SCREW_TAGS:     # (2026-10-22) LDS-03 브래킷 막대를 함께 조임: 머리 = 막대 윗면, M3x18
            zh_, Ls_, nm_ = PT + LDSM['t_bar'], LDSM['screw_L'], f'M3x18_SHCS_Top_{w["tag"]}'
            d_ = f'ISO 4762 M3x18 (LDS-03 브래킷 막대 + 윗판 카운터보어 위치핀 -> {"버팀벽 위 발" if w["tag"].startswith("Foot") else "벽 뒤 끝 윗면"} 인서트, 기존 M3x12 대신)'
        else:
            zh_, Ls_, nm_ = PT - WALL_CB_H, WALL_SCREW_L, f'M3x12_SHCS_Top_{w["tag"]}'
            d_ = 'ISO 4762 M3x12 (윗판 윗면 카운터보어 -> 버팀벽 위 발 / 벽 뒤 끝 윗면 인서트)'
        o = feature(nm_, screw_pan(0.0, 0.0, zh_, Ls_, -1, M3_SHCS['dk'], M3_SHCS['k']), gft, (0.25, 0.25, 0.28), desc=d_)
        set_place(o, w['x_e'], w['y_e'], 'Params.WallH')
        item(o, 'fastener', ins_engage(w['ins'], Ls_ - zh_))
        zt_ = zone(f'Zone_TopWallScrewTool_{w["tag"]}', cyl(KEY_D, zh_ + M3_SHCS['k'], PT + 60),
                   f'윗판 벽 고정 나사 공구 접근 공간 (위 Ø{KEY_D:g}, 2.5 L 렌치)', [], color=(0.3, 1.0, 0.3))
        set_place(zt_, w['x_e'], w['y_e'], 'Params.WallH')
    # 이음선 주변 구멍 검사 (윗판)
    top_pts = [(ev(x), ev(y), d) for x, y, d, _ in TOP_THROUGH + TOP_CB + TOP_ACC] + \
        [(cx_, cy_ + sg * (ln / 2 - wd / 2), wd) for (cx_, cy_, ln, wd, _) in TOP_SLOTS for sg in (-1, 1)] + \
        [(sx * ev('Params.ProfileX'), ev('Params.ProfileY'), 2 * (ai + 0.8) * math.sqrt(2)) for sx in (-1, 1)] + \
        [(ev('Params.ArmX') + s * A_['cable_x'], ev('Params.ArmY') + ycab + sg * (A_['cable_len'] / 2 - A_['cable_w'] / 2), A_['cable_w'])
         for s in (-1, 1) for sg in (-1, 1)]
    seam_top = min(Part.Vertex(V(x, y - sy_, 0)).distToShape(gap2d)[0] - d / 2 for x, y, d in top_pts)
    L(f"  윗판 이음 틈 ~ 가장 가까운 구멍 가장자리 {seam_top:.2f} mm (기준 >= {SP['hole_min']}), 접근 구멍 {len(TOP_ACC)}개 Ø{TOP_ACCESS_D:g}, "
      f"벽 고정 {len(TOP_THROUGH)}개, 케이블 장공 {len(SLOTS)}개, 프로파일 관통 2개")
    assert seam_top >= SP['hole_min'], '윗판 구멍이 이음선에 너무 가까움'
    rep('top_plate', dict(seam_hole_clear=round(seam_top, 3), access_holes=len(TOP_ACC), access_d=TOP_ACCESS_D,
                          front_bbox=bbd(tpf.Shape.BoundBox), rear_bbox=bbd(tpr.Shape.BoundBox)))

    # ---- 11d. RM-X52 매니퓰레이터 (윗판 앞 조각의 홀더, 홈 자세, 팔은 +Y 앞) ----
    L('\n[11d] RM-X52 팔: 요축 (ArmX, ArmY), STEP 홈 자세 그대로, 팔 = +Y 앞, 맨 아래 서보 바닥 = 윗판 윗면 + gap')
    g_arm = group('Manipulator', 'RM-X52 매니퓰레이터 (STEP 링크)', g_top)
    arm = DOC.addObject('App::Link', 'Arm_RMX52')
    arm.LinkedObject = arm_root
    arm.Label = 'Arm_RMX52'
    arm.Label2 = ('ROBOTIS OpenMANIPULATOR-X RM-X52-TNM 공식 STEP (홈 자세, 0.70 kg). 팔 = +Y 앞. '
                  '맨 아래 XM430 = 윗판 일체 홀더에 M2.5x6 10개')
    ARM_ROT = rot_from_axes(YA, ZA, XA)          # STEP X(앞) -> +Y, STEP Y(위) -> +Z, STEP Z(옆) -> +X
    set_place(arm, 'Params.ArmX', 'Params.ArmY', ex_add(ztop, ag - ARMD.bot), ARM_ROT)
    g_arm.addObject(arm)
    item(arm, 'arm', status='공식 STEP 형상 (RM-X52, 홈 자세)')
    ARM_ENGAGE = A_['screw_L'] - A_['wall']
    ARM_ENGAGE_CMP = ARM_ENGAGE - max(ARMD.tap_entry, ARMD.end_entry)
    arm_eng = {arm.Name: dict(d=2.5, d0=M25_TAP_D, L=ARM_ENGAGE_CMP,
                              note=f'물림 {ARM_ENGAGE:g} 중 입구 모따기 {ARM_ENGAGE - ARM_ENGAGE_CMP:.3f} 제외')}
    gfa = group('FS_Arm', f'FS_Arm (홀더 -> 맨 아래 XM430 탭, M2.5x{A_["screw_L"]:g} {2 * len(side_l) + len(end_l)}개)', g_fs)
    kh = M25_SHCS['k']
    for s, sn in ((-1, 'L'), (1, 'R')):
        for k, (y, z) in enumerate(side_l):
            o = feature(f'M25x6_SHCS_Arm{sn}_{k + 1}', screw_x(s * xo, y, z, A_['screw_L'], -s, M25_SHCS['dk'], kh, 2.5), gfa,
                        (0.25, 0.25, 0.28), desc=f'ISO 4762 M2.5x{A_["screw_L"]:g} (홀더 귀판 -> 맨 아래 XM430 측면 탭, 물림 {ARM_ENGAGE:g})')
            set_place(o, 'Params.ArmX', 'Params.ArmY', ztop)
            item(o, 'fastener', arm_eng)
            xz = sorted([s * (xo + kh), s * (xo + kh + 60)])
            zt_ = zone(f'Zone_ArmScrewTool_{sn}{k + 1}', cylx(KEY_D, xz[0], xz[1], y, z),
                       f'RM-X52 홀더 귀판 나사 공구 접근 공간 (옆 Ø{KEY_D:g} x 60)', [], color=(0.3, 1.0, 0.3))
            set_place(zt_, 'Params.ArmX', 'Params.ArmY', ztop)
        xc = sorted([s * HWs, s * (HWs + 15.0)])
        zc_ = zone(f'Zone_ArmConn_{sn}', box(xc[0], xc[1], ARMD.conn_x[0], ARMD.conn_x[1], ag, ag + ARMD.conn_h),
                   f'RM-X52 맨 아래 서보 {"왼쪽" if s < 0 else "오른쪽"} TTL 커넥터 플러그·케이블 굽힘 공간 15 mm (홀더 창)', [arm.Name])
        set_place(zc_, 'Params.ArmX', 'Params.ArmY', ztop)
    for k, (x, z) in enumerate(end_l):
        o = feature(f'M25x6_SHCS_ArmB_{k + 1}', screw_pan_y(x, ybo, z, A_['screw_L'], M25_SHCS['dk'], kh, 2.5), gfa,
                    (0.25, 0.25, 0.28), desc=f'ISO 4762 M2.5x{A_["screw_L"]:g} (홀더 뒤 벽 -> 맨 아래 XM430 뒤 끝면 탭, 물림 {ARM_ENGAGE:g})')
        set_place(o, 'Params.ArmX', 'Params.ArmY', ztop)
        item(o, 'fastener', arm_eng)
        zt_ = zone(f'Zone_ArmScrewTool_B{k + 1}', cyly(KEY_D, ybo - kh - 60, ybo - kh, x, z),
                   f'RM-X52 홀더 뒤 벽 나사 공구 접근 공간 (뒤 Ø{KEY_D:g} x 60)', [], color=(0.3, 1.0, 0.3))
        set_place(zt_, 'Params.ArmX', 'Params.ArmY', ztop)
    for zd in ZONES:                 # 앞 카메라가 팔(집기 작업)을 보는 것은 의도 -> 시야 검사에서 팔은 제외하고 [V5] 에 따로 기록
        if zd['obj'].Name == 'Zone_D435_Front_FOV':
            zd['owners'].add(arm.Name)
    DOC.recompute()
    M_ARM = arm.Placement.toMatrix()
    L(f"  Arm_RMX52: {fbb(Part.getShape(arm, '', needSubElement=False, transform=True).BoundBox)}")
    L(f"  요축 ({ev('Params.ArmX'):g}, {ev('Params.ArmY'):g}), 서보 바닥 Z {ev(ztop) + ag:g}, J2 축 Z {M_ARM.multVec(ARMD.J2).z:.2f}, "
      f"나사 물림 {ARM_ENGAGE:g} (비교값 {ARM_ENGAGE_CMP:.3f}, 탭 깊이 {ARMD.tap_depth:g})")
    ARMD.M, ARMD.link = M_ARM, arm

    # ---- 11e. 집게 카메라 UC-684_B0201 + PLA 브래킷 (2026-10-21, 설계는 ../Gripper_Camera) ----
    L(f"\n[11e] 집게 카메라 + 브래킷: {GC_DIR} 결과물 (RM-X52 STEP 좌표, {GC['generated']}) 을 팔과 같은 Placement 로 붙임")
    arm_z = ex_add(ztop, ag - ARMD.bot)

    def on_arm(o, rot_local=None, base_local=None):
        """RM-X52 STEP 좌표의 형상(또는 Placement 를 가진 링크)을 팔과 같이 놓는다 (ArmX, ArmY 수식을 따라감)"""
        if base_local is None:
            set_place(o, 'Params.ArmX', 'Params.ArmY', arm_z, ARM_ROT)
        else:
            off = ARM_ROT.multVec(base_local)
            set_place(o, ex_add('Params.ArmX', off.x), ex_add('Params.ArmY', off.y), ex_add(arm_z, off.z), ARM_ROT.multiply(rot_local))

    # 원래 집게 윗면 M2.5x5 2개를 팔 조립에서 삭제 (브래킷 바닥을 끼우고 M2.5x8 로 다시 조임)
    vol_a0 = sum(abs(s.Volume) for s in Part.getShape(arm, '', needSubElement=False, transform=True).Solids)
    for c_ in GC_REMOVED:
        lab_, names_ = c_.Label, [c_.Name] + [o.Name for o in c_.OutListRecursive]
        c_.removeObjectsFromDocument()
        DOC.removeObject(c_.Name)
        for n_ in names_:
            if DOC.getObject(n_):
                DOC.removeObject(n_)
        L(f"  팔에서 삭제: {lab_} (M2.5x5, 집게 IRB 윗판 -> 서보 윗면) - 객체 {len(names_)}개")
    DOC.recompute()
    vol_a1 = sum(abs(s.Volume) for s in Part.getShape(arm, '', needSubElement=False, transform=True).Solids)
    L(f"  팔 솔리드 부피 {vol_a0:.1f} -> {vol_a1:.1f} mm3 (나사 2개 {vol_a0 - vol_a1:.1f})")
    assert 0 < vol_a0 - vol_a1 < 200, '원래 집게 나사 삭제가 팔 형상에 반영되지 않음'
    g_gc = group('Gripper_Camera', '집게 카메라 UC-684_B0201 + PLA 브래킷 (설계 ../Gripper_Camera, 팔과 같이 움직임)', g_arm)
    gb = Part.Shape()
    gb.read(GC_BRACKET)
    assert len(gb.Solids) == 1 and gb.Solids[0].isValid() and abs(gb.Solids[0].Volume / GC['bracket']['volume_mm3'] - 1) < 1e-3, \
        '브래킷 STEP 이 장착 정보와 다름 (../Gripper_Camera 를 다시 만들 것)'
    gc_br = feature('GripperCam_Bracket', gb.Solids[0].transformed(WR_SHIFT, True), g_gc, (0.95, 0.55, 0.10),
                    desc=f"집게 카메라 브래킷 (PLA 출력): 광축 집게 축보다 {GC['tilt_deg']:g}° 아래, 렌즈 +{GC['raise_mm']:g} 위·+{GC['fwd_mm']:g} 앞 "
                         f"(사용자 배치 기준). 위 M2.5x8 2 (원래 M2.5x5 자리) + 옆 M2.5x8 2")
    on_arm(gc_br)
    item(gc_br, 'bracket', status='설계 (PLA 출력, ../Gripper_Camera)')
    Pc = App.Placement(V(*GC['camera_placement']['base']), App.Rotation(*GC['camera_placement']['rotation_q']))
    Pc = App.Placement(V(WR['dx'], 0, 0), App.Rotation()).multiply(Pc)        # 손목 롤: 집게와 같이 앞으로
    gc_cam = DOC.addObject('App::Link', 'GripperCam_UC684')
    gc_cam.LinkedObject = gcam_root
    gc_cam.Label = 'GripperCam_UC684'
    gc_cam.Label2 = (f"Arducam UC-684_B0201 (B0201, IMX291, M12 대각 120°) 공식 STEP 링크. 렌즈 앞면 중심 {tuple(round(c, 2) for c in GC['lens_front'])} "
                     f"(RM-X52 STEP), 무게 {GC['camera_mass_g_assumed']:g} g 가정")
    on_arm(gc_cam, Pc.Rotation, Pc.Base)
    g_gc.addObject(gc_cam)
    item(gc_cam, 'gripcam', status='공식 STEP 형상 (Arducam), 무게 가정')
    CATALOG_G['gripcam'] = float(GC['camera_mass_g_assumed'])
    gd_ = GC['screw_dims']

    def gc_screw(head, axis, Ls):
        a_, hp = V(*axis), V(*head)
        return Part.makeCylinder(gd_['dk'] / 2, gd_['k'], hp, a_ * -1).fuse(Part.makeCylinder(gd_['d'] / 2, Ls, hp, a_)).removeSplitter()

    Mc = Pc.toMatrix()
    g_fgc = group('FS_GripperCam', 'FS_GripperCam (위 M2.5x8 2 = 원래 M2.5x5 자리, 옆 M2.5x8 2, 카메라 M2.5x14 4 + 너트 4)', g_fs)
    GC_NAMES = [gc_br.Name, gc_cam.Name]
    for s_ in GC['screws']:
        assert s_['spec'] == 'M2.5x8 SHCS' and s_['L'] == 8
        o = feature(f"M25x8_SHCS_GripCam_{s_['name']}", gc_screw(s_['head'], s_['axis'], s_['L']).transformed(WR_SHIFT, True), g_fgc, (0.25, 0.25, 0.28),
                    desc=f"ISO 4762 M2.5x8 ({s_['note']}, 물림 {s_['engage_design']:.2f}, 탭 깊이 {gd_['tap_depth']:g})")
        on_arm(o)
        item(o, 'fastener', {arm.Name: dict(d=2.5, d0=gd_['tap_d'], L=s_['engage_design'] - s_['engage_entry'],
                                            note=f"물림 {s_['engage_design']:.2f} 중 입구 모따기 {s_['engage_entry']:.3f} 제외")})
        GC_NAMES.append(o.Name)
        tip_ = V(*s_['head']) - V(*s_['axis']) * gd_['k']           # 머리 위 -> 나사 반대쪽으로 렌치 공간
        zt_ = zone(f"Zone_GripCamScrewTool_{s_['name']}", Part.makeCylinder(KEY_D / 2, 60.0, tip_, V(*s_['axis']) * -1).transformed(WR_SHIFT, True),
                   f"집게 카메라 브래킷 {s_['name']} 나사 공구 접근 공간 (Ø{KEY_D:g} x 60, 위 나사는 USB 플러그를 꽂기 전에 조임)", [], color=(0.3, 1.0, 0.3))
        on_arm(zt_)
    for s_ in GC['cam_screws_local']:
        o = feature(f"M25x14_SHCS_GripCam_{s_['name'][-1]}", gc_screw(s_['head'], s_['axis'], s_['L']).transformed(Mc, True), g_fgc,
                    (0.25, 0.25, 0.28), desc='ISO 4762 M2.5x14 (카메라 기판 앞 -> 받침 기둥 -> 세로판, 뒤에서 너트)')
        on_arm(o)
        item(o, 'fastener')
        GC_NAMES.append(o.Name)
    for s_ in GC['cam_nuts_local']:
        c_, r_ = V(*s_['face']), s_['s'] / math.sqrt(3)
        pts_ = [c_ + V(r_ * math.cos(math.radians(s_['vertex_angle_deg'] + 60 * k)), r_ * math.sin(math.radians(s_['vertex_angle_deg'] + 60 * k)), 0)
                for k in range(6)]
        nut_ = Part.Face(Part.makePolygon(pts_ + [pts_[0]])).extrude(V(*s_['axis']) * s_['m'])
        nut_ = nut_.cut(Part.makeCylinder(gd_['d'] / 2, s_['m'] + 2, c_ - V(*s_['axis']), V(*s_['axis'])))
        o = feature(f"M25_Nut_GripCam_{s_['name'][-1]}", nut_.transformed(Mc, True), g_fgc, (0.30, 0.30, 0.33),
                    desc='ISO 4032 M2.5 너트 (세로판 뒤, 커넥터 옆 너트는 평평한 면을 커넥터 쪽으로)')
        on_arm(o)
        item(o, 'fastener')
        GC_NAMES.append(o.Name)
    pl_ = GC['plug_local']
    b_ = pl_['box']
    zp_ = zone('Zone_GripCamUSB', box(b_[0], b_[1], b_[2], b_[3], b_[4] - pl_['cable_bend'], b_[5]).transformed(Mc, True),
               f"집게 카메라 뒷면 USB 플러그 + 케이블 굽힘 {pl_['cable_bend']:g} (플러그 외형 가정)", [gc_cam.Name])
    on_arm(zp_)
    fv_ = GC['fov_local']
    ap_, Lf_ = V(*fv_['apex']), fv_['length']
    hw_, hh_ = 7.0 + Lf_ * math.tan(math.radians(fv_['half_h_deg'])), 7.0 + Lf_ * math.tan(math.radians(fv_['half_v_deg']))
    rect_ = lambda z_, w_, h_: Part.makePolygon([V(ap_.x - w_, ap_.y - h_, z_), V(ap_.x + w_, ap_.y - h_, z_), V(ap_.x + w_, ap_.y + h_, z_),
                                                 V(ap_.x - w_, ap_.y + h_, z_), V(ap_.x - w_, ap_.y - h_, z_)])
    zf_ = zone('Zone_GripCam_FOV', Part.makeLoft([rect_(ap_.z, 7.0, 7.0), rect_(ap_.z + Lf_, hw_, hh_)], True).transformed(Mc, True),
               f"집게 카메라 시야 앞 {Lf_:g} mm (가로 ±{fv_['half_h_deg']:.1f}°, 세로 ±{fv_['half_v_deg']:.1f}°, 보수 가정). 손가락이 보이는 것은 의도",
               [gc_cam.Name, arm.Name], color=(1.0, 0.85, 0.1))
    on_arm(zf_)
    for zd in ZONES:                 # 앞 D435 가 팔과 집게 카메라를 보는 것은 의도
        if zd['obj'].Name == 'Zone_D435_Front_FOV':
            zd['owners'] |= set(GC_NAMES)
    DOC.recompute()
    ARMD.gc_names = GC_NAMES
    ARMD.gc_removed = [r_['label'] for r_ in GC['removed_arm_screws']]
    lf_w = M_ARM.multVec(V(*GC['lens_front']) + V(WR['dx'], 0, 0))
    ax_w = M_ARM.multVec(V(*GC['lens_front']) + V(WR['dx'], 0, 0) + V(*GC['optical_axis'])) - lf_w
    L(f"  GripperCam_Bracket: {fbb(gc_br.Shape.BoundBox)}, PLA 100% {gb.Solids[0].Volume / 1000 * DENS['pla']:.1f} g")
    L(f"  GripperCam_UC684: {fbb(Part.getShape(gc_cam, '', needSubElement=False, transform=True).BoundBox)}, 무게 {CATALOG_G['gripcam']:g} g (가정)")
    L(f"  렌즈 앞면 중심 (차체 좌표, 홈 자세) ({lf_w.x:.2f}, {lf_w.y:.2f}, {lf_w.z:.2f}), 광축 ({ax_w.x:.3f}, {ax_w.y:.3f}, {ax_w.z:.3f}) "
      f"= 수평에서 {math.degrees(math.asin(-ax_w.z)):.1f}° 아래")
    L(f"  나사·너트 {len(GC_NAMES) - 2}개 (FS_GripperCam), 여유 공간 {len(GC['screws']) + 2}개, ../Gripper_Camera 검사: J4 위로 첫 접촉 "
      f"{GC['j4_first_contact_deg']}, 요 첫 접촉 ±{GC['yaw_first_contact_deg']}")
    rep('gripper_camera', dict(source=GC_DIR, generated=GC['generated'], names=GC_NAMES, lens_front_world=[lf_w.x, lf_w.y, lf_w.z],
                               axis_world=[ax_w.x, ax_w.y, ax_w.z], tilt_deg=GC['tilt_deg'], camera_mass_g=CATALOG_G['gripcam'],
                               removed_arm_screws=[r_['label'] for r_ in GC['removed_arm_screws']], arm_volume_removed=round(vol_a0 - vol_a1, 2)))

    # ---- 11f. 손목 롤: XM430-W350-T + RW-01 롤 컵 브래킷 (2026-10-21, 설계는 ../Wrist_Roll) ----
    L(f"\n[11f] 손목 롤: {WR_DIR} 결과물 ({WR['generated']}). J4 -> FR12_H104 -> 롤 모터 혼 -> 롤 모터 몸통 -> RW-01 -> 집게 (+{WR['dx']:g})")
    g_wr = group('Wrist_Roll', '손목 롤 XM430-W350-T + RW-01 롤 컵 브래킷 (설계 ../Wrist_Roll, 팔과 같이 움직임)', g_arm)
    MRm = App.Matrix(*WR['roll_motor']['matrix'])
    P_roll = App.Placement(MRm).multiply(WR_SRC_PL0)       # 팔 좌표: 옮기기 전 집게 서보 자리를 롤 모터 자리로
    wr_m = DOC.addObject('App::Link', 'Wrist_Roll_Motor')
    wr_m.LinkedObject = WR_SRC_OBJ
    wr_m.Label = 'Wrist_Roll_Motor'
    wr_m.Label2 = f"{WR['roll_motor']['spec']}. 혼이 FR12_H104 에 (M2x3 8), 몸통·RW-01·집게가 롤 축 (집게 축) 으로 돎"
    on_arm(wr_m, P_roll.Rotation, P_roll.Base)
    g_wr.addObject(wr_m)
    item(wr_m, 'rollmotor', status='공식 STEP 형상 (RM-X52 의 XM430-W350-T 형상 복사)')
    CATALOG_G['rollmotor'] = float(WR['roll_motor']['mass_g'])
    rb_ = Part.Shape()
    rb_.read(WR_BRACKET)
    assert len(rb_.Solids) == 1 and rb_.Solids[0].isValid() and abs(rb_.Solids[0].Volume / WR['bracket_volume'] - 1) < 1e-3, \
        'RW-01 STEP 이 장착 정보와 다름 (../Wrist_Roll 을 다시 만들 것)'
    wr_b = feature('RW01_Roll_Bracket', rb_.Solids[0], g_wr, (0.95, 0.50, 0.08),
                   desc='사용자 RW-01 롤 컵 브래킷 (PLA 출력) + 롤 모터 TTL 커넥터 창 2. 날개 -> 롤 모터 옆 탭 M2.5x5 8, 앞판 -> 집게 서보 뒷면 M2.5x16 4')
    on_arm(wr_b)
    item(wr_b, 'bracket', status='사용자 설계 + 커넥터 창 (PLA 출력, ../Wrist_Roll)')
    g_fwr = group('FS_WristRoll', f"FS_WristRoll (혼 M2x3 8, 날개 M2.5x5 8, 앞판 M2.5x16 4)", g_fs)
    WR_NAMES = [wr_m.Name, wr_b.Name]
    for s_ in WR['screws']:
        a_, hp = V(*s_['axis']), V(*s_['head'])
        shp = Part.makeCylinder(s_['dk'] / 2, s_['k'], hp, a_ * -1).fuse(Part.makeCylinder(s_['d'] / 2, s_['L'], hp, a_)).removeSplitter()
        o = feature(s_['name'], shp, g_fwr, (0.25, 0.25, 0.28), desc=f"ISO 4762 {s_['spec'].split()[0]} ({s_['note']}, 물림 {s_['engage_design']:.2f})")
        on_arm(o)
        tgt_ = wr_m.Name if s_['target'] == 'roll_motor' else arm.Name
        item(o, 'fastener', {tgt_: dict(d=s_['d'], d0=s_['tap_d'], L=s_['engage_design'] - s_['engage_entry'],
                                         note=f"물림 {s_['engage_design']:.2f} 중 입구 모따기 {s_['engage_entry']:.3f} 제외")})
        WR_NAMES.append(o.Name)
    for z_ in WR['zones']:
        if z_['kind'] == 'cyl':
            zs_ = Part.makeCylinder(z_['d'] / 2, z_['L'], V(*z_['p0']), V(*z_['dir']))
        else:
            zs_ = box(*z_['box'])
        own_ = [wr_m.Name if w == 'roll_motor' else w for w in z_['owners']]
        zz_ = zone(z_['name'], zs_, z_['desc'], own_, color=(0.3, 1.0, 0.3) if z_['kind'] == 'cyl' else (0.2, 0.6, 1.0))
        on_arm(zz_)
    for zd in ZONES:                 # 앞 D435 가 손목을 보는 것은 의도
        if zd['obj'].Name == 'Zone_D435_Front_FOV':
            zd['owners'] |= set(WR_NAMES)
    DOC.recompute()
    ARMD.wr_names = WR_NAMES
    ARMD.mounted = list(ARMD.gc_names) + WR_NAMES          # 팔과 같이 돌고 (요축), 집게와 같이 움직이는 것 (자세별 전복각)
    ARMD.reach_extra = WR['dx']
    ARMD.wr_shift = (src_[0].Placement.Base.x - x_src0, WR['dx'])
    L(f"  Wrist_Roll_Motor (App::Link -> {WR_SRC_OBJ.Label}): {fbb(Part.getShape(wr_m, '', needSubElement=False, transform=True).BoundBox)}, {CATALOG_G['rollmotor']:g} g")
    L(f"  RW01_Roll_Bracket: {fbb(wr_b.Shape.BoundBox)}, PLA 100% {rb_.Solids[0].Volume / 1000 * DENS['pla']:.1f} g, 커넥터 창 {WR['window']['box']}")
    L(f"  나사 {len(WR['screws'])}개 (FS_WristRoll), 여유 공간 {len(WR['zones'])}개. ../Wrist_Roll 검사: J4 {WR['checks']['j4']}, "
      f"요 {WR['checks']['yaw']}, 롤 {WR['checks']['roll']}")
    rep('wrist_roll', dict(source=WR_DIR, generated=WR['generated'], dx=WR['dx'], names=WR_NAMES, checks=WR['checks']))

    # ---- 12. 메모 ----
    note = DOC.addObject('App::TextDocument', 'DesignNotes')
    note.Label = 'DesignNotes'
    note.Text = NOTES
    g_ref.ViewObject.Visibility = True
    # ---- 11g. ROBOTIS LDS-03 x2 + 볼트 고정 브래킷 (2026-10-22, 사용자 확정) ----
    L('\n[11g] LDS-03 x2: 윗판 아래 뒤집어 앞·뒤 가운데. 브래킷은 윗판 기존 나사 자리 (앞 버팀벽 L1/R1 위 발 4, 뒤 벽 뒤 끝 2) 에 M3x18 + 위치핀')
    P_ = NS()
    LD, LM = LDS, LDSM
    E_y, Zb = P_.PlateL / 2, P_.WallH
    Zt = Zb + P_.PlateT
    g_lds = group('LDS03', 'ROBOTIS LDS-03 x2 (윗판 아래 뒤집음, 앞·뒤 가운데) + 볼트 고정 브래킷 2 (PLA)', g_top)
    g_fl = group('FS_LDS03', 'FS_LDS03 (라이다 귀 M2.5x8 4 + 너트 4. 브래킷 고정 M3x18 6 은 FS_TopPlate)', g_fs)
    wt = {w['tag']: (ev(w['x_e']), ev(w['y_e'])) for w in WALL_TOP}
    # 뒤 막대 반폭 = 윗판 뒤 조각 위 칼라 안쪽 면 (막대 높이, 막대 Y 범위, 밑동 모깎기 포함) - 0.3
    col_c = tpr.Shape.common(box(40, 125, -E_y + 0.5, -LM['rear_y0'], Zt + 0.05, Zt + LM['t_bar']))
    rear_bar_x = round(col_c.BoundBox.XMin - 0.3, 2)
    # 라이다 (로컬: 장착면 z = 0, 머리 +z, 귀 = ±X 대각, 커넥터 = +Y 면) -> 한 솔리드
    b_, h_ = LD['body'], LD['body_h']
    lds_body = box(-b_ / 2, b_ / 2, -b_ / 2, b_ / 2, 0, h_)
    lds_body = lds_body.makeFillet(2.0, [e for e in lds_body.Edges if abs(e.Vertexes[0].Point.z - e.Vertexes[-1].Point.z) > 1])
    lds_ears, ear_loc = [], []
    for sx in (-1, 1):
        hx, yc = sx * (b_ / 2 + LD['ear_out'] - LD['ear_w'] / 2), -sx * LD['ear_y']
        x0, x1 = sorted([sx * b_ / 2, hx])
        e = box(x0, x1, yc - LD['ear_w'] / 2, yc + LD['ear_w'] / 2, 0, LD['ear_t']).fuse(Part.makeCylinder(LD['ear_w'] / 2, LD['ear_t'], V(hx, yc, 0)))
        lds_ears.append(e.cut(Part.makeCylinder(LD['hole_d'] / 2, LD['ear_t'] + 2, V(hx, yc, -1))))
        ear_loc.append(V(hx, yc, 0))
    lds_head = Part.makeCylinder(LD['head_d'] / 2, LD['H'] - h_ - LD['gap_h'], V(0, 0, h_ + LD['gap_h']))
    lds_head = lds_head.makeFillet(1.5, [e for e in lds_head.Edges if abs(e.Vertexes[0].Point.z - LD['H']) < 1e-6])
    lds_sh = fuse_all([lds_body] + lds_ears + [Part.makeCylinder(LD['gap_d'] / 2, LD['gap_h'] + 0.01, V(0, 0, h_)), lds_head,
                                       box(-4.0, 4.0, b_ / 2 - 0.4, b_ / 2 + 0.3, 6.0, 10.0)]).removeSplitter()
    assert len(lds_sh.Solids) == 1 and lds_sh.isValid(), 'LDS-03 형상 오류'
    mz = Zb - LM['t_low']                                  # 라이다 장착면 (브래킷 아래 판 아랫면)
    LDS_D = dict(names=[], scan={}, mounts={})

    def on_edge(o, sg):
        """윗판 끝 기준 (Y = sg * PlateL/2, Z = WallH) 으로 놓기: 현재 값으로 만든 형상을 그 기준으로 옮기고 수식 Placement"""
        o.Shape = o.Shape.transformed(App.Matrix(1, 0, 0, 0, 0, 1, 0, -sg * E_y, 0, 0, 1, -Zb, 0, 0, 0, 1), True)
        set_place(o, '0', f'{sg} * Params.PlateL / 2', 'Params.WallH')

    for side, sg in (('F', 1), ('R', -1)):
        nm = f'LDS03_{"Front" if sg > 0 else "Rear"}'
        rot = App.Rotation(V(0, 0, 1), 180 if sg > 0 else 0).multiply(App.Rotation(V(0, 1, 0), 180))     # 뒤집고 커넥터는 차체 안쪽
        yc_ = sg * (E_y - LD['inset'] - b_ / 2)
        lo = feature(nm, lds_sh.copy(), g_lds, (0.12, 0.12, 0.13),     # 형상 복사: 공유하면 STEP 에 한 번만 써짐
                     desc=f'ROBOTIS LDS-03 (COIN-D4) 단순화 {b_ + 2 * LD["ear_out"]:g} x {b_:g} x {LD["H"]:g}, {CATALOG_G["lidar"]:g} g. 윗판 아래 뒤집음 '
                          f'({"앞" if sg > 0 else "뒤"} 가운데), 스캔면 = 장착면 아래 {LD["scan_z"]:g} (가정)')
        set_place(lo, '0', f'{sg} * (Params.PlateL / 2 - {LD["inset"] + b_ / 2:g})', f'Params.WallH - {LM["t_low"]:g}', rot)
        item(lo, 'lidar', status='단순화 형상 (외형·무게 공식, 머리·스캔 높이·귀 가정)')
        pl = lo.Placement
        ear_w = [pl.multVec(p) for p in ear_loc]
        scan_c = pl.multVec(V(0, 0, LD['scan_z']))
        # 브래킷 (앞 기준 좌표로 만들고 뒤는 Y 거울)
        if side == 'F':
            scr = [wt[t] for t in ('FootL1_2', 'FootL1_1', 'FootR1_1', 'FootR1_2')]
            bar_x, bar_y0 = LM['front_bar_x'], LM['front_y0']
        else:
            scr = [wt[t] for t in ('LEnd', 'REnd')]
            bar_x, bar_y0 = rear_bar_x, LM['rear_y0']
        scr_f = [(x, abs(y)) for x, y in scr]
        ear_f = [V(p.x, abs(p.y), p.z) for p in ear_w]
        y_lip0, y_lip1 = E_y + LM['fit'], E_y + LM['fit'] + LM['t_web']
        top_z = Zt + LM['t_bar']
        parts = [box(-bar_x, bar_x, bar_y0, y_lip1, Zt, top_z),                                          # 윗면 막대 (윗판 위)
                 box(-bar_x, bar_x, y_lip0, y_lip1, Zt - LM['lip_h'], top_z),                            # 앞 턱 (전체 길이, 윗판 끝 앞)
                 box(-LM['w_c'] / 2, LM['w_c'] / 2, y_lip0, y_lip1, mz, top_z),                          # 가운데 앞면 벽
                 box(-LM['w_c'] / 2, LM['w_c'] / 2, E_y - LM['low_y0'], y_lip1, mz, Zb - LM['fit'])]     # 아래 판 (라이다)
        parts += [Part.makeCylinder(LM['boss_d'] / 2, LM['boss_h'], V(x, y, Zt - LM['boss_h'])) for x, y in scr_f]
        cuts = [Part.makeCylinder(1.7, LM['t_bar'] + LM['boss_h'] + 2, V(x, y, Zt - LM['boss_h'] - 1)) for x, y in scr_f]
        for p in ear_f:
            cuts += [Part.makeCylinder(1.4, LM['t_low'] + 2, V(p.x, p.y, mz - 1)), hexprism(5.8, Zb - LM['fit'] - 2.3, Zb - LM['fit'] + 0.1, p.x, p.y)]
        bs = cut_all(fuse_all(parts), cuts).removeSplitter()
        if side == 'R':
            bs = bs.mirror(V(0, 0, 0), V(0, 1, 0))
        assert len(bs.Solids) == 1 and bs.isValid(), f'LDS-03 브래킷 {side} 형상 오류'
        bo = feature(f'LidarMount_{side}', bs.Solids[0], g_br, (0.95, 0.55, 0.10),
                     desc=f'LDS-03 {"앞" if sg > 0 else "뒤"} 브래킷 (PLA): 윗판 위 막대 (반폭 {bar_x:g}) + 윗판 끝 앞 턱 + 가운데 앞면 벽·아래 판. '
                          f'위치핀 Ø{LM["boss_d"]:g} x {LM["boss_h"]:g} {len(scr)}개 -> 윗판 카운터보어, M3x18 {len(scr)}개 (기존 윗판 나사 자리)')
        on_edge(bo, sg)
        item(bo, 'bracket', status='설계 (PLA 출력, 2026-10-22)')
        # 라이다 귀 M2.5x8 (아래에서) + 너트 (아래 판 윗면 홈)
        for k, p in enumerate(ear_w, 1):
            so = feature(f'M25x8_SHCS_LDS_{side}{k}', screw_pan(p.x, p.y, mz - LD['ear_t'], LM['ear_screw_L'], +1, M25_SHCS['dk'], M25_SHCS['k'], 2.5),
                         g_fl, (0.25, 0.25, 0.28), desc='ISO 4762 M2.5x8 (LDS-03 귀 4 + 브래킷 아래 판 4 -> 너트)')
            on_edge(so, sg)
            item(so, 'fastener')
            no = feature(f'M25_Nut_LDS_{side}{k}', hexprism(5.0, Zb - LM['fit'] - 2.1, Zb - LM['fit'] - 0.1, p.x, p.y).cut(cyl(2.5, Zb - 5, Zb + 1, p.x, p.y)),
                         g_fl, (0.30, 0.30, 0.33), desc='ISO 4032 M2.5 너트 (브래킷 아래 판 윗면 홈)')
            on_edge(no, sg)
            item(no, 'fastener')
            zt_ = zone(f'Zone_LDS03_EarScrewTool_{side}{k}', cyl(5.0, mz - LD['ear_t'] - M25_SHCS['k'] - 25, mz - LD['ear_t'] - M25_SHCS['k'], p.x, p.y),
                       f'LDS-03 귀 나사 공구 접근 공간 (아래 Ø5 x 25, 2 mm 육각 렌치)', [], color=(0.3, 1.0, 0.3))
            on_edge(zt_, sg)
        # 스캔면 (바깥쪽 ±70°, 반경 20 ~ 600, 두께 2) - 벽 끝 (약 ±75.6°) 안쪽이 비어 있는지
        a0, a1 = math.radians(-70), math.radians(70)
        pts = [V(scan_c.x + 20 * math.sin(a), scan_c.y + sg * 20 * math.cos(a), scan_c.z - 1) for a in (a0, a1)]
        arc_o = [V(scan_c.x + 600 * math.sin(a0 + (a1 - a0) * i / 28), scan_c.y + sg * 600 * math.cos(a0 + (a1 - a0) * i / 28), scan_c.z - 1)
                 for i in range(29)]
        poly = Part.makePolygon([pts[0]] + arc_o + [pts[1], pts[0]])
        zs_ = zone(f'Zone_{nm}_Scan', Part.Face(poly).extrude(V(0, 0, 2)), f'{nm} 스캔면 바깥쪽 ±70° (600 mm, 두께 2, 벽 끝은 약 ±75.6°)',
                   [nm], color=(1.0, 0.85, 0.1))
        on_edge(zs_, sg)
        zc_ = zone(f'Zone_{nm}_Conn', box(-6, 6, b_ / 2, b_ / 2 + 15, 4, 12), f'{nm} 커넥터 + 케이블 굽힘 15 mm (차체 안쪽, 가정)', [nm])
        set_place(zc_, '0', f'{sg} * (Params.PlateL / 2 - {LD["inset"] + b_ / 2:g})', f'Params.WallH - {LM["t_low"]:g}', rot)
        LDS_D['names'] += [nm, bo.Name]
        LDS_D['scan'][nm] = dict(c=[round(scan_c.x, 3), round(scan_c.y, 3), round(scan_c.z, 3)], x=[0, sg, 0], up=[0, 0, -1])
        LDS_D['mounts'][side] = dict(screws=[(round(x, 2), round(y, 2)) for x, y in scr], bar_x=bar_x, bar_y0=bar_y0)
    DOC.recompute()
    for n_ in ('LDS03_Front', 'LDS03_Rear', 'LidarMount_F', 'LidarMount_R'):
        L(f"  {n_}: {fbb(DOC.getObject(n_).Shape.BoundBox)}")
    L(f"  스캔 중심 (차체 좌표): 앞 {LDS_D['scan']['LDS03_Front']['c']}, 뒤 {LDS_D['scan']['LDS03_Rear']['c']} (지면 위 높이는 [V6])")
    L(f"  뒤 막대 반폭 {rear_bar_x} (위 칼라 안쪽 면 {col_c.BoundBox.XMin:.2f} - 0.3), 앞 막대 반폭 {LM['front_bar_x']:g}, 브래킷 나사 M3x18: {LDS_D['mounts']}")
    rep('lds03', dict(scan=LDS_D['scan'], mounts=LDS_D['mounts'], rear_bar_x=rear_bar_x, params=dict(LDS=LDS, LDSM=LDSM)))

    DOC.recompute()
    bad = [o.Name for o in DOC.Objects if 'Invalid' in o.State or 'Error' in o.State]
    L(f"\n  재계산 후 오류 상태 객체: {bad}")
    assert not bad, f'오류 상태 객체: {bad}'

    res = verify(DOC, body, motors, ITEMS, ZONES, fovs, dict(HOLES_THROUGH=HOLES_THROUGH, HOLES_TOP_TAP=HOLES_TOP_TAP,
                                                              HOLES_BOT_TAP=HOLES_BOT_TAP, HOLES_MOTOR=HOLES_MOTOR,
                                                              HOLES_WALL_CB=HOLES_WALL_CB, HOLES_M5=HOLES_M5, STRAP_GROOVES=STRAP_GROOVES,
                                                              walls=side_walls, wall_bases=wall_bases, profiles=profiles, collars=collars, buttresses=buttresses,
                                                              split=dict(front=pf, rear=pr, tF=tF, tC=tC, master=master), xbar=xbar, cams=cams, rs_bracket=rsb,
                                                              top=dict(body=tb, front=tpf, rear=tpr, tF=tF2, tC=tC2, master=tmaster),
                                                              corners=corners_),
                 dict(tf_zc=tf_zc, tf_top=tf_top, sink=sink, frame=(jfx0, jfx1, jfy0, jfy1), step_side=step_side, extra=EXTRA_MASS,
                      caseM=caseM, horn_local=horn_local, MZ=MZ, SX=SX, SY=SY,
                      arm=ARMD, arm_holder=holder, arm_engage=ARM_ENGAGE, cups=CUPD, lds=LDS_D))

    # ---- 저장 / 내보내기 / 이미지 ----
    App.setActiveDocument(DOC.Name)
    Gui.setActiveDocument(DOC.Name)
    DOC.saveAs(OUT_FCSTD)
    L(f"\n[저장] {OUT_FCSTD} ({os.path.getsize(OUT_FCSTD)} bytes)")
    export_step(DOC, ITEMS)
    export_stl(ITEMS, res['print_fit'])
    render(DOC)
    App.setActiveDocument(DOC.Name)
    Gui.setActiveDocument(DOC.Name)
    DOC.save()
    L(f"[저장] 카메라 설정 후 재저장 {os.path.getsize(OUT_FCSTD)} bytes")
    try:
        export_urdf_source(DOC, ITEMS, res, SimpleNamespace(arm=ARMD, WR=WR, GC_NAMES=GC_NAMES, WR_NAMES=WR_NAMES, motors=motors,
                                                            lens=(lf_w, ax_w), cams=cams, extra=EXTRA_MASS, lds=LDS_D))
    except Exception:
        L('!!! URDF 원천 데이터 내보내기 실패 (모델·STEP·STL 은 정상)')
        L(traceback.format_exc())
    for p, h in hashes.items():
        h2 = sha256(p)
        L(f"  원본 STEP 변경 여부: {os.path.basename(p)} {'변경 없음' if h2 == h else '!!! 변경됨'}")
        assert h2 == h
    rep('elapsed_s', round(time.time() - t0, 1))
    with open(REPORT, 'w', encoding='utf-8') as f:
        json.dump(REPORT_DATA, f, ensure_ascii=False, indent=1, default=str)
    L(f"\n완료 ({time.time() - t0:.1f}s)  보고 데이터: {REPORT}")


# =====================================================================================
def verify(doc, body, motors, ITEMS, ZONES, fovs, holes, ctx):
    L('\n================ 검증 ================')
    out = OrderedDict()
    P = NS()
    # ---- 치수 ----
    ps = body.Shape
    pb = ps.BoundBox
    exp_vol = P.PlateW * P.PlateL * P.PlateT
    hv = sum(math.pi * (d / 2) ** 2 * P.PlateT for (_, _, d, _) in holes['HOLES_THROUGH'] + holes['HOLES_MOTOR'])
    hv += sum(math.pi * ((MOTOR_CB_D / 2) ** 2 - (d / 2) ** 2) * MOTOR_CB_H for (_, _, d, _) in holes['HOLES_MOTOR'])
    hv += sum(math.pi * ((WALL_CB_D / 2) ** 2 - (M3_CLEAR_D / 2) ** 2) * WALL_CB_H for _ in holes['HOLES_WALL_CB'])
    hv += sum(math.pi * (d / 2) ** 2 * TAP_DEPTH for (_, _, d, _) in holes['HOLES_TOP_TAP'] + holes['HOLES_BOT_TAP'])
    hv += sum(((ln - wd) * wd + math.pi * (wd / 2) ** 2) * P.PlateT for (_, _, ln, wd, _) in SLOTS)
    hv += sum(math.pi * (d / 2) ** 2 * P.PlateT for (_, _, d, _) in holes['HOLES_M5'])
    hv += sum((ev(x1) - ev(x0)) * (ev(y1) - ev(y0)) * CRADLE['groove_d'] for (x0, x1, y0, y1, _) in holes['STRAP_GROOVES'])
    L('\n[V1] 치수')
    L(f"  하판 bbox {fbb(pb)}  솔리드 {len(ps.Solids)}개 valid={ps.isValid()}")
    L(f"  하판 부피 {ps.Volume:.2f} (예상 {exp_vol - hv:.2f}, 차이 {ps.Volume - (exp_vol - hv):.3f})")
    chk = OrderedDict()
    chk['plate_X_250'] = abs(pb.XLength - 250) < 1e-6
    chk['plate_Y_270'] = abs(pb.YLength - 270) < 1e-6
    chk['plate_T_9'] = abs(pb.ZLength - 9) < 1e-6
    chk['plate_top_Z0'] = abs(pb.ZMax) < 1e-6
    chk['plate_centered'] = abs(pb.Center.x) < 1e-6 and abs(pb.Center.y) < 1e-6
    chk['plate_single_solid'] = len(ps.Solids) == 1 and ps.isValid()
    chk['plate_volume'] = abs(ps.Volume - (exp_vol - hv)) < 0.5
    cats = Counter(v['cat'] for v in ITEMS.values())
    names = set(o.Label for o in doc.Objects)
    chk['motors_6'] = cats['motor'] == 6
    chk['motors_left_3'] = sum(1 for m in motors.values() if m['sx'] < 0) == 3
    chk['motors_right_3'] = sum(1 for m in motors.values() if m['sx'] > 0) == 3
    chk['opencr_2'] = {'OpenCR_Bottom', 'OpenCR_Top'} <= names
    chk['opencr_mesh_2_same_place'] = all(nm_ + '_Mesh' in names and
                                          doc.getObject(nm_ + '_Mesh').Placement.isSame(doc.getObject(nm_).Placement, 1e-9)
                                          for nm_ in ('OpenCR_Bottom', 'OpenCR_Top'))
    chk['wheels_6_mesh_6_screws_24'] = (cats['wheel'] == 6 and all(f'Wheel_{m["tag"]}_Mesh' in names for m in motors.values()) and
                                        sum(1 for n in ITEMS if n.startswith('M2x') and '_SHCS_Wheel_' in n) == 24)
    chk['battery_2'] = {'Battery_1', 'Battery_2'} <= names
    chk['jetson_1'] = 'Jetson_Top' in names and cats['jetson'] == 1
    chk['tfmini_1'] = 'TFmini_Front' in names and cats['sensor'] == 1
    chk['walls_2'] = cats['wall'] == 2
    chk['profiles_2_vertical_1_cross'] = cats['profile'] == 3 and len(holes['profiles']) == 2 and len(holes['collars']) == 2
    for nm_, pf in holes['profiles'].items():
        b_ = pf.Shape.BoundBox
        chk[f'profile_{nm_}_2020_L450_vertical_on_plate'] = (abs(b_.XLength - 20) < 1e-6 and abs(b_.YLength - 20) < 1e-6 and
                                                             abs(b_.ZLength - PROF['L']) < 1e-6 and abs(b_.ZMin) < 1e-6 and
                                                             len(pf.Shape.Solids) == 1)
        nfs = [n for n, v in ITEMS.items() if v['cat'] == 'fastener' and n.endswith(f'_{nm_}') and
               n.startswith(('M5x20_SHCS_Profile', 'M3x30_SHCS_Clip'))]
        chk[f'profile_{nm_}_fixed_by_one_M5'] = nfs == [f'M5x20_SHCS_Profile_{nm_}']
        L(f"  프로파일 {nm_}: {fbb(b_)}, 고정 나사 {nfs}")
    chk['wall_buttresses_6_one_body'] = (len(holes['buttresses']) == 6 and
                                         all(len(w.Shape.Solids) == 1 and w.Shape.isValid() for w in holes['walls'].values()))
    spl = holes['split']
    vf, vr = spl['front'].Shape.Volume, spl['rear'].Shape.Volume
    vm = spl['master'].Shape.Volume
    vgap = spl['master'].Shape.common(spl['tC'].Shape.cut(spl['tF'].Shape)).Volume
    chk['plate_pieces_2_single_valid'] = all(len(o.Shape.Solids) == 1 and o.Shape.isValid() for o in (spl['front'], spl['rear']))
    chk['plate_pieces_volume'] = abs(vf + vr + vgap - vm) < 0.5
    rb = spl['rear'].Shape.BoundBox
    chk['rear_piece_has_collars_h25'] = abs(rb.ZMax - CLIP['h']) < 1e-6 and len(spl['rear'].Shape.Solids) == 1
    chk['plate_pieces_no_overlap'] = spl['front'].Shape.common(spl['rear'].Shape).Volume < 1e-3
    L(f"  하판 조각: 앞 {vf:.1f} + 뒤(칼라 포함) {vr:.1f} + 이음 틈 {vgap:.1f} = {vf + vr + vgap:.1f} (원본 + 칼라 {vm:.1f}, 원본 {ps.Volume:.1f})")
    # 주먹장은 위에서 끼우므로, 이음선 띠(앞 조각 + 틈 영역) 안에서 판 윗면 위에 앞 조각 재료(크래들 벽 조각 등)가 없어야 함
    sy_b = P.SplitY

    def band_above(z0):
        bb_ = box(-P.PlateW / 2 - 1, P.PlateW / 2 + 1, sy_b - SPLIT['depth'] - 1, sy_b + 1, z0 + 0.01, z0 + 60)
        return spl['tC'].Shape.common(bb_)
    vb_bot = spl['front'].Shape.common(band_above(0.0)).Volume
    chk['seam_band_free_above_plate'] = vb_bot < 1e-3
    L(f"  주먹장 {len(SPLIT['tabs_x'])}개 (X {list(SPLIT['tabs_x'])}): 이음선 띠 안 하판 윗면 위 앞 조각 재료 {vb_bot:.3f} mm3 (0 이어야 위에서 끼울 수 있음)")
    tp = holes['top']
    tbb = tp['body'].Shape.BoundBox
    chk['top_plate_250x270x9_on_walls'] = (abs(tbb.XLength - P.PlateW) < 1e-6 and abs(tbb.YLength - P.PlateL) < 1e-6 and
                                           abs(tbb.ZLength - P.PlateT) < 1e-6 and abs(tbb.ZMin - P.WallH) < 1e-6)
    vtf, vtr, vtm = tp['front'].Shape.Volume, tp['rear'].Shape.Volume, tp['master'].Shape.Volume
    vtg = tp['master'].Shape.common(tp['tC'].Shape.cut(tp['tF'].Shape)).Volume
    chk['top_pieces_2_single_valid'] = all(len(o.Shape.Solids) == 1 and o.Shape.isValid() for o in (tp['front'], tp['rear']))
    chk['top_pieces_volume'] = abs(vtf + vtr + vtg - vtm) < 0.5
    chk['top_pieces_no_overlap'] = tp['front'].Shape.common(tp['rear'].Shape).Volume < 1e-3
    trb, tfb = tp['rear'].Shape.BoundBox, tp['front'].Shape.BoundBox
    CD = ctx['cups']
    chk['top_rear_has_collars_and_cups'] = abs(trb.ZMax - (P.WallH + P.PlateT + max(CLIP['h'], CUPS['riser'] + CD.h))) < 1e-6
    # 컵 12개: 안쪽(비어야 함) / 앞·뒤 벽(차 있어야 함) 탐침
    zt0, empty_bad, wall_bad = P.WallH + P.PlateT, 0, 0
    trs = tp['rear'].Shape
    for (x, yc, zb) in CD.xy:
        hi = CD.floor_w / 2 - 1.5               # 안쪽은 아래로 좁아지므로 바닥 폭 기준
        pin = box(x - hi, x + hi, yc - hi, yc + hi, zt0 + zb + CD.floor + 1, zt0 + zb + CD.h - 1)
        if trs.common(pin).Volume > 1e-3 * pin.Volume:
            empty_bad += 1
        pw = box(x - 5, x + 5, yc + CD.inner / 2 + 0.1, yc + CD.w / 2 - 0.1, zt0 + zb + CD.floor + 1, zt0 + zb + CD.h - 1)
        if trs.common(pw).Volume < 0.95 * pw.Volume:
            wall_bad += 1
    chk['top_rear_puck_cups_12'] = len(CD.xy) == 12 and empty_bad == 0 and wall_bad == 0
    L(f"  퍽 컵 {len(CD.xy)}개: 안쪽이 빈 것 {len(CD.xy) - empty_bad}, 벽이 있는 것 {len(CD.xy) - wall_bad}, 윗판 뒤 조각 맨 위 Z {trb.ZMax:.2f}")
    chk['top_split_same_as_bottom'] = (abs(tfb.YMin - spl['front'].Shape.BoundBox.YMin) < 1e-6 and
                                       abs(trb.YMax - spl['rear'].Shape.BoundBox.YMax) < 1e-6)
    L(f"  윗판 원본 {fbb(tbb)}, 앞 {fbb(tfb)}, 뒤(칼라 포함) {fbb(trb)}")
    L(f"  윗판 조각: 앞 {vtf:.1f} + 뒤 {vtr:.1f} + 이음 틈 {vtg:.1f} = {vtf + vtr + vtg:.1f} (원본 - 구멍 + 칼라 + 홀더 {vtm:.1f})")
    bb_t = box(-P.PlateW / 2 - 1, P.PlateW / 2 + 1, sy_b - SPLIT['depth'] - 1, sy_b + 1, P.WallH + P.PlateT + 0.01, P.WallH + P.PlateT + 60)
    vb_top = tp['front'].Shape.common(tp['tC'].Shape.common(bb_t)).Volume
    chk['top_seam_band_free_above_plate'] = vb_top < 1e-3
    L(f"  윗판 이음선 띠 안 윗판 윗면 위 앞 조각 재료 {vb_top:.3f} mm3")
    xb = holes['xbar'].Shape.BoundBox
    chk['crossbar_between_profiles'] = (abs(xb.XLength - 2 * (P.ProfileX - 10)) < 1e-6 and abs(xb.YLength - 20) < 1e-6 and
                                        abs(xb.ZLength - 20) < 1e-6 and abs(xb.ZMax - P.CrossbarTopZ) < 1e-6)
    chk['d435_2_front_rear'] = (len(holes['cams']) == 2 and holes['cams']['D435_Front'].Shape.BoundBox.YMin > xb.YMax and
                                holes['cams']['D435_Rear'].Shape.BoundBox.YMax < xb.YMin)
    L(f"  가로 프로파일 {fbb(xb)}, D435 앞 {fbb(holes['cams']['D435_Front'].Shape.BoundBox)}, 뒤 {fbb(holes['cams']['D435_Rear'].Shape.BoundBox)}")
    rsb_ = holes['rs_bracket']
    seat_ = rsb_.Placement.multVec(V(0, RS['seat_y'], 0))
    chk['realsense_bracket_seat_on_crossbar'] = (abs(seat_.z - xb.ZMax) < 1e-3 and abs(seat_.y - xb.Center.y) < 1e-3 and
                                                 xb.XMin + 20 < rsb_.Shape.BoundBox.XMin and rsb_.Shape.BoundBox.XMax < xb.XMax - 20)
    tilts = {}
    for nm_, co_ in holes['cams'].items():
        fw_ = co_.Placement.Rotation.multVec(YA)
        tilts[nm_] = math.degrees(math.asin(-fw_.z))
        d_ = co_.Shape.distToShape(rsb_.Shape)[0]
        chk[f'{nm_}_on_bracket_plate'] = d_ < 0.02 and (fw_.y > 0) == (nm_ == 'D435_Front') and abs(fw_.x) < 1e-9
        L(f"  {nm_}: 브래킷 받침판까지 {d_:.4f} mm, 광축 수평 아래 {tilts[nm_]:.3f}°")
    chk['d435_tilt_35'] = all(abs(t_ - RS['tilt']) < 0.01 for t_ in tilts.values())
    # LDS-03 x2: 뒤집혀 (장치 위 = 차체 아래) 윗판 아래 가운데, 장착면 = 윗판 아랫면 - 브래킷 아래 판
    mz_ = P.WallH - LDSM['t_low']
    for nm_, sg_ in (('LDS03_Front', 1), ('LDS03_Rear', -1)):
        o_ = ITEMS[nm_]['obj']
        up_ = o_.Placement.Rotation.multVec(ZA)
        b_ = o_.Shape.BoundBox
        chk[f'{nm_}_upside_down_under_top'] = (up_.z < -0.999999 and abs(b_.ZMax - mz_) < 1e-3 and abs(o_.Placement.Base.x) < 1e-9
                                               and sg_ * b_.Center.y > 0 and abs(sg_ * b_.YMax if sg_ > 0 else -b_.YMin) <= P.PlateL / 2)
        L(f"  {nm_}: 장치 위 방향 ({up_.x:.3f}, {up_.y:.3f}, {up_.z:.3f}), 몸체 {fbb(b_)}, 장착면 Z {b_.ZMax:.2f}")
    L(f"  RealSense 브래킷 등판 아랫면 중심 ({seat_.x:.2f}, {seat_.y:.2f}, {seat_.z:.2f}) = 가로 프로파일 윗면 가운데 선 위")
    for nm_, wb in holes['wall_bases'].items():
        b_ = wb.Shape.BoundBox
        chk[f'wall_{nm_}_H80_T7_L270_on_top'] = (abs(b_.ZLength - 80) < 1e-6 and abs(b_.XLength - 7) < 1e-6 and
                                                abs(b_.YLength - 270) < 1e-6 and abs(b_.ZMin) < 1e-6 and
                                                len(wb.Shape.Solids) == 1 and wb.Shape.isValid())
        L(f"  벽 {nm_}: {fbb(b_)}")
    AD = ctx['arm']
    zt_top = P.WallH + P.PlateT
    base_w = AD.base.transformed(AD.M, True).BoundBox
    chk['arm_rmx52_1_on_top_front'] = (cats['arm'] == 1 and tfb.YMin < base_w.YMin and base_w.YMax < tfb.YMax and
                                       abs(base_w.Center.x - P.ArmX) < 0.02)
    chk['arm_servo_gap_above_top_plate'] = abs(base_w.ZMin - (zt_top + ARM['gap'])) < 0.02     # 곡면 BoundBox 공차
    chk['arm_holder_one_body_with_top_front'] = abs(tfb.ZMax - (zt_top + ARM['gap'] + ARM['top'])) < 1e-6
    L(f"  RM-X52 맨 아래 서보 {fbb(base_w)}, 윗판 앞 조각 윗면(홀더) Z {tfb.ZMax:.2f}")
    # 집게 카메라 ([11e]): 카메라 1, 브래킷 1, 나사·너트 12, 팔과 같은 Placement, 원래 집게 윗면 나사 2개 삭제
    gcn = AD.gc_names
    arm_labels = {c.Label for c in AD.link.LinkedObject.Group}
    chk['gripcam_1_bracket_1_fasteners_12'] = (cats['gripcam'] == 1 and 'GripperCam_Bracket' in gcn and
                                               sum(1 for n in gcn if ITEMS[n]['cat'] == 'fastener') == 12)
    chk['gripcam_bracket_moves_with_arm'] = ITEMS['GripperCam_Bracket']['obj'].Placement.isSame(AD.link.Placement, 1e-9)
    chk['gripcam_arm_top_screws_removed'] = not (set(AD.gc_removed) & arm_labels)
    # 손목 롤 ([11f]): 롤 모터 1, RW-01 1, 나사 20, 집게 쪽 부품이 DX 만큼 앞으로, RW-01 이 팔과 같은 Placement
    wrn = AD.wr_names
    chk['wrist_roll_motor_1_bracket_1_fasteners_20'] = (cats['rollmotor'] == 1 and 'RW01_Roll_Bracket' in wrn and
                                                        sum(1 for n in wrn if ITEMS[n]['cat'] == 'fastener') == 20)
    chk['wrist_roll_gripper_moved_dx'] = abs(AD.wr_shift[0] - AD.wr_shift[1]) < 1e-9
    chk['wrist_roll_bracket_moves_with_arm'] = ITEMS['RW01_Roll_Bracket']['obj'].Placement.isSame(AD.link.Placement, 1e-9)
    for k, v in chk.items():
        L(f"  {'OK ' if v else 'NG '} {k}")
    L(f"  부품 분류별 개수: {dict(cats)}")
    fcount = Counter()
    for v in ITEMS.values():
        if v['cat'] == 'fastener':
            fcount['_'.join(v['obj'].Name.split('_')[:2]) + ('_Wheel' if '_Wheel_' in v['obj'].Name else '')] += 1
    L(f"  체결 부품 종류별: {dict(fcount)}")
    out['dimension_checks'] = chk
    out['plate'] = dict(bbox=bbd(pb), volume=round(ps.Volume, 2), expected_volume=round(exp_vol - hv, 2))
    out['counts'] = dict(cats)
    out['fastener_counts'] = dict(fcount)

    # ---- 방향 ----
    L('\n[V2] 방향')
    ori = OrderedDict()
    ori['Y_is_270_front_back'] = abs(pb.YLength - 270) < 1e-6
    ori['X_is_250_left_right'] = abs(pb.XLength - 250) < 1e-6
    mrows = []
    for name, m in motors.items():
        lk = m['link']
        plc = lk.Placement
        d = plc.Rotation.multVec(ZA)
        h = ctx['horn_local'].copy()
        h.transformShape(plc.toMatrix())
        hc = h.BoundBox.Center
        gdir = hc.sub(plc.Base)
        gdir.normalize()
        par = abs(d.z) < 1e-9 and abs(gdir.z) < 1e-6
        outward = d.x * m['sx'] > 0.999 and gdir.x * m['sx'] > 0.999
        mb = Part.getShape(lk, '', needSubElement=False, transform=True).BoundBox
        mrows.append(dict(name=name, shaft_center=[round(plc.Base.x, 3), round(plc.Base.y, 3), round(plc.Base.z, 3)],
                          shaft_dir=[round(d.x, 6), round(d.y, 6), round(d.z, 6)],
                          horn_dir_geom=[round(gdir.x, 6), round(gdir.y, 6), round(gdir.z, 6)],
                          parallel_to_plate=par, outward=outward, bbox=bbd(mb)))
        L(f"  {name}: 축 중심 ({plc.Base.x:.2f},{plc.Base.y:.2f},{plc.Base.z:.2f}) 축 방향(회전) {tuple(round(c, 4) for c in d)} "
          f"혼 형상 방향 {tuple(round(c, 4) for c in gdir)} 평행={par} 바깥={outward}  bbox {fbb(mb)}")
        ori[f'{name}_parallel'] = par
        ori[f'{name}_outward'] = outward
    tfo = doc.getObject('TFmini_Front')
    ts = tfo.Shape
    front = [f for f in ts.Faces if isinstance(f.Surface, Part.Plane) and f.normalAt(0, 0).y > 0.999]
    fy = max(f.BoundBox.YMax for f in front)
    ori['TFmini_faces_front'] = abs(fy - ts.BoundBox.YMax) < 1e-6 and \
        abs(fovs['FOV36'][0].Placement.Rotation.multVec(YA).y - 1) < 1e-9
    L(f"  TFmini 렌즈면 법선 +Y, 렌즈면 Y={fy:.2f} (센서 최전방), 시야 축 +Y: {ori['TFmini_faces_front']}")
    AD = ctx['arm']
    r_ = AD.link.Placement.Rotation
    fwd, up_ = r_.multVec(XA), r_.multVec(YA)
    arm_b = Part.getShape(AD.link, '', needSubElement=False, transform=True).BoundBox
    ori['arm_faces_front'] = fwd.y > 0.999999 and arm_b.YMax > NS().ArmY + 250
    ori['arm_yaw_axis_vertical'] = up_.z > 0.999999
    L(f"  RM-X52: 팔 앞 방향(STEP +X) -> {tuple(round(c, 4) for c in fwd)}, 요축(STEP +Y) -> {tuple(round(c, 4) for c in up_)}, "
      f"집게 끝 Y {arm_b.YMax:.2f} (요축 앞 {arm_b.YMax - NS().ArmY:.1f})")
    for k, v in ori.items():
        if not v:
            L(f"  NG {k}")
    L(f"  방향 검사 {sum(ori.values())}/{len(ori)} 통과")
    out['orientation_checks'] = ori
    out['motors'] = mrows

    # ---- 구멍 정렬 ----
    L('\n[V3] 체결 구멍 정렬 (형상에서 직접 측정)')
    al = OrderedDict()
    thr = cyl_centers(ps, M3_CLEAR_D, ZA)
    tap = cyl_centers(ps, M3_INS_D, ZA)
    want_thr = [(ev(x), ev(y)) for x, y, _, _ in holes['HOLES_THROUGH']]
    want_tap = [(ev(x), ev(y)) for x, y, _, _ in holes['HOLES_TOP_TAP'] + holes['HOLES_BOT_TAP']]
    al['plate_through_vs_design'] = match_points(want_thr, thr)
    al['plate_tap_vs_design'] = match_points(want_tap, tap)
    # 하판 M2.5 구멍 <-> XM430 도면 측면 탭 위치 (전역), 카운터보어 동심, 벽 탭 <-> 하판 통과 구멍
    mh = cyl_centers(ps, M25_CLEAR_D, ZA)
    worst_xm, worst_step, xm_all = 0.0, 0.0, []
    for name, m in motors.items():
        plc = m['link'].Placement
        xm_xy = [(plc.multVec(V(0, y, z)).x, plc.multVec(V(0, y, z)).y) for (y, z) in XM430['side_taps_yz']]
        xm_all += xm_xy
        worst_xm = max(worst_xm, match_points(xm_xy, mh))
        st_xy = [(plc.multVec(V(0, y, z)).x, plc.multVec(V(0, y, z)).y) for (y, z) in ctx['step_side']]
        worst_step = max(worst_step, match_points(st_xy, mh))
    al['plate_M25_vs_XM430_drawing_taps'] = worst_xm
    al['plate_M25_vs_XM430_STEP_taps'] = worst_step
    al['motor_cbore_concentric'] = match_points(cyl_centers(ps, MOTOR_CB_D, ZA, zlen=MOTOR_CB_H), mh)
    al['wall_cbore_concentric'] = match_points(cyl_centers(ps, WALL_CB_D, ZA), thr)
    wtap = [c for wb in holes['walls'].values() for c in cyl_centers(wb.Shape, M3_INS_D, ZA)]
    al['wall_tap_vs_plate_through'] = match_points(wtap, thr)
    L(f"  하판 통과 M3 구멍(벽) <-> 설계 좌표 최대 편차 {al['plate_through_vs_design']:.4f} mm ({len(thr)}개)")
    L(f"  하판 탭 구멍 <-> 설계 좌표 최대 편차 {al['plate_tap_vs_design']:.4f} mm ({len(tap)}개)")
    L(f"  하판 M2.5 구멍 ({len(mh)}개) <-> XM430 도면 측면 탭 (전역) 최대 편차 {worst_xm:.4f} mm")
    L(f"  카운터보어 동심: 모터 Ø{MOTOR_CB_D:g} {al['motor_cbore_concentric']:.4f}, 벽 Ø{WALL_CB_D:g} {al['wall_cbore_concentric']:.4f} mm")
    L(f"  벽(버팀벽 발 포함) 인서트 구멍 ({len(wtap)}개 위치) <-> 하판 통과 구멍 ({len(thr)}개) 최대 편차 {al['wall_tap_vs_plate_through']:.4f} mm")
    L(f"  하판 M2.5 구멍 <-> 공식 XM430 STEP 측면 탭 구멍 (전역, 하판 쪽 측면) 최대 편차 {worst_step:.4f} mm")
    m5h = cyl_centers(ps, M5_CLEAR_D, ZA, zlen=P.PlateT)
    bores = [c for pf in holes['profiles'].values() for c in cyl_centers(pf.Shape, PROF['bore'], ZA)]
    al['plate_M5_vs_profile_bore'] = match_points(bores, m5h)
    tpb = holes['top']['body'].Shape
    acc = cyl_centers(tpb, TOP_ACCESS_D, ZA)
    al['top_M3_vs_wall_top_insert'] = match_points(cyl_centers(tpb, M3_CLEAR_D, ZA),
                                                   [c for wb in holes['walls'].values() for c in cyl_centers(wb.Shape, M3_INS_D, ZA)])
    if TOP_MOTOR_ACCESS:
        al['top_access_vs_motor_screws'] = match_points(mh, acc)
    else:
        chk['top_no_motor_access_holes'] = len(acc) == 0
    al['top_cbore_concentric'] = match_points(cyl_centers(tpb, WALL_CB_D, ZA), cyl_centers(tpb, M3_CLEAR_D, ZA))
    L(f"  윗판 M3 통과 <-> 버팀벽 위 발·벽 뒤 끝 윗면 인서트 {al['top_M3_vs_wall_top_insert']:.4f}, 윗판 접근 구멍 Ø{TOP_ACCESS_D:g} "
      f"({len(acc)}개){(' <-> 모터 나사 ' + format(al['top_access_vs_motor_screws'], '.4f') + ' mm') if TOP_MOTOR_ACCESS else ' (TOP_MOTOR_ACCESS = False: 없음)'}")
    L(f"  하판 M5 통과 ({len(m5h)}개) <-> 프로파일 중심 구멍: {al['plate_M5_vs_profile_bore']:.4f} mm")
    # 모터 나사홀과 벽의 평면 거리 (나사 축 ~ 가장 가까운 벽 면, 카운터보어 가장자리 ~ 벽 면)
    clr = OrderedDict()
    worst = None
    for (x, y) in xm_all:
        for nm_, wb in holes['wall_bases'].items():
            b_ = wb.Shape.BoundBox
            if b_.YMin <= y <= b_.YMax:
                d_ = b_.XMin - x if x < b_.XMin else (x - b_.XMax if x > b_.XMax else -min(x - b_.XMin, b_.XMax - x))
                if worst is None or d_ < worst[0]:
                    worst = (d_, nm_, x, y)
    clr['motor_screw_axis_to_wall'] = worst[0]
    clr['motor_cbore_edge_to_wall'] = worst[0] - MOTOR_CB_D / 2
    L(f"  모터 나사 축 ~ 벽 면 최소 {worst[0]:.2f} mm (SideWall_{worst[1]}, 나사 ({worst[2]:.2f},{worst[3]:.2f})), "
      f"카운터보어 가장자리 ~ 벽 면 {worst[0] - MOTOR_CB_D / 2:.2f} mm, 공구 여유 반지름 {TOOL_D / 2:g} 기준 여유 {worst[0] - TOOL_D / 2:.2f} mm")
    for nm in ('OpenCR_Bottom', 'OpenCR_Top'):
        ob = doc.getObject(nm)
        bh = cyl_centers(ob.Shape, OPENCR['hole_d'], ZA)
        if nm == 'OpenCR_Bottom':
            so = [doc.getObject(f'Standoff_M3_{nm}_{k}').Shape.BoundBox.Center for k in range(1, 5)]
            tap_n = tap
        else:       # 상단: 하판 일체 기둥 위 인서트 (Placement = 구멍 중심), 기둥 인서트 구멍은 하판 앞 조각 형상에서 측정
            so = [doc.getObject(f'Insert_{nm}_{k}').Placement.Base for k in range(1, 5)]
            tap_n = cyl_centers(doc.getObject('BasePlate_Front').Shape, M3_INS_D, ZA)
        al[f'{nm}_holes_vs_standoffs'] = match_points([(p.x, p.y) for p in so], bh)
        al[f'{nm}_standoffs_vs_plate_tap'] = match_points([(p.x, p.y) for p in so], tap_n)
        L(f"  {nm}: 보드 Ø4 구멍 <-> 스페이서 축 {al[f'{nm}_holes_vs_standoffs']:.4f} mm, 스페이서 <-> 하판 탭 "
          f"{al[f'{nm}_standoffs_vs_plate_tap']:.4f} mm, 구멍 간격 {sorted({round(abs(a[0] - b[0]), 2) for a in bh for b in bh} - {0.0})} / "
          f"{sorted({round(abs(a[1] - b[1]), 2) for a in bh for b in bh} - {0.0})}")
    tf_h = cyl_centers(tfo.Shape, M2_TAP_D, YA)
    brh = cyl_centers(doc.getObject('Lidar_Bracket').Shape, M2_CLEAR_D, YA)
    al['tfmini_M2_vs_bracket'] = match_points(tf_h, brh)
    L(f"  TFmini M2 탭 {tf_h} <-> 브래킷 Ø2.4 {brh}: 편차 {al['tfmini_M2_vs_bracket']:.4f} mm")
    AD = ctx['arm']
    tfs = holes['top']['front'].Shape
    hx_ = cyl_centers(tfs, M25_CLEAR_D, XA)                  # 귀판 구멍 (Y, Z)
    hy_ = cyl_centers(tfs, M25_CLEAR_D, YA)                  # 뒤 벽 구멍 (X, Z)
    sv_side = [(AD.M.multVec(V(x, y, AD.hw)).y, AD.M.multVec(V(x, y, AD.hw)).z) for x, y in AD.side_taps]
    sv_end = [(AD.M.multVec(V(AD.y_back, y, z)).x, AD.M.multVec(V(AD.y_back, y, z)).z) for z, y in AD.end_taps]
    al['arm_holder_side_holes_vs_servo_taps'] = max(match_points(sv_side, hx_), match_points(hx_, sv_side))
    al['arm_holder_back_holes_vs_servo_end_taps'] = match_points(hy_, sv_end)
    L(f"  RM-X52 홀더 귀판 Ø{M25_CLEAR_D:g} 구멍 {len(hx_)}개 (Y,Z) <-> 맨 아래 XM430 측면 탭 {len(sv_side)}개: "
      f"{al['arm_holder_side_holes_vs_servo_taps']:.4f} mm, 뒤 벽 구멍 {len(hy_)}개 <-> 뒤 끝면 탭: {al['arm_holder_back_holes_vs_servo_end_taps']:.4f} mm")
    # 윗면 탭과 아랫면 탭이 같은 축에 있으면 하판에서 만남 (7+7 > 9)
    # 윗면에서 들어간 구멍(탭 7, 카운터보어 3)과 아랫면에서 들어간 구멍(탭 7, 카운터보어 3.4)은 깊이 합이 9 를 넘으므로
    # 평면에서 떨어져 있어야 한다: 가장자리 간 거리 >= 1
    top_t = [(ev(x), ev(y), d) for x, y, d, _ in holes['HOLES_TOP_TAP']] + \
        [(ev(x), ev(y), MOTOR_CB_D) for x, y, _, _ in holes['HOLES_MOTOR']]
    bot_t = [(ev(x), ev(y), d) for x, y, d, _ in holes['HOLES_BOT_TAP']] + \
        [(ev(x), ev(y), d) for x, y, d, _ in holes['HOLES_WALL_CB']]
    dmin = min(math.hypot(a[0] - b[0], a[1] - b[1]) - a[2] / 2 - b[2] / 2 for a in top_t for b in bot_t)
    clr['top_vs_bottom_blind_edge_min'] = dmin
    L(f"  윗면 막힌 구멍 <-> 아랫면 막힌 구멍 가장자리 최소 평면 거리 {dmin:.2f} mm (기준 >= 1, 깊이 합 > 하판 9)")
    allh = [(ev(x), ev(y)) for x, y, _, _ in holes['HOLES_THROUGH'] + holes['HOLES_MOTOR'] + holes['HOLES_TOP_TAP'] + holes['HOLES_M5'] +
            holes['HOLES_BOT_TAP']]
    dd = min(math.hypot(a[0] - b[0], a[1] - b[1]) for i, a in enumerate(allh) for b in allh[i + 1:])
    clr['any_hole_min_center_dist'] = dd
    L(f"  하판 구멍 간 최소 중심 거리 {dd:.2f} mm ({len(allh)}개)")
    edge = min(min(P.PlateW / 2 - abs(x), P.PlateL / 2 - abs(y)) for x, y in allh)
    clr['hole_min_edge_dist'] = edge
    L(f"  구멍 중심 ~ 하판 가장자리 최소 {edge:.2f} mm")
    out['hole_alignment'] = {k: round(v, 4) for k, v in al.items()}
    out['clearances'] = {k: round(v, 3) for k, v in clr.items()}

    # ---- 간섭 ----
    L('\n[V4] 간섭 검사 (실제 부품 전체 쌍, 공통 부피 / 나사 물림은 별도 집계)')
    shapes = OrderedDict()
    for n, v in ITEMS.items():
        shapes[n] = Part.getShape(v['obj'], '', needSubElement=False, transform=True)
    names = list(shapes)
    inter, eng, contacts, fits = [], [], 0, []
    t = time.time()
    for i, a in enumerate(names):
        sa = shapes[a]
        for b in names[i + 1:]:
            sb = shapes[b]
            if not sa.BoundBox.intersect(sb.BoundBox):
                continue
            vol = overlap_volume(sa, sb)
            e = ITEMS[a]['engage'].get(b) or ITEMS[b]['engage'].get(a)
            if e and vol < 1e-6:
                # OCC 가 면이 딱 맞는 원통끼리 경고 없이 0 을 돌려주는 일이 있음 (집게 카메라 위 나사 ~ 서보, 손목 롤 혼 나사, 2026-10-21)
                # -> 나사를 아주 조금 (1e-5 ~ 3e-4 mm) 옮겨 다시. 옮긴 만큼의 부피 차이는 무시할 수준
                for d_ in (V(1e-5, 1e-5, 1e-5), V(1e-4, 0, 0), V(0, 1e-4, 0), V(0, 0, 1e-4), V(3e-4, -2e-4, 1e-4)):
                    sa2 = sa.copy()
                    sa2.translate(d_)
                    v2 = overlap_volume(sa2, sb)
                    if v2 > 0.01:
                        L(f"    불리언 재계산 ({d_.Length:.0e} mm 이동): {a} x {b} 0 -> {v2:.3f} mm3")
                        vol = v2
                        break
            if e:
                scr = a if b in ITEMS[a]['engage'] else b
                area = math.pi / 4 * (e['d'] ** 2 - (e['d0'] ** 2 if e['d0'] else 0))
                eng.append(dict(screw=scr, target=b if scr == a else a, overlap=round(vol, 3),
                                expected=round(area * e['L'], 3), length_est=round(vol / area, 2) if area else None,
                                design_L=e['L'], note=e.get('note', ''), info=bool(e.get('info'))))
            elif vol > 1e-3:
                fk = FIT_OK.get(frozenset((a, b)))
                if fk and vol <= fk[0]:
                    fits.append(dict(a=a, b=b, volume=round(vol, 2), limit=round(fk[0], 1), note=fk[1]))
                else:
                    inter.append(dict(a=a, b=b, volume=round(vol, 4)))
            else:
                contacts += 1
    L(f"  검사 대상 {len(names)}개 / 쌍 {len(names) * (len(names) - 1) // 2}개, {time.time() - t:.1f}s")
    L(f"  간섭(의도하지 않은 겹침): {len(inter)}건")
    for r in inter:
        L(f"    !! {r['a']} x {r['b']}: {r['volume']} mm3")
    L(f"  면 접촉/근접(bbox 겹침, 공통 부피 0): {contacts}쌍")
    for r in fits:
        L(f"  의도한 끼워맞춤: {r['a']} x {r['b']} 겹침 {r['volume']} mm3 (상한 {r['limit']}) - {r['note']}")
    chk['fits_expected'] = len(fits) == len(FIT_OK) and all(r['volume'] > 0.2 * r['limit'] for r in fits)
    bad_eng = [r for r in eng if not r['info'] and abs(r['overlap'] - r['expected']) > max(0.05 * r['expected'], 0.3)]
    L(f"  나사 물림 {len(eng)}건, 설계 물림 길이와 다른 것 {len(bad_eng)}건")
    for r in eng:
        if r['screw'].endswith('_1') or r in bad_eng:
            L(f"    {r['screw']} -> {r['target']}: 겹침 {r['overlap']} (기대 {r['expected']}) 추정 물림 {r['length_est']} / 설계 {r['design_L']} {r['note']}")
    out['interference'] = inter
    out['engagement'] = eng
    out['engagement_mismatch'] = bad_eng
    out['contacts'] = contacts
    out['fits'] = fits

    # ---- 주요 간격 ----
    L('\n[V5] 주요 간격 (exact = distToShape, bbox(하한) = 면이 많아 bbox 거리 사용)')
    gaps = OrderedDict()

    def gap(label, a, b, max_faces=300):
        sa = shapes[a] if isinstance(a, str) else a
        sb = shapes[b] if isinstance(b, str) else b
        d, how = min_dist(sa, sb, max_faces)
        gaps[label] = dict(gap=round(d, 3), method=how)
        L(f"  {label}: {d:.3f} mm ({how})")

    mn = list(motors)
    gap('모터 L1-L2', 'Motor_L1', 'Motor_L2'); gap('모터 L2-L3', 'Motor_L2', 'Motor_L3')
    gap('모터 R1-R2', 'Motor_R1', 'Motor_R2'); gap('모터 R2-R3', 'Motor_R2', 'Motor_R3')
    gap('모터 L2-R2 (좌우)', 'Motor_L2', 'Motor_R2')
    plate_c = Part.makeCompound([shapes['BasePlate_Front'], shapes['BasePlate_Rear']])
    gap('모터(전체)-하판 (직접 접촉 -> 0)', Part.makeCompound([shapes[n] for n in mn]), plate_c)
    gap('SideWall_L-Motor_L2 (벽은 하판 위, 모터는 아래)', 'SideWall_L', 'Motor_L2')
    gap('SideWall_L-Jetson_Clamp_FL', 'SideWall_L', 'Jetson_Clamp_FL')
    gap('SideWall_R-Jetson_Clamp_FR', 'SideWall_R', 'Jetson_Clamp_FR')
    gap('SideWall_R-OpenCR_Top', 'SideWall_R', 'OpenCR_Top')
    gap('SideWall_L-Battery_1', 'SideWall_L', 'Battery_1')
    gap('SideWall_L-M25 나사 (최근접)', 'SideWall_L', Part.makeCompound([shapes[n] for n in shapes if n.startswith('M25x8_SHCS_L')]))
    gap('모터 L2-OpenCR_Bottom', 'Motor_L2', 'OpenCR_Bottom'); gap('모터 R2-OpenCR_Bottom', 'Motor_R2', 'OpenCR_Bottom')
    gap('모터 L1-TFmini', 'Motor_L1', 'TFmini_Front'); gap('모터 R1-TFmini', 'Motor_R1', 'TFmini_Front')
    gap('TFmini 브래킷-OpenCR_Bottom', 'Lidar_Bracket', 'OpenCR_Bottom')
    gap('Jetson-Battery_1', 'Jetson_Top', 'Battery_1', 3000)
    gap('Battery_1-Battery_2', 'Battery_1', 'Battery_2')
    gap('Battery_2-OpenCR_Top', 'Battery_2', 'OpenCR_Top')
    for cn in ('RL', 'RR', 'FL', 'FR'):
        gap(f'Jetson-Jetson_Clamp_{cn}', 'Jetson_Top', f'Jetson_Clamp_{cn}', 3000)
    wsh = {m['tag']: m['wheel'].Shape for m in motors.values()}
    gap('바퀴 L1-L2', wsh['L1'], wsh['L2']); gap('바퀴 L2-L3', wsh['L2'], wsh['L3'])
    gap('바퀴 L1-하판', wsh['L1'], plate_c)
    gap('바퀴 R1-TFmini', wsh['R1'], 'TFmini_Front')
    gap('바퀴 R2-Motor_R2 (혼 Ø8 허브 윗면에 앉음 -> 0)', wsh['R2'], 'Motor_R2')
    gap('Profile_R-SideWall_R', 'Profile_R', 'SideWall_R')
    col_r = holes['collars']['R'].Shape
    gap('Profile_Collar_R-SideWall_R', col_r, 'SideWall_R')
    gap('Profile_Collar_R-Jetson_Clamp_RR', col_r, 'Jetson_Clamp_RR')
    gap('Profile_R-바퀴 R3', 'Profile_R', wsh['R3'])
    gap('Profile_Collar_R-바퀴 R3', col_r, wsh['R3'])
    gap('M5x20 머리 R-Motor_R3', 'M5x20_SHCS_Profile_R', 'Motor_R3')
    gap('Profile_Collar_R-Profile_R (끼움 틈)', col_r, 'Profile_R')
    gap('SideWall_R(버팀벽)-바퀴 R1', 'SideWall_R', wsh['R1'])
    gap('SideWall_R(버팀벽)-M25 나사 (최근접)', 'SideWall_R', Part.makeCompound([shapes[n] for n in shapes if n.startswith('M25x8_SHCS_R')]))
    top_c = Part.makeCompound([shapes['TopPlate_Front'], shapes['TopPlate_Rear']])
    gap('윗판-Jetson (윗면 위 공간)', top_c, 'Jetson_Top', 3000)
    gap('윗판-OpenCR_Top', top_c, 'OpenCR_Top')
    gap('윗판-Battery_Strap_2a', top_c, 'Battery_Strap_2a')
    gap('윗판-Profile_R (관통 틈)', shapes['TopPlate_Rear'], 'Profile_R')
    gap('D435_Front-Profile_Cross', 'D435_Front', 'Profile_Cross')
    gap('D435_Rear-Profile_Cross', 'D435_Rear', 'Profile_Cross')
    gap('D435_Front-Profile_R', 'D435_Front', 'Profile_R')
    gap('D435_Rear-Profile_R', 'D435_Rear', 'Profile_R')
    gap('RealSense_Bracket-Corner_Bracket_L', 'RealSense_Bracket', 'Corner_Bracket_L')
    gap('RealSense_Bracket-Corner_Bracket_R', 'RealSense_Bracket', 'Corner_Bracket_R')
    gap('RealSense_Bracket-TopPlate_Rear (퍽 컵)', 'RealSense_Bracket', 'TopPlate_Rear', 3000)
    gap('LDS03_Front-OpenCR_Top', 'LDS03_Front', 'OpenCR_Top')
    gap('LDS03_Rear-Jetson_Top (bbox)', 'LDS03_Rear', 'Jetson_Top', 300)
    rb_ = shapes['D435_Rear'].BoundBox
    L(f"  D435_Rear 뒤 끝 Y {rb_.YMin:.2f} -> 하판 뒤 가장자리보다 {-P.PlateL / 2 - rb_.YMin:.2f} mm 뒤, 맨 위 Z {max(shapes[n].BoundBox.ZMax for n in ('D435_Front', 'D435_Rear', 'RealSense_Bracket')):.2f}")
    cb_ = col_r.BoundBox
    gaps['Profile_Collar_R-하판 옆·뒤 가장자리'] = dict(gap=round(min(P.PlateW / 2 - cb_.XMax, cb_.YMin + P.PlateL / 2), 3), method='bbox')
    L(f"  Profile_Collar_R-하판 옆 가장자리 {P.PlateW / 2 - cb_.XMax:.3f}, 뒤 가장자리 {cb_.YMin + P.PlateL / 2:.3f} mm")
    # RM-X52: 회전부(맨 아래 서보 혼 위 전부) ~ 홀더, 팔 ~ 카메라·프로파일, 요축 360° 회전, 바닥 닿는 범위
    AD = ctx['arm']
    # 회전부 = 팔 (맨 아래 서보 혼 위) + 집게 카메라·브래킷·나사 ([11e]) + 손목 롤 모터·RW-01·나사 ([11f]), 팔과 같이 돎
    rot_w = [s.transformed(AD.M, True) for s in AD.rot] + [shapes[n] for n in AD.mounted]
    rot_c = Part.makeCompound(rot_w)
    hold_top = shapes['TopPlate_Front'].BoundBox.ZMax
    gaps['RM-X52 회전부 최저점 ~ 홀더 윗면'] = dict(gap=round(rot_c.BoundBox.ZMin - hold_top, 3), method='bbox (높이)')
    L(f"  RM-X52 회전부 최저점 Z {rot_c.BoundBox.ZMin:.2f} ~ 홀더 윗면 Z {hold_top:.2f}: {rot_c.BoundBox.ZMin - hold_top:.2f} mm (요 회전과 무관)")
    gap('RM-X52 (홈) - D435_Front', 'Arm_RMX52', 'D435_Front')
    gap('RM-X52 (홈) - Profile_Cross', 'Arm_RMX52', 'Profile_Cross')
    gap('RM-X52 (홈) - Profile_L', 'Arm_RMX52', 'Profile_L')
    ac = V(P.ArmX, P.ArmY, 0)
    others = {n: s for n, s in shapes.items() if ITEMS[n]['cat'] != 'arm' and not n.startswith('M25x6_SHCS_Arm') and n not in AD.mounted}
    def sweep_hits(deg):
        rm = App.Matrix()
        rm.move(ac * -1)
        rm.rotateZ(math.radians(deg))
        rm.move(ac)
        rc = rot_c.transformed(rm, True)
        hs = []
        for n, s in others.items():
            if rc.BoundBox.intersect(s.BoundBox):
                v = overlap_volume(rc, s)
                if v > 1e-3:
                    hs.append((n, round(v, 2)))
        return hs
    stp = ARM['sweep_step']
    nstep = int(round(360 / stp))
    coarse = {k * stp: sweep_hits(k * stp) for k in range(nstep)}
    sweep = [dict(yaw=a, part=n, volume=v) for a, hs in coarse.items() for n, v in hs]
    # 자유 회전 범위 (1° 간격): 양쪽으로 처음 닿는 거친 각도 바로 앞에서부터 찾음
    yaw_free = {}
    for sgn in (1, -1):
        first = next((m for m in range(1, nstep // 2 + 1) if coarse[(sgn * m * stp) % 360]), None)
        if first is None:
            yaw_free[sgn] = 180.0
            continue
        a = (first - 1) * stp
        while a + 1 < first * stp and not sweep_hits(sgn * (a + 1)):
            a += 1
        yaw_free[sgn] = a
    chk['arm_yaw_home_pose_free_pm90'] = min(yaw_free.values()) >= 90
    L(f"  RM-X52 홈 자세 요축 회전 {nstep}개 각도 ({stp:g}° 간격, 회전부만): 닿는 각도 {sweep[:6]}")
    L(f"  -> 홈 자세로 돌릴 수 있는 범위 (1° 간격): 왼쪽 +{yaw_free[1]:g}° / 오른쪽 -{yaw_free[-1]:g}° (그 너머는 "
      f"{sorted({r['part'] for r in sweep})} 에 닿음). 앞쪽 ±90° 는 비어 있음: {chk['arm_yaw_home_pose_free_pm90']}")
    zv = [zd['obj'].Shape for zd in ZONES if zd['obj'].Name == 'Zone_D435_Front_FOV'][0]
    fov_arm = overlap_volume(Part.makeCompound(rot_w + [AD.base.transformed(AD.M, True)]), zv)
    L(f"  앞 D435 깊이 시야 안의 팔·집게 카메라 부피 (홈 자세) {fov_arm:.0f} mm3 - 집기 작업을 보는 것은 의도 (시야 검사에서 팔 제외)")
    j2w = AD.M.multVec(AD.J2)
    h2 = j2w.z - (ev(ctx['MZ']) - P.WheelD / 2)
    l23 = math.hypot(AD.J3.x - AD.J2.x, AD.J3.y - AD.J2.y)
    l34, ltip = AD.J4.x - AD.J3.x, AD.tip_x - AD.J4.x
    dz_ = ltip - h2
    rmax = math.sqrt((l23 + l34) ** 2 - dz_ ** 2) if abs(dz_) < l23 + l34 else 0.0
    L(f"  J2 축 지면 위 {h2:.1f} mm, 링크 {l23:.1f} + {l34:g}, J4 ~ 집게 끝 {ltip:.1f}: 집게를 수직 아래로 내리면 J2 앞 {rmax:.0f} mm "
      f"(차체 앞 끝에서 {j2w.y + rmax - P.PlateL / 2:.0f} mm 앞)까지 바닥에 닿음 (바퀴 Ø{P.WheelD:g} 가정)")
    out['arm'] = dict(rot_min_z_above_holder=round(rot_c.BoundBox.ZMin - hold_top, 3), yaw_sweep_hits=sweep,
                      yaw_free_deg={'left_plus': yaw_free[1], 'right_minus': yaw_free[-1]},
                      d435_front_fov_arm_mm3=round(fov_arm, 1), j2_above_ground=round(h2, 1),
                      floor_reach_from_front_edge=round(j2w.y + rmax - P.PlateL / 2, 1))
    out['gaps'] = gaps
    # 바퀴는 실제 부품 (사용자 STL 치수 솔리드) 이라 [V4] 간섭·나사 물림 검사에 들어 있음
    # 지상고
    P = NS()
    shaft_z = ev(ctx['MZ'])
    ground = shaft_z - P.WheelD / 2
    body_ = [n for n in shapes if ITEMS[n]['cat'] != 'wheel' and '_SHCS_Wheel_' not in n]     # 지상고 = 바퀴·바퀴 나사를 뺀 최저점
    lowest = min(shapes[n].BoundBox.ZMin for n in body_)
    low_name = min(body_, key=lambda n: shapes[n].BoundBox.ZMin)
    L(f"  출력축 높이 Z={shaft_z:.2f}, 바퀴 Ø{P.WheelD:g} (사용자 STL) 지면 Z={ground:.2f}, 최저점 {low_name} Z={lowest:.2f} -> 지상고 {lowest - ground:.2f} mm")
    conn_low = lowest - 15
    need_d = 2 * (shaft_z - conn_low + 5)
    L(f"  모터 아래쪽 커넥터 플러그+굽힘 15 mm 고려 최저 Z={conn_low:.2f} -> 지면까지 {conn_low - ground:.2f} mm "
      f"(5 mm 여유에 필요한 바퀴 지름 >= {need_d:.1f} mm)")
    pitch_max = P.MotorPitch - 5
    L(f"  인접 바퀴 간섭 없는 최대 바퀴 지름 (틈 5) = {pitch_max:.1f} mm, 바퀴-하판 틈 = HornOutset {P.HornOutset:g} mm")
    out['ground'] = dict(shaft_z=shaft_z, ground_z=ground, lowest=lowest, lowest_part=low_name, clearance=lowest - ground,
                         connector_plug_above_ground=conn_low - ground, wheel_d_min_for_connector=need_d, wheel_d_max_for_pitch=pitch_max)

    # ---- 여유 공간 ----
    L('\n[V6] 여유 공간 (접근·배기·시야) - 실제 부품이 침범하는지')
    zres = []
    for zd in ZONES:
        zs = zd['obj'].Shape
        hits = []
        for n, s in shapes.items():
            if n in zd['owners']:
                continue
            if zs.BoundBox.intersect(s.BoundBox):
                v = overlap_volume(zs, s)
                if v > 1e-3:
                    hits.append((n, round(v, 2)))
        ok = (not hits) if zd['expect'] == 'free' else True
        zres.append(dict(zone=zd['obj'].Name, desc=zd['desc'], expect=zd['expect'], hits=hits, ok=ok))
        L(f"  {'OK ' if ok else 'NG '} {zd['obj'].Name}: {'비어 있음' if not hits else hits}  ({zd['desc']})")
    out['zones'] = zres
    # 시야: 지면과 만나는 거리
    rows = []
    for nm, (z, ang) in fovs.items():
        zc = ev('-Params.PlateT') + ctx['tf_zc']
        r0 = TFMINI['H'] / 2
        dist = (zc - r0 - ground) / math.tan(math.radians(ang / 2))
        rows.append(dict(cone=nm, full_angle=ang, ground_hit_mm=round(dist, 1)))
        L(f"  TFmini 시야 전각 {ang}° 아래 가장자리가 지면(Ø{P.WheelD:g} 가정)에 닿는 거리 ≈ {dist:.0f} mm (센서 수평 장착 시)")
        top_clear = (ev('-Params.PlateT') - (zc + r0 + P.LidarRecess * math.tan(math.radians(ang / 2))))
        L(f"    하판 앞 가장자리 위치에서 시야 위쪽 가장자리 ~ 하판 아랫면 여유 {top_clear:.2f} mm")
    out['fov'] = rows
    # D435 x2: 35° 아래로 기운 깊이 시야가 바닥·차체와 만나는 곳 (깊이 원점 = 왼쪽 IR, 가로 가운데 세로면 기준)
    dv = OrderedDict()
    deck_z = P.WallH + P.PlateT
    for nm_ in ('D435_Front', 'D435_Rear'):
        pl_ = ITEMS[nm_]['obj'].Placement
        org = pl_.multVec(V(-D435['ir_left'], D435['front'] - D435['zero_to_front'], D435['h'] / 2))
        fw_ = pl_.Rotation.multVec(YA)
        sg_ = 1 if fw_.y > 0 else -1
        tilt = math.degrees(math.asin(-fw_.z))
        lo, hi = tilt + D435['fov_v'] / 2, tilt - D435['fov_v'] / 2
        h_ = org.z - ground
        near = h_ / math.tan(math.radians(lo))
        far = h_ / math.tan(math.radians(hi)) if hi > 0 else float('inf')
        edge = P.PlateL / 2 - sg_ * org.y                           # 깊이 원점 ~ 하판 앞(뒤) 끝 (수평)
        deck_ang = math.degrees(math.atan2(org.z - deck_z, edge))  # 윗판 앞(뒤) 끝이 보이는 각도 (수평 아래)
        deck_rows = max(0.0, lo - deck_ang) if sg_ > 0 else 0.0     # 뒤 카메라 쪽은 차체가 렌즈 뒤에 있음
        dv[nm_] = dict(origin=[round(org.x, 2), round(org.y, 2), round(org.z, 2)], axis=[round(fw_.x, 4), round(fw_.y, 4), round(fw_.z, 4)],
                       tilt_deg=round(tilt, 2), height_above_ground=round(h_, 1), floor_near_mm=round(near, 1), floor_far_mm=round(far, 1),
                       floor_near_past_plate_edge=round(near - edge, 1), deck_edge_deg=round(deck_ang, 2), deck_in_view_deg=round(deck_rows, 2))
        L(f"  {nm_} 깊이 원점 ({org.x:.1f}, {org.y:.1f}, {org.z:.1f}) 지면 위 {h_:.0f}, 광축 수평 아래 {tilt:.1f}° (세로 시야 {hi:.0f}° ~ {lo:.0f}°) -> "
          f"가운데 세로선에서 바닥이 보이는 곳: 수평 {near:.0f} ~ {far:.0f} mm (하판 {'앞' if sg_ > 0 else '뒤'} 끝에서 {near - edge:.0f} mm 부터)"
          + (f", 윗판 앞 끝 (Z {deck_z:g}) 은 수평 아래 {deck_ang:.1f}° -> 화면 맨 아래 {deck_rows:.1f}° 에 보임" if sg_ > 0 else ''))
    zf_ = [zd['obj'].Shape for zd in ZONES if zd['obj'].Name == 'Zone_D435_Front_FOV'][0]
    sv_ = {n_: round(overlap_volume(zf_, shapes[n_]), 1) for n_ in RS_SELF_VIEW}
    dv['D435_Front']['self_view_mm3'] = sv_
    L(f"  앞 D435 시야 맨 아래에 들어오는 차체 (의도: 35° 아래 시야, 시야 검사에서 제외): {sv_} mm3")
    out['d435_view'] = dv
    # LDS-03 스캔면: 지면 위 높이, 벽 끝이 만드는 시야 (벽 안쪽 면 X = WallInnerX, 윗판 끝 Y)
    lv = OrderedDict()
    for nm_, sd_ in ctx['lds']['scan'].items():
        c_ = sd_['c']
        edge_ = P.PlateL / 2 - abs(c_[1])
        half_ = math.degrees(math.atan2(P.WallInnerX, edge_))
        lv[nm_] = dict(center=c_, height_above_ground=round(c_[2] - ground, 1), open_half_deg=round(half_, 1), blind_side_deg=round(2 * (90 - half_), 1))
        L(f"  {nm_} 스캔면 Z {c_[2]:.1f} (지면 위 {c_[2] - ground:.0f} mm), 벽 끝까지 보이는 각 ±{half_:.1f}° ({2 * half_:.0f}°) -> "
          f"두 라이다 합쳐도 옆 사각 {2 * (90 - half_):.1f}° 씩 (벽 높이 {P.WallH:g} 안에 스캔면)")
    out['lds03_view'] = lv

    # ---- 나사 길이 ----
    L('\n[V7] 나사 체결 길이 검토')
    O = OPENCR
    L(f"  PH M3x8 (OpenCR): 보드 {O['T']} + 스페이서 암나사 물림 {8.0 - O['T']:.1f} mm (스페이서 몸통 {STANDOFF_L:g} -> 나사 끝과 스페이서 끝 "
      f"{STANDOFF_L - (8.0 - O['T']):.1f} mm 여유). 하판 9 mm 를 PH M3x8 로 관통 고정하는 것은 불가 -> 스페이서 수나사(6)를 하판 탭에 체결")
    L(f"  하판 탭 깊이 {TAP_DEPTH:g} (남은 두께 {9 - TAP_DEPTH:g}), 스페이서 수나사 {STANDOFF_STUD:g} -> 바닥 여유 {TAP_DEPTH - STANDOFF_STUD:g}")
    L(f"  M2.5x{MOTOR_SCREW_L:g} 렌치볼트 (모터 직접): 하판 9 - 카운터보어 {MOTOR_CB_H:g} = 체결 두께 {9 - MOTOR_CB_H:g} -> XM430 측면 탭 물림 "
      f"{MOTOR_SCREW_L - (9 - MOTOR_CB_H):g} mm (도면 DP3.0 max -> 바닥 여유 {3 - (MOTOR_SCREW_L - (9 - MOTOR_CB_H)):g}), 머리 윗면은 하판 윗면보다 "
      f"{MOTOR_CB_H - M25_SHCS['k']:g} mm 아래")
    L(f"  M3x{WALL_SCREW_L:g} 렌치볼트 (벽 뒤 끝): 하판 9 - 카운터보어 {WALL_CB_H:g} = {9 - WALL_CB_H:.1f} -> 벽 판 인서트 쪽 {WALL_SCREW_L - (9 - WALL_CB_H):.1f} mm "
      f"(구멍 깊이 {WALL_TAP_DEPTH:g} -> 여유 {WALL_TAP_DEPTH - (WALL_SCREW_L - (9 - WALL_CB_H)):.1f}, 인서트 물림 {INS['L']:g}), 벽당 아래·위 1개씩")
    L(f"  M3x8 (클램프 탭 {JCLAMP['tab_h']:g} / 라이다 플랜지 3): 하판 인서트 물림 4 / 4 mm. 배터리 크래들은 하판과 한 몸 (나사 없음)")
    L(f"  PH M3x8 (상단 OpenCR): 보드 {OPENCR['T']} -> 하판 일체 기둥(Ø{OCR_BOSS['d']:g} x {STANDOFF_L:g}) 위 인서트 물림 4")
    L(f"  M2x6 (TFmini): 브래킷 3 -> 센서 탭 물림 3 mm (탭 깊이 4)")
    L(f"  M5x{PROFILE_SCREW_L:g} (프로파일, 1개씩): 하판 9 관통 -> 프로파일 중심 구멍 M5 탭 물림 {PROFILE_SCREW_L - 9:g} mm "
      f"(큰 와셔 1.2 를 넣으면 {PROFILE_SCREW_L - 9 - 1.2:g}. 탭 깊이 13 이상 권장, 머리는 하판 아랫면 아래로 {M5_SHCS['k']:g} 돌출)")
    L(f"  M3x{WALL_SCREW_L:g} (버팀벽 발): 하판 아래 -> 아래 발 인서트 / 윗판 위 -> 위 발 인서트, 나사 끝이 발({BT['foot_t']:g}) 안에서 끝남 "
      f"(들어간 길이 {WALL_SCREW_L - (9 - WALL_CB_H):g}, 인서트 물림 {INS['L']:g})")
    L(f"  M3x{LDSM['screw_L']:g} (LDS-03 브래킷, 기존 윗판 나사 6개 대신): 막대 {LDSM['t_bar']:g} + 위치핀 {LDSM['boss_h']:g} (카운터보어 {WALL_CB_H:g} 안) + 윗판 남은 두께 "
      f"{P.PlateT - WALL_CB_H:g} -> 인서트 물림 {INS['L']:g}, 나사 끝 Z {P.WallH + P.PlateT + LDSM['t_bar'] - LDSM['screw_L']:g} (발 인서트 구멍 바닥 {P.WallH - 7:g}, 벽 뒤 끝 {P.WallH - WALL_TAP_DEPTH:g}). "
      f"라이다 귀 M2.5x{LDSM['ear_screw_L']:g}: 귀 {LDS['ear_t']:g} + 아래 판 {LDSM['t_low']:g} -> 너트 (아래 판 윗면 홈), 끝 = 윗판 아랫면")
    AD = ctx['arm']
    L(f"  M2.5x{ARM['screw_L']:g} (RM-X52 홀더): 귀판·뒤 벽 바깥 면 ~ 서보 면 {ARM['wall']:g} (패드 {ARM['fit'] - ARM['pad_gap']:g} + 조립 틈 {ARM['pad_gap']:g}) -> 맨 아래 XM430 탭 물림 {ctx['arm_engage']:g} mm "
      f"(탭 깊이 {AD.tap_depth:g} -> 바닥 여유 {AD.tap_depth - ctx['arm_engage']:g}). M2.5x8 은 탭 바닥에 닿음")
    P = NS()
    out['mass'] = mass_properties(ITEMS, shapes, ground, P.PlateW / 2 + P.HornOutset + WHEEL['center'], P.MotorPitch, ctx['extra'],
                                  arm=dict(name=AD.link.Name, cg=AD.M.multVec(AD.cg),
                                           pose=lambda yaw, ext, pl, extra=(): arm_pose_points(AD, yaw, ext, pl, extra),
                                           mounted=set(AD.mounted), to_local=AD.M.inverse(), reach_extra=getattr(AD, 'reach_extra', 0.0)))
    # ---- 출력 크기 ----
    L(f'\n[V9] 3D 프린팅 크기 (베드 {PRINT_BED:g} x {PRINT_BED:g} x {PRINT_BED:g}, 권장 자세에서 베드 평면 회전 최적)')
    fit_rows = []
    for n, v in ITEMS.items():
        if v['cat'] not in ('plate', 'wall', 'bracket') or n.startswith('Battery_Strap'):
            continue
        up, how = next(((u_, h_) for pre, u_, h_ in PRINT_UP if n.startswith(pre)), ('z', '바닥을 베드에'))
        r = print_fit(shapes[n], up)
        r.update(name=n, up=up, how=how)
        fit_rows.append(r)
        L(f"  {'OK ' if r['fits'] else 'NG '} {n}: 위 = {up.upper()} ({how}), 베드 위 {r['ex']:.1f} x {r['ey']:.1f} (회전 {r['theta']:g}°), "
          f"높이 {r['height']:.1f}, 여유 {r['margin']:.1f}")
    out['print_fit'] = fit_rows
    chk['print_fit_all'] = all(r['fits'] for r in fit_rows)
    L(f"  출력 부품 {len(fit_rows)}개, 모두 들어감: {chk['print_fit_all']}, 최소 여유 {min(r['margin'] for r in fit_rows):.1f} mm")
    all_ok = all(chk.values()) and all(ori.values()) and not inter and not bad_eng and all(r['ok'] for r in zres) \
        and max(al.values()) < 1e-3 and dmin >= 1.0 and clr['motor_cbore_edge_to_wall'] > 0 \
        and clr['motor_screw_axis_to_wall'] >= TOOL_D / 2
    L(f"\n  >>> 자동 검사 종합: {'모두 통과' if all_ok else '확인 필요 항목 있음'}")
    out['all_ok'] = all_ok
    rep('verify', out)
    # 부품 배치 표
    place = []
    for n, v in ITEMS.items():
        if v['cat'] == 'fastener':
            continue
        b = shapes[n].BoundBox
        place.append(dict(name=v['obj'].Label, cat=v['cat'], status=v['status'], bbox=bbd(b)))
    rep('placement', place)
    return out


def arm_pose_points(A, yaw_deg, extended, payload_g, extra=()):
    """RM-X52 질량점 [(g, 월드 위치)]. yaw_deg: 요축 회전 (+ = 왼쪽), extended: J2-J3-J4 를 앞으로 수평으로 폄,
    payload_g: 짐 (펼친 자세는 J2 에서 ARM['reach'] 앞, 홈 자세는 집게 끝 30 안쪽)
    extra: 팔에 붙은 질량 [(g, STEP 위치, 링크 번호)] (집게 카메라·브래킷·나사 = 링크 4)"""
    alpha = math.degrees(math.atan2(A.J3.y - A.J2.y, A.J3.x - A.J2.x))
    r2, r3, ry = App.Rotation(ZA, -alpha), App.Rotation(ZA, alpha), App.Rotation(YA, yaw_deg)
    j3n = A.J2 + r2.multVec(A.J3 - A.J2)
    pts = list(A.pts) + list(extra)
    if payload_g:
        pts.append((payload_g, V(A.J2.x + ARM['reach'] + getattr(A, 'reach_extra', 0.0), A.J2.y, 0) if extended else V(A.tip_x - 30, A.J4.y, 0), -1))
    out = []
    for m, c, g in pts:
        p = V(c)
        if extended and g >= 2:
            p = A.J2 + r2.multVec(p - A.J2)
            if g >= 3:
                p = j3n + r3.multVec(p - j3n)
        if g != 0:
            p = ry.multVec(p)
        out.append((m, A.M.multVec(p)))
    return out


def mass_properties(ITEMS, shapes, ground_z, track_half, pitch, extra, arm=None):
    """부품별 질량 -> 전체 무게, 무게중심, 바퀴 하중(선형 분포 가정), 정적 전복각.
    구매 부품은 공식 질량을 형상 중심(부피 중심)에 둔다. 프린팅 부품(PLA)은 채움 100%(상한)와 추정(외벽 + 채움) 두 경우.
    extra: 모델에 없는 질량 [(이름, g, 위치)] (2026-10-22 팀원 D435 브래킷이 형상으로 들어와 지금은 없음)
    arm: RM-X52 (공식 0.70 kg 을 서보·부품 질량 분포의 무게중심에 둠) + 자세별 전복각 (pose(yaw, 펼침, 짐) -> 질량점)"""
    L(f'\n[V8] 무게·무게중심 (배선 제외, 바퀴 {WHEEL["mass_g"]:g} g x 6 포함, 프린팅 부품 = PLA {DENS["pla"]} g/cm³)')

    def centroid(sh):
        tot, cx, cy, cz = 0.0, 0.0, 0.0, 0.0
        for so in sh.Solids:
            v = abs(so.Volume)
            c = so.CenterOfMass
            tot += v
            cx, cy, cz = cx + c.x * v, cy + c.y * v, cz + c.z * v
        return V(cx / tot, cy / tot, cz / tot), tot

    def pla_g(sh, vol, case):
        if case == 'full':
            return vol / 1000 * DENS['pla']
        shell = min(vol, sh.Area * PRINT_SHELL)
        return (shell + PRINT_INFILL * (vol - shell)) / 1000 * DENS['pla']

    groups = OrderedDict([('plate', '하판·윗판 4조각 (PLA)'), ('wall', '좌우 벽 x2 (PLA)'), ('printed', '프린팅 브래킷·클립 (PLA)'),
                          ('motor', '모터 XM430 x6'), ('profile', '2020 프로파일 x3'), ('camera', f'D435 x2 ({CATALOG_G["camera"]:g} g 사용자)'),
                          ('battery', '배터리 LB-012 x2'), ('jetson', 'Jetson Orin Nano 키트'), ('board', 'OpenCR x2'),
                          ('sensor', 'TFmini Plus'), ('strap', '벨크로 스트랩'), ('fastener', '나사·인서트·스페이서'),
                          ('arm', 'RM-X52 매니퓰레이터'), ('gripcam', '집게 카메라 UC-684 (무게 가정)'), ('rollmotor', '손목 롤 모터 XM430-W350-T'),
                          ('wheel', f'바퀴 x6 (사용자 {WHEEL["mass_g"]:g} g)'), ('lidar', 'LDS-03 x2 (42 g 공식)')])
    cases = [k for k, _ in PRINT_CASES]
    base = []
    for n, v in ITEMS.items():
        cat, sh = v['cat'], shapes[n]
        c, vol = centroid(sh)
        if cat == 'arm':
            m, g, c = {k: CATALOG_G['arm'] for k in cases}, 'arm', arm['cg']
        elif cat in CATALOG_G:
            m, g = {k: CATALOG_G[cat] for k in cases}, cat
        elif cat == 'profile':
            bb = sh.BoundBox
            m, g = {k: PROF['kg_m'] * max(bb.XLength, bb.YLength, bb.ZLength) for k in cases}, 'profile'
        elif cat in ('plate', 'wall') or (cat == 'bracket' and not n.startswith('Battery_Strap')):
            m, g = {k: pla_g(sh, vol, k) for k in cases}, ('printed' if cat == 'bracket' else cat)
            if n in PLA_SLICE_G:              # 출력 파일이 따로 있는 부품: 추정값 = 그 파일의 슬라이스 무게
                m['est'] = PLA_SLICE_G[n]
        elif cat == 'bracket':
            m, g = {k: vol / 1000 * DENS['nylon'] for k in cases}, 'strap'
        elif cat == 'purchased':
            m, g = {k: vol / 1000 * DENS['al6061'] for k in cases}, 'fastener'
        else:
            brass = n.startswith('Standoff') or cat == 'insert'
            m, g = {k: vol / 1000 * DENS['brass' if brass else 'steel'] for k in cases}, 'fastener'
        base.append(dict(name=n, group=g, mass=m, vol=vol, c=c))
    for nm, gm, pos in extra:
        base.append(dict(name=nm, group='camera', mass={k: gm for k in cases}, vol=0.0, c=pos))
    out = OrderedDict()
    raw = {}
    # 부품별 질량 (URDF 원천 데이터용): 이름 -> {est, full, 무게중심}
    out['items'] = OrderedDict((r['name'], dict(est=round(r['mass']['est'], 3), full=round(r['mass']['full'], 3),
                                                c=[round(r['c'].x, 3), round(r['c'].y, 3), round(r['c'].z, 3)], group=r['group']))
                               for r in base)

    def tips_of(cg, h):
        return dict(side_deg=round(math.degrees(math.atan((track_half - abs(cg.x)) / h)), 1),
                    front_deg=round(math.degrees(math.atan((pitch - cg.y) / h)), 1),
                    rear_deg=round(math.degrees(math.atan((pitch + cg.y) / h)), 1))
    for case, case_name in PRINT_CASES:
        tot_m, mx, my, mz = 0.0, 0.0, 0.0, 0.0
        gsum = OrderedDict((k, 0.0) for k in groups)
        for r in base:
            m = r['mass'][case]
            gsum[r['group']] += m
            tot_m += m
            mx, my, mz = mx + m * r['c'].x, my + m * r['c'].y, mz + m * r['c'].z
        cg = V(mx / tot_m, my / tot_m, mz / tot_m)
        h = cg.z - ground_z
        Wn = tot_m * 9.81e-3
        loads = OrderedDict()
        for side, sgn in (('L', -1), ('R', 1)):
            ws = Wn * (0.5 + sgn * cg.x / (2 * track_half))
            for idx, yi in ((1, pitch), (2, 0.0), (3, -pitch)):
                loads[f'{side}{idx}'] = round(ws / 3 + ws * cg.y * yi / (2 * pitch ** 2), 2)
        tip = tips_of(cg, h)
        raw[case] = (tot_m, cg)
        L(f"  [{case_name}] 합계 {tot_m:.0f} g ({Wn:.2f} N), 무게중심 ({cg.x:.2f}, {cg.y:.2f}, {cg.z:.2f}), 지면 위 높이 {h:.1f} mm")
        L('    ' + ', '.join(f"{groups[k]} {v_:.0f}" for k, v_ in gsum.items()))
        L(f"    바퀴 하중 N (좌우 3개 직선 배치, 타이어 강성 같음 가정): {dict(loads)}")
        L(f"    정적 전복각: 옆 {tip['side_deg']}°, 앞 {tip['front_deg']}°, 뒤 {tip['rear_deg']}° (바퀴 접지점 X ±{track_half:g}, Y ±{pitch:g})")
        out[case] = dict(case=case_name, total_g=round(tot_m, 1), cg=[round(cg.x, 2), round(cg.y, 2), round(cg.z, 2)],
                         cg_height_above_ground=round(h, 1), groups_g={groups[k]: round(v_, 1) for k, v_ in gsum.items()},
                         wheel_loads_N=loads, tip_deg=tip)
    if arm:
        L(f"  RM-X52 자세별 (홈 자세 무게중심 = 위 합계에 포함, 짐은 J2 에서 {ARM['reach'] + arm.get('reach_extra', 0.0):g} 앞 - 사양 도달 거리 {ARM['reach']:g} + 손목 롤 {arm.get('reach_extra', 0.0):g})")
        p0 = ARM['payloads']
        scen = [('홈 자세 (STEP), 앞', 0, False, 0), ('앞으로 수평 최대', 0, True, 0)] + \
            [(f'앞으로 수평 최대 + 짐 {p:g} g', 0, True, p) for p in p0] + \
            [(f'옆으로 수평 최대 + 짐 {p0[0]:g} g', 90, True, p0[0]), ('뒤로 수평 최대', 180, True, 0)]
        out['arm_scenarios'] = OrderedDict()
        for case, case_name in PRINT_CASES:
            tot_m, cg = raw[case]
            # 집게 카메라·브래킷·나사는 팔과 같이 움직임 (링크 4 = 집게)
            mnt = [r for r in base if r['name'] in arm.get('mounted', ())]
            mm_ = sum(r['mass'][case] for r in mnt)
            m0 = tot_m - CATALOG_G['arm'] - mm_
            c0 = (cg * tot_m - arm['cg'] * CATALOG_G['arm'] - sum((r['c'] * r['mass'][case] for r in mnt), V())) * (1.0 / m0)
            ext_pts = [(r['mass'][case], arm['to_local'].multVec(r['c']), 4) for r in mnt]
            rows = []
            for nm, yaw, ext, pl in scen:
                pts = [(m0, c0)] + arm['pose'](yaw, ext, pl, ext_pts)
                M_ = sum(m for m, _ in pts)
                c_ = sum((p_ * m for m, p_ in pts), V()) * (1.0 / M_)
                h_ = c_.z - ground_z
                t_ = tips_of(c_, h_)
                rows.append(dict(pose=nm, total_g=round(M_, 1), cg=[round(c_.x, 2), round(c_.y, 2), round(c_.z, 2)], h=round(h_, 1), **t_,
                                 front_tip_accel_g=round(math.tan(math.radians(t_['front_deg'])), 2),
                                 rear_tip_accel_g=round(math.tan(math.radians(t_['rear_deg'])), 2)))
                L(f"    [{case}] {nm:24s} {M_:5.0f} g  무게중심 ({c_.x:6.1f}, {c_.y:6.1f}) 높이 {h_:5.1f}  "
                  f"앞 {t_['front_deg']:4.1f}° ({rows[-1]['front_tip_accel_g']:.2f} g)  뒤 {t_['rear_deg']:4.1f}°  옆 {t_['side_deg']:4.1f}°")
            out['arm_scenarios'][case] = rows
    out['printed_parts_g'] = OrderedDict((r['name'], {k: round(r['mass'][k], 1) for k in cases}) for r in base
                                         if r['group'] in ('plate', 'wall', 'printed'))
    out['assumptions'] = dict(ground_z=ground_z, track_half=track_half, pitch=pitch, catalog_g=CATALOG_G, density=DENS,
                              print_shell=PRINT_SHELL, print_infill=PRINT_INFILL, extra=[(n_, g_) for n_, g_, _ in extra],
                              note='바퀴·배선·커넥터·T너트 제외. 구매 부품은 형상 부피 중심에 공식 질량')
    return out


# 출력 방향 (부품 이름 앞부분 -> 베드에서 위를 향하는 월드 축, 설명). 강도·서포트를 고려한 권장 자세
PRINT_UP = [('BasePlate', 'z', '아랫면을 베드에 (구멍은 모두 수직, 뒤 조각의 칼라는 위로 서포트 없이)'),
            ('TopPlate', 'z', '아랫면을 베드에 (뒤 조각 칼라·퍽 컵, 앞 조각 RM-X52 홀더는 위로 서포트 없이)'),
            ('SideWall_L', '-x', '안쪽 면을 베드에 눕히고 45° (버팀벽이 위로, 서포트 없음)'),
            ('SideWall_R', 'x', '안쪽 면을 베드에 눕히고 45° (버팀벽이 위로, 서포트 없음)'),
            ('Jetson_Clamp', 'z', '바닥을 베드에 (립 아래 서포트)'),
            ('Lidar_Bracket', '-z', '플랜지(윗면)를 베드에 뒤집어서 (서포트 없음)'),
            ('Corner_Bracket', 'y', '옆면(보강 면)을 베드에 (다리·보강·키가 모두 층과 나란, 서포트 없음)'),
            ('GripperCam_Bracket', 'x', '왼쪽(-X, 팔 홈 자세 기준) 귀판 바깥면을 베드에 눕혀서 (세로판·바닥 이음이 층 안, 위쪽 귀판 아래만 서포트)'),
            ('RW01_Roll_Bracket', '-y', '앞판 바깥면을 베드에 (날개 2장이 세워짐, 서포트 없음, 커넥터 창 윗변만 다리)'),
            ('RealSense_Bracket', '-x', '팀원 3MF 자세: 받침판 +X 끝 옆면을 베드에 (높이 60)'),
            ('LidarMount_F', '-y', '앞 턱 바깥면을 베드에 (막대·앞면 벽·아래 판이 세워짐, 서포트 없음)'),
            ('LidarMount_R', 'y', '뒤 턱 바깥면을 베드에 (막대·앞면 벽·아래 판이 세워짐, 서포트 없음)')]


def print_fit(shape, up):
    """베드 위 자세: up 축이 위. 베드 평면에서 0 ~ 90° 돌려 가며 최소 정사각 크기를 찾는다 (꼭짓점 + 곡선 이산점)."""
    pts = [v_.Point for v_ in shape.Vertexes]
    for e in shape.Edges:
        if not isinstance(e.Curve, Part.Line):
            try:
                pts += e.discretize(Distance=2.0)
            except Exception:
                pass
    if up in ('z', '-z'):
        uv = [(p_.x, p_.y) for p_ in pts]; hs = [p_.z for p_ in pts]
    elif up in ('x', '-x'):
        uv = [(p_.y, p_.z) for p_ in pts]; hs = [p_.x for p_ in pts]
    else:
        uv = [(p_.x, p_.z) for p_ in pts]; hs = [p_.y for p_ in pts]
    best = None
    for i in range(181):
        if best is not None and best[0] == 0.0 and max(best[1], best[2]) <= PRINT_BED:
            break                       # 돌리지 않고 들어가면 0° 로 안내
        th = math.radians(i * 0.5)
        c_, s_ = math.cos(th), math.sin(th)
        xs = [u * c_ - v * s_ for u, v in uv]
        ys = [u * s_ + v * c_ for u, v in uv]
        ex, ey = max(xs) - min(xs), max(ys) - min(ys)
        if best is None or max(ex, ey) < max(best[1], best[2]) - 1e-9:
            best = (i * 0.5, ex, ey)
    hgt = max(hs) - min(hs)
    return dict(theta=best[0], ex=round(best[1], 2), ey=round(best[2], 2), height=round(hgt, 2),
                margin=round(PRINT_BED - max(best[1], best[2], hgt), 2), fits=max(best[1], best[2], hgt) <= PRINT_BED)



def export_urdf_source(doc, ITEMS, res, ns):
    """../URDF/make_urdf.py 가 읽는 원천 데이터 (차체 좌표 mm, 홈 자세). 링크 배정·질량 (PLA 추정값)·관절 점·센서 위치.
    링크: base (차체 전부 + 팔 맨 아래 서보), wheel_<tag>, arm1 (요축 위), arm2, arm3, arm4 (J4 브래킷 + 롤 혼 나사),
    arm5 (롤: 롤 모터·RW-01·집게·집게 카메라). 손가락 2개는 make_urdf.py 가 집게 부품에서 나눔"""
    L('\n[U] URDF 원천 데이터 -> ' + os.path.realpath(URDF_SRC))
    AD, WR = ns.arm, ns.WR
    mitems = res['mass']['items']
    M = AD.M
    mv = lambda p: M.multVec(p)
    md = lambda d: M.multVec(d) - M.multVec(V())
    tl = lambda v: [round(v.x, 4), round(v.y, 4), round(v.z, 4)]
    wheel_of = {}
    for m in ns.motors.values():
        wheel_of[m['wheel'].Name] = m['tag']
    items = []
    for n, v in ITEMS.items():
        o = v['obj']
        if v['cat'] == 'arm':
            continue                                   # 팔은 아래 parts 로 (부품별)
        if n in ns.GC_NAMES:
            link = 'arm5'
        elif n in ns.WR_NAMES:
            link = 'arm4' if n.startswith('M2x3_SHCS_Roll_Horn') else 'arm5'
        elif n in wheel_of:
            link = f'wheel_{wheel_of[n]}'
        elif '_SHCS_Wheel_' in n:
            link = 'wheel_' + n.split('_SHCS_Wheel_')[1].split('_')[0]
        else:
            link = 'base'
        sh = Part.getShape(o, '', needSubElement=False, transform=True)
        col = list(o.ViewObject.ShapeColor[:3]) if hasattr(o.ViewObject, 'ShapeColor') else [0.6, 0.6, 0.6]
        mesh = doc.getObject(n + '_Mesh')
        items.append(dict(name=n, label=o.Label, type=o.TypeId, cat=v['cat'], link=link, mass_est=mitems[n]['est'], mass_full=mitems[n]['full'],
                          c=mitems[n]['c'], bbox=bbd(sh.BoundBox), color=[round(c_, 3) for c_ in col],
                          mesh_obj=mesh.Name if mesh else None))
    parts = []
    grip = set(WR['gripper_children'])
    for lab, sols in AD.arm_top.items():
        li = AD.link_of[lab]
        link = 'base' if li == 0 else ('arm5' if lab in grip else f'arm{li}')
        cmp_ = Part.makeCompound(sols).transformed(M, True)
        tot = sum(s_.Volume for s_ in sols)
        c = mv(sum((s_.CenterOfMass * s_.Volume for s_ in sols), V()) * (1.0 / tot))
        parts.append(dict(label=lab, obj=AD.child_obj[lab], link=link, mass=round(AD.part_mass[lab], 3), c=tl(c), bbox=bbd(cmp_.BoundBox)))
    stepY = V(0, 1, 0)
    link1_ymin = min(s_.BoundBox.YMin for lab, sols in AD.arm_top.items() if AD.link_of[lab] == 1 for s_ in sols)
    fr = [s_ for s_ in AD.arm_top['FR12_H104']]
    roll_face_x = max(s_.BoundBox.XMax for s_ in fr)
    rp = V(*WR['roll_axis']['point'])
    joints = dict(
        arm_matrix=[round(x, 9) for x in M.A],
        yaw=dict(p=tl(mv(V(0, link1_ymin, 0))), axis=tl(md(stepY))),
        j2=dict(p=tl(mv(AD.J2)), axis=tl(md(V(0, 0, 1)))), j3=dict(p=tl(mv(AD.J3)), axis=tl(md(V(0, 0, 1)))),
        j4=dict(p=tl(mv(AD.J4)), axis=tl(md(V(0, 0, 1)))),
        roll=dict(p=tl(mv(V(roll_face_x, rp.y, rp.z))), axis=tl(md(V(*WR['roll_axis']['dir'])))),
        wheels={m['tag']: dict(c=tl(m['wheel'].Placement.Base), axis=tl(V(m['sx'], 0, 0)), side='left' if m['sx'] < 0 else 'right',
                               idx=m['idx']) for m in ns.motors.values()})
    lf, ax = ns.lens
    sensors = dict(gripper_camera=dict(p=tl(lf), axis=tl(ax), parent='arm5', model='Arducam UC-684_B0201 (IMX291, M12 대각 120°)'))
    for nm_, co in ns.cams.items():                  # 깊이 원점 (왼쪽 IR, 앞 유리 뒤 4.3) + 광축 + 카메라 위 (팀원 브래킷 35° 아래)
        pl_ = co.Placement
        org = pl_.multVec(V(-D435['ir_left'], D435['front'] - D435['zero_to_front'], D435['h'] / 2))
        sensors[nm_.lower()] = dict(p=tl(org), axis=tl(pl_.Rotation.multVec(YA)), up=tl(pl_.Rotation.multVec(ZA)), parent='base',
                                    body_center=tl(pl_.multVec(V(0, (D435['front'] - D435['back']) / 2, D435['h'] / 2))),
                                    model=f'Intel RealSense D435 (깊이 원점 = 왼쪽 IR, 팀원 브래킷 수평 아래 {RS["tilt"]:g}°)')
    for nm_, sd_ in ns.lds['scan'].items():           # LDS-03: 스캔 중심, x = 장치 0° (커넥터 반대, 가정), up = 장치 위 = 차체 아래 (뒤집음)
        sensors[nm_.lower()] = dict(p=sd_['c'], axis=sd_['x'], up=sd_['up'], parent='base', kind='lidar2d',
                                    model='ROBOTIS LDS-03 (COIN-D4), 360°, 0.9°, 0.05 ~ 12 m, 10 Hz. 뒤집어 장착 (스캔면 = 장착면 아래 27.5 가정)')
    tfb = doc.getObject('TFmini_Front').Shape.BoundBox
    sensors['tfmini'] = dict(p=tl(V(tfb.Center.x, tfb.YMax, tfb.Center.z)), axis=[0, 1, 0], parent='base', model='Benewake TFmini Plus')
    data = OrderedDict(
        generated=time.strftime('%Y-%m-%d %H:%M:%S'), source=os.path.basename(OUT_FCSTD),
        note='차체 좌표 (mm, +X 오른쪽, +Y 앞, +Z 위, 원점 = 하판 윗면 중심), RM-X52 홈 자세. 질량 g (PLA 는 추정값 = 외벽 1.2 + 채움 25%)',
        ground_z=res['ground']['ground_z'], wheel=WHEEL, arm_link=AD.link.Name, items=items, parts=parts,
        extra_masses=[dict(name=nm_, mass=g_, c=tl(p_), link='base') for nm_, g_, p_ in ns.extra],
        gripper_children=sorted(grip), joints=joints, sensors=sensors,
        motors=dict(wheel='XM430-W210-T', arm='XM430-W350-T'))
    os.makedirs(os.path.dirname(URDF_SRC), exist_ok=True)
    with open(URDF_SRC, 'w', encoding='utf-8') as f:
        json.dump(data, f, ensure_ascii=False, indent=1, default=str)
    tot = sum(i_['mass_est'] for i_ in items) + sum(p_['mass'] for p_ in parts) + sum(e_['mass'] for e_ in data['extra_masses'])
    L(f"  부품 {len(items)}개 + 팔 부품 {len(parts)}개 + 가정 질량 {len(data['extra_masses'])}개, 질량 합 {tot:.0f} g (PLA 추정, [V8] 추정 합계와 같아야 함)")
    L(f"  관절: 요축 {joints['yaw']['p']}, J2 {joints['j2']['p']}, J3 {joints['j3']['p']}, J4 {joints['j4']['p']}, 롤 {joints['roll']['p']} 축 {joints['roll']['axis']}")
    rep('urdf_source', dict(path=os.path.realpath(URDF_SRC), items=len(items), parts=len(parts), mass_total_g=round(tot, 1)))


def export_step(doc, ITEMS):
    """STEP 내보내기. 재가져오기 검사는 verify_outputs.py (별도 프로세스) 에서 build_report.json 의 값과 비교한다."""
    L('\n[E] STEP 내보내기')
    # App::Link 는 STEP 에서 링크 대상(원본 STEP 루트) 이름으로 저장되므로, 내보낼 때만 같은 이름의 App::Part 로 감싼다
    objs, temps, renamed = [], [], []
    for v in ITEMS.values():
        o = v['obj']
        if o.TypeId == 'App::Link':
            lab = o.Label
            o.Label = lab + '_link'
            renamed.append((o, lab))
            w = doc.addObject('App::Part', 'EXP_' + o.Name)
            w.Label = lab
            l2 = doc.addObject('App::Link', 'EXPL_' + o.Name)
            l2.LinkedObject = o.LinkedObject
            l2.Placement = o.Placement
            w.addObject(l2)
            temps += [l2, w]
            objs.append(w)
        else:
            objs.append(o)
    doc.recompute()
    t = time.time()
    if os.path.exists(OUT_STEP):
        os.remove(OUT_STEP)
    ImportGui.export(objs, OUT_STEP)
    L(f"  내보내기 {len(objs)}개 최상위 객체 -> {OUT_STEP} ({os.path.getsize(OUT_STEP)} bytes, {time.time() - t:.1f}s)")
    per = OrderedDict()
    for o in objs:
        sh = Part.getShape(o, '', needSubElement=False, transform=True)
        per[o.Label] = dict(solids=len(sh.Solids), volume=round(sum(abs(x.Volume) for x in sh.Solids), 4), bbox=bbd(sh.BoundBox))
    for o in temps:
        doc.removeObject(o.Name)
    for o, lab in renamed:
        o.Label = lab
    doc.recompute()
    allm = Part.makeCompound([Part.getShape(v['obj'], '', needSubElement=False, transform=True) for v in ITEMS.values()])
    rep('step_export', dict(path=OUT_STEP, bytes=os.path.getsize(OUT_STEP), top_objects=len(objs),
                            solids_model=len(allm.Solids), bbox_model=bbd(allm.BoundBox),
                            volume_model=round(sum(abs(x.Volume) for x in allm.Solids), 3), per_object=per))
    L(f"  모델: 솔리드 {len(allm.Solids)}개, bbox {fbb(allm.BoundBox)} (재가져오기 검사는 verify_outputs.py)")


def export_stl(ITEMS, fit_rows):
    """출력 부품을 권장 자세(위 축 -> +Z, 베드 평면 회전 θ)로 돌려 STL 로 저장. 최소 꼭짓점 = (0, 0, 0)"""
    import Mesh
    import MeshPart
    L(f'\n[S] STL 내보내기 -> {OUT_STL}')
    os.makedirs(OUT_STL, exist_ok=True)
    gen = {r['name'] + '.stl' for r in fit_rows if r['name'] not in EXTERNAL_PRINT}
    for f_ in os.listdir(OUT_STL):           # 이 스크립트가 만드는 STL 만 지운다 (사용자가 STL/ 에 둔 자른 벽 등은 그대로)
        if f_ in gen:
            os.remove(os.path.join(OUT_STL, f_))
    kept = sorted(f_ for f_ in os.listdir(OUT_STL) if f_ not in gen)
    if kept:
        L(f'  STL/ 의 사용자 파일 (그대로 둠): {kept}')
    rows = []
    for r in fit_rows:
        n = r['name']
        if n in EXTERNAL_PRINT:
            L(f"  -- {n}.stl 는 만들지 않음: {EXTERNAL_PRINT[n]}")
            continue
        sh = Part.getShape(ITEMS[n]['obj'], '', needSubElement=False, transform=True)
        m = App.Matrix()
        if r['up'] == 'x':
            m.rotateY(math.radians(-90))          # +X -> +Z
        elif r['up'] == '-x':
            m.rotateY(math.radians(90))           # -X -> +Z
        elif r['up'] == 'y':
            m.rotateX(math.radians(90))
        elif r['up'] == '-y':
            m.rotateX(math.radians(-90))          # -Y -> +Z
        elif r['up'] == '-z':
            m.rotateX(math.radians(180))         # -Z -> +Z (뒤집기)
        s2 = sh.transformed(m, True)
        th = print_fit(s2, 'z')['theta']
        m2 = App.Matrix()
        m2.rotateZ(math.radians(th))
        s2 = s2.transformed(m2, True)
        b = s2.BoundBox
        m3 = App.Matrix()
        m3.move(V(-b.XMin, -b.YMin, -b.ZMin))
        s2 = s2.transformed(m3, True)
        mesh = MeshPart.meshFromShape(Shape=s2, LinearDeflection=0.02, AngularDeflection=math.radians(10), Relative=False)
        pth = os.path.join(OUT_STL, f'{n}.stl')
        mesh.write(pth)
        mb = mesh.BoundBox
        ok = max(mb.XLength, mb.YLength, mb.ZLength) <= PRINT_BED and mesh.isSolid() and not mesh.hasNonManifolds()
        rows.append(dict(name=n, file=os.path.basename(pth), bed=[round(mb.XLength, 2), round(mb.YLength, 2)], height=round(mb.ZLength, 2),
                         facets=mesh.CountFacets, solid=mesh.isSolid(), ok=ok))
        L(f"  {'OK ' if ok else 'NG '} {os.path.basename(pth)}: 베드 위 {mb.XLength:.1f} x {mb.YLength:.1f}, 높이 {mb.ZLength:.1f}, "
          f"면 {mesh.CountFacets}, 닫힌 메쉬={mesh.isSolid()}")
    rep('stl_export', rows)
    return rows


def render(doc):
    L('\n[I] 미리보기 이미지')
    App.setActiveDocument(doc.Name)
    Gui.setActiveDocument(doc.Name)
    App.ParamGet('User parameter:BaseApp/Preferences/View').SetBool('UseNavigationAnimations', False)
    v = Gui.ActiveDocument.ActiveView
    v.setCameraType('Orthographic')
    imgs = []

    def look(name, d, up, w=1600, h=1200):
        d = V(*d); d.normalize()
        up = V(*up)
        x = up.cross(d); x.normalize()
        y = d.cross(x)
        m = App.Matrix(x.x, y.x, d.x, 0, x.y, y.y, d.y, 0, x.z, y.z, d.z, 0, 0, 0, 0, 1)
        v.setCameraOrientation(App.Rotation(m).Q)
        Gui.updateGui()
        v.fitAll()
        for _ in range(3):
            Gui.updateGui()
        p = os.path.join(HERE, name)
        v.saveImage(p, w, h, '#FFFFFF')
        imgs.append(p)
        L(f"  {name}: {os.path.getsize(p)} bytes")

    look('preview_top.png', (-1.0, -1.25, 1.1), (0, 0, 1))
    look('preview_bottom.png', (1.0, 1.25, -1.0), (0, 0, 1))
    look('preview_plan_top.png', (0, 0, 1), (0, 1, 0))
    look('preview_plan_bottom.png', (0, 0, -1), (0, 1, 0))
    look('preview_front.png', (0, 1, 0), (0, 0, 1))
    v.viewIsometric()
    v.fitAll()
    try:
        compose(imgs, os.path.join(HERE, 'preview.png'))
    except Exception:
        L('  합성 실패: ' + traceback.format_exc())
    rep('images', imgs + [os.path.join(HERE, 'preview.png')] + render_details(doc))


def render_details(doc):
    """상세 그림 2장 (별도 임시 문서에 전역 형상을 복사해서 렌더링, 저장하지 않음)
    1. 프로파일 클립 단면: 오른쪽 뒤 모서리를 X = ProfileX 평면으로 자른 반쪽 (T홈 키, M5 체결, 클립 M3)
    2. 벽 버팀벽: SideWall_R 의 가운데 버팀벽 (Y = 버팀벽 가운데에서 자른 단면) + 하판·윗판·나사"""
    P = NS()
    src = {o.Name: o for o in doc.Objects}

    def g(n):
        return Part.getShape(src[n], '', needSubElement=False, transform=True)
    out = []
    plates = ['BasePlate_Front', 'BasePlate_Rear']
    yb = ev('(Params.MotorPitch - 32) / 2')
    rib_fs = [f'M3x12_SHCS_FootR2_{j}' for j in (1, 2)] + [f'M3x12_SHCS_Top_FootR2_{j}' for j in (1, 2)] + \
        [f'Insert_FootR2_{j}_{q}' for j in (1, 2) for q in ('B', 'T')]
    top = [n for n in src if n.startswith(('Profile_L', 'Profile_R', 'Profile_Cross', 'Corner_Bracket', 'M5x10_BHCS', 'D435_', 'RealSense_',
                                           'M3x10_BHCS_RealSense', 'UNC14x38_SHCS_'))]
    rs_names = [n for n in src if n.startswith(('Profile_Cross', 'D435_', 'RealSense_', 'M3x10_BHCS_RealSense', 'UNC14x38_SHCS_'))]
    tops = ['TopPlate_Front', 'TopPlate_Rear']
    jobs = [('preview_detail_profile_collar.png',
             box(P.ProfileX - 40, P.ProfileX, P.ProfileY - 30, P.ProfileY + 40, -20, 60),
             plates + ['SideWall_R', 'Profile_R', 'M5x20_SHCS_Profile_R',
                       'M25x8_SHCS_R3_1', 'M25x8_SHCS_R3_2', 'M25x8_SHCS_R3_3', 'M25x8_SHCS_R3_4', 'Motor_R3'], (1, 0.35, 0.25), (0, 0, 1)),
            ('preview_detail_wall_buttress.png',
             box(80, P.PlateW / 2, yb - 30, yb, -12, P.WallH + P.PlateT + 3),
             plates + tops + ['SideWall_R'] + rib_fs, (0.35, 1.0, 0.25), (0, 0, 1)),
            ('preview_detail_top_collar.png',
             box(P.ProfileX - 40, P.ProfileX, P.ProfileY - 30, P.ProfileY + 40, P.WallH - 20, P.WallH + P.PlateT + 40),
             ['TopPlate_Front', 'TopPlate_Rear', 'SideWall_R', 'Profile_R', 'M3x18_SHCS_Top_REnd', 'Insert_WallTopR_End', 'LidarMount_R'],
             (1, 0.35, 0.25), (0, 0, 1)),
            ('preview_detail_plate_split.png', box(-200, 200, -200, 200, -20, 5), plates, (0, 0, 1), (0, 1, 0)),
            ('preview_detail_crossbar.png', box(-140, 140, -215, -25, 370, 490), top, (1.0, 1.6, 0.9), (0, 0, 1)),
            ('preview_detail_realsense.png',            # 옆에서 (+X): 가로 프로파일 위 클램프 + 35° 받침판 + D435 앞·뒤
             box(P.RsBracketX - 60, P.RsBracketX + 60, P.ProfileY - 95, P.ProfileY + 95, P.CrossbarTopZ - 40, P.CrossbarTopZ + 45),
             rs_names, (1.0, 0.18, 0.12), (0, 0, 1)),
            ('preview_detail_arm_holder.png',
             box(P.ArmX - 45, P.ArmX + 45, P.ArmY - 60, P.ArmY + 20, P.WallH - 2, P.WallH + P.PlateT + 52),
             ['TopPlate_Front', 'Arm_RMX52'] + [n for n in src if n.startswith('M25x6_SHCS_Arm')], (1.0, -0.75, 0.65), (0, 0, 1)),
            ('preview_detail_gripcam.png',              # 집게 카메라 (팔 홈 자세, 집게 끝 부분만)
             box(P.ArmX - 70, P.ArmX + 70, P.ArmY + 165, P.ArmY + 300, 255, 415),
             ['Arm_RMX52', 'GripperCam_UC684', 'GripperCam_Bracket'] + [n for n in src if '_GripCam' in n and not n.startswith('Zone_')],
             (1.0, -0.8, 0.6), (0, 0, 1))]
    for fname, clipbox, names, vdir, upv in jobs:
        d2 = App.newDocument('Detail')
        for n in names:
            if n not in src:
                continue
            if not hasattr(src[n], 'Shape') or src[n].Shape.isNull():
                continue
            sols = [s_ for s_ in g(n).Solids if s_.BoundBox.intersect(clipbox.BoundBox)]
            if not sols:
                continue
            sh = Part.makeCompound(sols).common(clipbox)
            if sh.isNull() or not sh.Solids:
                continue
            o = d2.addObject('Part::Feature', n)
            o.Shape = sh
            vo = src[n].ViewObject
            col = vo.ShapeColor if hasattr(vo, 'ShapeColor') else (0.6, 0.6, 0.6)
            if src[n].TypeId == 'App::Link':
                col = (0.62, 0.62, 0.70)
            o.ViewObject.ShapeColor = col
        d2.recompute()
        Gui.setActiveDocument(d2.Name)
        v = Gui.ActiveDocument.ActiveView
        v.setCameraType('Orthographic')
        dv = V(*vdir); dv.normalize()
        up = V(*upv)
        x = up.cross(dv); x.normalize()
        y = dv.cross(x)
        m = App.Matrix(x.x, y.x, dv.x, 0, x.y, y.y, dv.y, 0, x.z, y.z, dv.z, 0, 0, 0, 0, 1)
        v.setCameraOrientation(App.Rotation(m).Q)
        Gui.updateGui()
        v.fitAll()
        for _ in range(3):
            Gui.updateGui()
        pth = os.path.join(HERE, fname)
        v.saveImage(pth, 1400, 1200, '#FFFFFF')
        _crop(pth)
        out.append(pth)
        L(f"  {fname}: {os.path.getsize(pth)} bytes")
        App.closeDocument(d2.Name)
    App.setActiveDocument(doc.Name)
    Gui.setActiveDocument(doc.Name)
    return out


def _crop(path, margin=24):
    from PySide import QtGui
    import numpy as np
    im = QtGui.QImage(path).convertToFormat(QtGui.QImage.Format_RGB32)
    w, h, bpl = im.width(), im.height(), im.bytesPerLine()
    arr = np.frombuffer(bytes(im.constBits())[:bpl * h], dtype=np.uint8).reshape(h, bpl)[:, :w * 4].reshape(h, w, 4)
    ys, xs = np.where((arr[:, :, :3] < 245).any(axis=2))
    x0, x1 = max(int(xs.min()) - margin, 0), min(int(xs.max()) + margin, w - 1)
    y0, y1 = max(int(ys.min()) - margin, 0), min(int(ys.max()) + margin, h - 1)
    c = im.copy(x0, y0, x1 - x0 + 1, y1 - y0 + 1)
    c.save(path)
    return c


def compose(paths, out):
    """여백을 잘라내고 (위 사시도, 아래 사시도 / 위 평면, 아래 평면) 2x2 로 합성"""
    from PySide import QtGui, QtCore
    crops = {os.path.basename(p): _crop(p) for p in paths}
    order = [('preview_top.png', 'TOP ISO (rear-left, above)'), ('preview_bottom.png', 'BOTTOM ISO (front-right, below)'),
             ('preview_plan_top.png', 'TOP PLAN (+Y front = up)'), ('preview_plan_bottom.png', 'BOTTOM PLAN (seen from below, +Y up)')]
    cw = max(crops[n].width() for n, _ in order)
    ch = max(crops[n].height() for n, _ in order)
    title = 36
    canvas = QtGui.QImage(2 * cw, 2 * (ch + title), QtGui.QImage.Format_RGB32)
    canvas.fill(QtGui.QColor('white'))
    p = QtGui.QPainter(canvas)
    f = p.font(); f.setPixelSize(24); p.setFont(f)
    for i, (n, t) in enumerate(order):
        cx, cy = (i % 2) * cw, (i // 2) * (ch + title)
        im = crops[n]
        p.drawText(QtCore.QRect(cx, cy, cw, title), QtCore.Qt.AlignCenter, t)
        p.drawImage(cx + (cw - im.width()) // 2, cy + title + (ch - im.height()) // 2, im)
    p.setPen(QtGui.QColor(180, 180, 180))
    p.drawLine(cw, 0, cw, canvas.height()); p.drawLine(0, ch + title, canvas.width(), ch + title)
    p.end()
    canvas.save(out)
    L(f"  preview.png 합성: {canvas.width()}x{canvas.height()}, {os.path.getsize(out)} bytes")


NOTES = """TeamRobot 6WD 하판 조립 모델 (자동 생성: build_rover.py) - 설계 메모

좌표계: 원점 = 하판 중심, 하판 윗면 Z=0, +X 오른쪽, +Y 전방, +Z 위. 하판 250(X) x 270(Y) x 9.

[출력] 하판·벽·브래킷은 PLA 3D 프린팅, 프린터 256 x 256 x 256. 출력 부품 13개 STL 은 STL/ (권장 자세), Bambu Studio 3MF 는 3MF/ (make_print_3mf.py, X2D·PLA Matte 설정).
- 하판은 256 베드에 안 들어가서 BasePlate_Front / BasePlate_Rear 로 분할 (이음선 Y = Params.SplitY, 주먹장 3개 X 0 / ±65, 틈 0.15).
  BasePlate (Body) 는 구멍·수식의 원본 (숨김). 두 조각은 Part::Common / Part::Cut 으로 원본을 따라 갱신.
- 벽은 한 덩어리 (눕혀서 45° 로 247.5 x 247.5). 이음선을 가로질러 두 조각을 함께 잡음.
- 윗판 TopPlate_Front / TopPlate_Rear: 밑판과 같은 250 x 270 x 9, 같은 이음선·주먹장, 벽 윗면(Z = WallH)에 얹고 위에서 M3x12 14개 (버팀벽 위 발 12 + 벽 뒤 끝 2).
  프로파일이 관통하고 뒤 조각 위에 밑판과 같은 칼라. 모터 나사 정비는 가로 프로파일·윗판을 떼고 한다 (TOP_MOTOR_ACCESS = False).
- 출력물 M3 나사 자리는 모두 열압입 인서트 (구멍 Ø4.0, 길이 4), 42개. 배터리 크래들·상단 OpenCR 기둥은 하판과 한 몸.
- RM-X52 매니퓰레이터 (Arm_RMX52, 홈 자세, 팔 = +Y 앞): 요축 (Params.ArmX, Params.ArmY). 맨 아래 XM430 은 윗판 앞 조각과 한 몸인
  U자 홀더 (Arm_Holder: 귀판 2 + 뒤 벽, 패드 접촉, 커넥터 창, 모깎기·보강) 에 M2.5x6 10개. 윗판에 케이블 장공 2개 (아래 상단 OpenCR).
- 집게 카메라 (2026-10-21): Arducam UC-684_B0201 (GripperCam_UC684) 을 PLA 브래킷 (GripperCam_Bracket) 으로 집게 위에.
  광축 = 집게 축보다 15° 아래, 팔과 같이 움직임. 집게 윗면 원래 M2.5x5 2개는 팔 조립에서 빼고 M2.5x8 로 (브래킷 바닥 끼움),
  IRB 옆벽 빈 구멍 2개에 M2.5x8, 카메라는 M2.5x14 + 너트 4. 설계·자세한 검사는 ../Gripper_Camera (이 모델은 그 STEP·JSON 을 읽음).
- 손목 롤 (2026-10-21): J4 브래킷 FR12_H104 에 XM430-W350-T 롤 모터 혼 (M2x3 8), 몸통을 사용자 RW-01 롤 컵 브래킷이 감쌈 (M2.5x5 8,
  롤 모터 TTL 커넥터 창 2 추가), RW-01 앞판에 집게 (M2.5x16 4). 집게·집게 카메라는 41 mm 앞으로, 롤 축 = 집게 축.
  설계·자세한 검사는 ../Wrist_Roll (이 모델은 Wrist_Roll_Mount.json + RW-01 STEP 을 읽음).
- 바퀴 (2026-10-21, 사용자 left_tire / right_tire.stl): Ø66 x 18.2, 36 g. 허브를 XM430 혼에 M2x3 4개 (PCD 16).
  Wheel_* = 검사·STEP 용 단순 솔리드 (숨김), Wheel_*_Mesh = 실제 형상 (겉모양). Ø8 허브 윗면 때문에 혼 면에서 0.2 떠서 앉음.
- OpenCR (2026-10-21, 사용자 OpenCR_REVH.stl): OpenCR_* = 검사·STEP 용 포락 (숨김), OpenCR_*_Mesh = 실제 형상 (겉모양).
- RealSense D435 x2 (2026-10-22, 팀원 RealSense_bracket.stl): RealSense_Bracket 하나가 가로 프로파일 윗면을 덮어 끼워지고 (선반 끼워맞춤 +
  등판 M3x10 + T너트, 클램프 X = Params.RsBracketX), 양 끝 35° 받침판에 D435 를 1/4-20 UNC x 3/8" 로 하나씩. 렌즈 앞·뒤, 수평 아래 35°.
  카메라 72 g (사용자), 브래킷 37.9 g (팀원 3MF 슬라이스). 출력 파일은 팀원 것 (../Assembly/RealSense_braket.3mf) 이라 STL/·3MF/ 에 없음.

[실제 STEP 형상] Motor_*: ROBOTIS 공식 XM430 'XM_H-430_idler.stp' (측면 탭·혼 면 = 도면). Jetson_Top: 개발자 키트 전체.
  Arm_RMX52: ROBOTIS 공식 OpenMANIPULATOR-X 'rm-x52.stp' (TeamRobot/Assembly). GripperCam_UC684: Arducam 'UC-684_B0201.step' (무게 가정).
[실제 메쉬 (겉모양)] 바퀴 6, OpenCR 2 (사용자 STL). 검사·STEP 에는 같은 자리의 단순 솔리드를 씀.
[실제 메쉬 -> 솔리드] RealSense_Bracket (팀원 STL 그대로, 평면 메쉬라 형상 같음).
[단순화 형상] OpenCR 포락, 바퀴 솔리드, TFmini, LB-012, D435 (90x25.05x25, 72 g), 2020 프로파일, 코너 브래킷, 나사·인서트·스페이서.

[체결] 모터: 하판 윗면 카운터보어 + M2.5x8 -> XM430 측면 탭. 벽: 하판 아래 M3x12 -> 벽 인서트.
벽 버팀벽 일체형 (벽당 3, 웹 + 위·아래 발): 아래 발 -> 하판 (아래에서 M3x12 2), 위 발 -> 윗판 (위에서 M3x12 2). 벽 뒤 끝 M3x12 아래·위 1개씩. 세로 프로파일 450 x2: M5x20 1개 (하판 아래 -> 끝 M5 탭) +
하판 뒤 조각과 한 몸인 칼라 (높이 25, T홈 키 4개).
가로 프로파일 200: PLA 출력 코너 브래킷 2 (M5x10 버튼머리 + T너트, 홈 키). D435 x2 (앞·뒤): 팀원 브래킷 1개 (가로 프로파일 위 끼워맞춤 + M3x10, 카메라 1/4-20 x 2).

[주의] 전복각은 팔 자세에 따라 달라짐 (build_rover.log [V8] RM-X52 자세별). 팔을 앞으로 뻗고 무거운 짐을 든 채, 또는 팔을 뒤로 뻗은 채
주행하지 말 것. PLA 내열 (모터 직접 체결부). 자세한 내용: README.md, design_review.md
"""

try:
    main()
except Exception:
    L('!!! 오류 발생')
    L(traceback.format_exc())
finally:
    logf.close()
    os._exit(0)
