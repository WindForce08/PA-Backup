# -*- coding: utf-8 -*-
"""TeamRobot 6WD 로버 + RM-X52 (손목 롤 포함) URDF 만들기 (FreeCAD 1.1.4, 창 없이 실행).

입력 (읽기만):
  urdf_source.json                         ../6WD_Chassis/build_rover.py [U] 가 쓰는 링크 배정·질량·관절 점·센서 위치
  ../6WD_Chassis/TeamRobot_6WD_Chassis.FCStd 형상 (임시 사본으로 열고 저장하지 않음)
출력:
  teamrobot.urdf, meshes/visual/*.stl (링크 좌표, m), make_urdf.log, urdf_report.json

좌표: URDF 는 ROS 관례 (x 앞, y 왼쪽, z 위, 단위 m·kg·rad). 차체 모델 (mm, +X 오른쪽, +Y 앞, +Z 위) 에서 x = Y, y = -X, z = Z.
  base_link 원점 = 하판 윗면 중심 (모델 원점). 모든 링크 좌표축은 홈 자세에서 base_link 와 나란 (관절 rpy = 0).
충돌 형상: 상자·원통만 (PhysX 에서 빠르고 안정). 겉모양: 부품 색별 STL (바퀴·OpenCR 는 사용자 STL 메쉬).
질량: PLA 출력물은 robot_params.json 의 합계 (사용자 1.8 kg) 를 판별 Bambu Studio 슬라이스 무게 비율로 나눔.
  RM-X52 는 ROBOTIS 공식 자료 (사양 페이지 관성 표 Joint 1~4 + 합계 711.37 g, open_manipulator main 의 xacro) 를 씀.
  구매품은 공식 질량, 바퀴 36 g (사용자), 카메라·브래킷·배선은 robot_params.json. 관성: 부품마다 bbox 상자 근사
  (바퀴는 사용자 STL 메쉬 적분, 팔 link2~4 는 ROBOTIS 표) 를 링크 무게중심으로 옮겨 더함.
팔 관절 이름·간격·한계는 ROBOTIS OpenMANIPULATOR-X URDF (link1~link5, joint1~4, gripper_left/right_joint, end_effector_link)
  를 따르고, joint4 와 집게 사이에 손목 롤 (wrist_roll_joint, gripper_link) 을 끼움. 집게 쪽은 41 mm 앞.

실행: FREECAD_USER_HOME=<임시> QT_QPA_PLATFORM=offscreen <FreeCAD AppImage> make_urdf.py   (run_urdf.sh)
"""
import os, json, math, shutil, tempfile, time, traceback
from collections import OrderedDict
import xml.etree.ElementTree as ET

import FreeCAD as App
import Part
import Mesh
import MeshPart

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(HERE, 'urdf_source.json')
FC = os.path.realpath(os.path.join(HERE, '..', '6WD_Chassis', 'TeamRobot_6WD_Chassis.FCStd'))
OUT_URDF = os.path.join(HERE, 'teamrobot.urdf')
MESH_DIR = os.path.join(HERE, 'meshes', 'visual')
LOG = os.path.join(HERE, 'make_urdf.log')
REPORT = os.path.join(HERE, 'urdf_report.json')
PARAMS = os.path.join(HERE, 'robot_params.json')
SLICE = os.path.join(HERE, '..', '6WD_Chassis', '3MF', 'slice_report.json')
WR_MOUNT = os.path.join(HERE, '..', 'Wrist_Roll', 'Wrist_Roll_Mount.json')
V = App.Vector
S = 1e-3

# 링크 이름 (모델 태그 -> URDF)
WHEEL_NAME = {'L1': 'wheel_fl', 'L2': 'wheel_ml', 'L3': 'wheel_rl', 'R1': 'wheel_fr', 'R2': 'wheel_mr', 'R3': 'wheel_rr'}
ARM_NAME = {'arm1': 'link2', 'arm2': 'link3', 'arm3': 'link4', 'arm4': 'link5', 'arm5': 'gripper_link'}
# 집게 손가락 (RM-X52 STEP 라벨, -Z = 왼쪽 손가락 = 차체 -X = URDF +y). 랙 ILR 과 그 부싱 IFB 는 랙이 붙은 손가락 쪽
FINGER_PARTS = {'gripper_left_link': ['IGP-A01_OPEN', 'IBL-A01_OPEN', 'PR33_SPD-A01', 'ILR-A01_OPEN', 'PR33_IFB-A01', 'PR33_IFB-A001'],
                'gripper_right_link': ['IGP-A01_OPEN001', 'IBL-A01_OPEN001', 'PR33_SPD-A001', 'ILR-A01_OPEN001', 'PR33_IFB-A002', 'PR33_IFB-A003']}
FINGER_AXIS = {'gripper_left_link': (0, 1, 0), 'gripper_right_link': (0, -1, 0)}
# 모터 (ROBOTIS e-Manual, 12 V): XM430-W210 정지 토크 3.0 N·m, 무부하 77 rpm / XM430-W350 4.1 N·m, 46 rpm
MOTOR = {'XM430-W210-T': dict(effort=3.0, velocity=77 * 2 * math.pi / 60),
         'XM430-W350-T': dict(effort=4.1, velocity=46 * 2 * math.pi / 60)}
# ROBOTIS OpenMANIPULATOR-X (출처: docs.robotis.com/docs/systems/openmanipulator_x/specification,
#   github.com/ROBOTIS-GIT/open_manipulator main ee9a720 open_manipulator_description/urdf/open_manipulator_x/open_manipulator_x_arm.urdf.xacro)
RB = dict(
    j1_from_link1=(0.012, 0.0, 0.0), j2=(0.0, 0.0, 0.0595), j3=(0.024, 0.0, 0.128), j4=(0.124, 0.0, 0.0),
    gripper=(0.0817, 0.021, 0.0), ee=(0.126, 0.0, 0.0),
    limit=dict(joint1=(-math.pi, math.pi), joint2=(-1.5, 1.5), joint3=(-1.5, 1.4), joint4=(-1.7, 1.97), gripper=(-0.011, 0.02)),
    velocity=4.8, damping=0.1,
    # xacro link1 (팔 받침 = 맨 아래 서보, 이 로봇에서는 차체에 고정): 무게중심·관성 (질량은 아래 표 합계에서 뺀 값으로 바꿈)
    link1=dict(mass=7.9119962e-02, com=(3.0876154e-04, 0.0, -1.2176461e-04),
               I=[[1.2505234e-05, 0.0, -1.7855208e-07], [0.0, 2.1898364e-05, 0.0], [-1.7855208e-07, 0.0, 1.9267361e-05]]),
    # 사양 페이지 관성 표 (g, mm, g·mm², 무게중심 기준 관성). 합계 711.37 g
    total_g=711.37,
    docs={'Joint1': dict(mass=104.83260, cog=(0.0, -0.56914372, 26.565513),
                         I=[[3.3802078e+04, 0.0, 0.0], [0.0, 2.9569411e+04, 2.2121514e+02], [0.0, 2.2121514e+02, 1.7610252e+04]]),
          'Joint2': dict(mass=142.34630, cog=(-9.1617228, -0.41915210, 105.99936),
                         I=[[2.3711450e+05, -2.7513999e+02, 2.6666982e+04], [-2.7513999e+02, 2.4488355e+05, 1.3126636e+03],
                            [2.6666982e+04, 1.3126636e+03, 4.2967059e+04]]),
          'Joint3': dict(mass=134.67049, cog=(3.6312773e-04, -4.4304274e-01, 93.290225),
                         I=[[1.8688812e+05, 0.0, 1.8290300e+00], [0.0, 1.7818139e+05, 1.2221090e+03], [1.8290300e+00, 1.2221090e+03, 2.4809204e+04]]),
          'Joint4': dict(mass=235.50927, cog=(6.1273313, 7.9503949e-04, 60.472935),
                         I=[[2.6708326e+05, 2.2286943e+02, 2.2615865e+04], [2.2286943e+02, 2.0769766e+05, 1.5305492e+01],
                            [2.2615865e+04, 1.5305492e+01, 1.7393236e+05]])})
# 표의 C1~C4 좌표축 -> URDF 축 (xacro 의 link2~5 무게중심·관성 주축과 맞춰 정함, 로그에서 비교):
#   C1·C2: X = -x, Y = -y, Z = z   /   C3·C4: X = z, Y = -y, Z = x.   원점: C2 = joint2, C3 = joint3, C4 = joint4,
#   C1 = joint1 + z 20.87 mm (xacro link2 무게중심 z 47.43 mm - 표 26.57 mm, = 맨 아래 서보 혼 허브 윗면 높이)
C_ROT = {'C12': [[-1, 0, 0], [0, -1, 0], [0, 0, 1]], 'C34': [[0, 0, 1], [0, -1, 0], [1, 0, 0]]}
C1_Z = 0.018 + 2.9433464e-02 - 0.026565513
# 이 로봇의 관절 한계 [rad]: ROBOTIS 값에 차체 검사 결과를 더함 (요축은 홈 자세에서 뒤 세로 프로파일 때문에 ±137°, 롤은 케이블 꼬임 ±180°)
ARM_LIMIT = {'joint1': (-math.radians(137), math.radians(137)), 'joint2': RB['limit']['joint2'], 'joint3': RB['limit']['joint3'],
             'joint4': RB['limit']['joint4'], 'wrist_roll_joint': (-math.pi, math.pi)}
GRIPPER_CLOSED = RB['limit']['gripper'][0]   # STEP 손가락 (패드 간격 19.6 mm) = ROBOTIS 닫힘 -0.011 로 봄 (사양 최소 20 mm)
# OpenCR IMU (공식 하드웨어 github.com/ROBOTIS-GIT/OpenCR-Hardware CAD/OpenCR_REVH_XY.xls): U9 MPU-9250 (2020 년부터 ICM-20648),
#   QFN 3 x 3, 부품면, XY (52.5, 37.5) mm = 보드 105 x 75 정중앙, 회전 90°. 모델 OpenCR 로컬 = XY - (52.5, 37.5), z = PCB 뒷면 0
IMU_LOCAL_MM = (52.5 - 52.5, 37.5 - 37.5, 1.7 + 0.5)
# 겉모양 메쉬 삼각형 상한 (링크·색 묶음마다): 저사양 GPU (8 GB) 에서 여러 환경을 띄우기 위해
VIS_BUDGET = dict(base=150000, wheel=8000, arm=25000, finger=6000)
TINY_MM3 = 300.0             # 이보다 작은 부품 (나사·너트·인서트) 은 충돌 형상에서 뺌

logf = None


def L(*a):
    s = ' '.join(str(x) for x in a)
    logf.write(s + '\n')
    logf.flush()


def r_pt(p):
    """모델 점 (mm) -> URDF base 좌표 (m)"""
    return (p[1] * S, -p[0] * S, p[2] * S)


def r_dir(d):
    return (d[1], -d[0], d[2])


def sub(a, b):
    return tuple(x - y for x, y in zip(a, b))


def to_link_matrix(o_r):
    """모델 mm -> 링크 좌표 m (링크 원점 o_r, base 좌표 m, 축은 base 와 나란)"""
    return App.Matrix(0, S, 0, -o_r[0], -S, 0, 0, -o_r[1], 0, 0, S, -o_r[2], 0, 0, 0, 1)


def bbox_r(bb):
    """모델 bbox [x0,x1,y0,y1,z0,z1] (mm) -> URDF base 좌표 (중심 m, 크기 m)"""
    x0, x1, y0, y1, z0, z1 = bb
    c = r_pt(((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2))
    return c, ((y1 - y0) * S, (x1 - x0) * S, (z1 - z0) * S)


def box_inertia(m, size):
    a, b, c = size
    return [[m / 12 * (b * b + c * c), 0, 0], [0, m / 12 * (a * a + c * c), 0], [0, 0, m / 12 * (a * a + b * b)]]


def mesh_inertia(me, mass):
    """닫힌 메쉬 (mm) 를 균일 밀도로 보고 질량 mass (kg) 에 맞춘 무게중심 (모델 mm) 과 관성 텐서 (모델 축, kg·m²)"""
    import numpy as np
    pts = np.array([[p.x, p.y, p.z] for p in me.Points]) * S
    tri = np.array([f.PointIndices for f in me.Facets])
    a, b, c = pts[tri[:, 0]], pts[tri[:, 1]], pts[tri[:, 2]]
    v6 = np.einsum('ij,ij->i', a, np.cross(b, c))
    vol = v6.sum() / 6
    com = ((a + b + c) * v6[:, None]).sum(0) / (4 * v6.sum())
    # 원점 기준 2차 모멘트 (사면체 공식) -> 무게중심 기준
    C = np.zeros((3, 3))
    for k in range(3):
        for l_ in range(3):
            C[k, l_] = (v6 / 120 * (2 * (a[:, k] * a[:, l_] + b[:, k] * b[:, l_] + c[:, k] * c[:, l_]) +
                                     a[:, k] * b[:, l_] + a[:, l_] * b[:, k] + a[:, k] * c[:, l_] + a[:, l_] * c[:, k] +
                                     b[:, k] * c[:, l_] + b[:, l_] * c[:, k])).sum()
    rho = mass / vol
    C = C * rho - mass * np.outer(com, com)
    I = np.trace(C) * np.eye(3) - C
    return [x / S for x in com], I.tolist()


def rot_tensor_model_to_ros(I):
    """모델 축 관성 -> ROS 축 (x = Y, y = -X)"""
    R = [[0, 1, 0], [-1, 0, 0], [0, 0, 1]]
    return [[sum(R[i][k] * I[k][l_] * R[j][l_] for k in range(3) for l_ in range(3)) for j in range(3)] for i in range(3)]


def rpy_from_matrix(R):
    """회전 행렬 (열 = 자식 축) -> URDF rpy (고정축 X-Y-Z)"""
    pitch = math.asin(max(-1.0, min(1.0, -R[2][0])))
    if abs(math.cos(pitch)) > 1e-9:
        roll = math.atan2(R[2][1], R[2][2])
        yaw = math.atan2(R[1][0], R[0][0])
    else:
        roll, yaw = math.atan2(-R[1][2], R[1][1]), 0.0
    return roll, pitch, yaw


def frame_from_x(d, up=(0, 0, 1)):
    """x 축 = d, z 축 = up 에 가깝게 -> 회전 행렬 (열 벡터)"""
    n = math.sqrt(sum(c * c for c in d))
    x = [c / n for c in d]
    k = sum(a * b for a, b in zip(up, x))
    z = [u - k * xx for u, xx in zip(up, x)]
    n = math.sqrt(sum(c * c for c in z))
    z = [c / n for c in z]
    y = [z[1] * x[2] - z[2] * x[1], z[2] * x[0] - z[0] * x[2], z[0] * x[1] - z[1] * x[0]]
    return [[x[i], y[i], z[i]] for i in range(3)]


def fmt(v, n=6):
    return ' '.join(f'{x:.{n}f}' if abs(x) > 10 ** -(n + 1) else '0' for x in v)


def main():
    global logf
    os.makedirs(MESH_DIR, exist_ok=True)
    for f in os.listdir(MESH_DIR):
        os.remove(os.path.join(MESH_DIR, f))
    logf = open(LOG, 'w', encoding='utf-8')
    t0 = time.time()
    src = json.load(open(SRC, encoding='utf-8'))
    PR = json.load(open(PARAMS, encoding='utf-8'))
    DX = json.load(open(WR_MOUNT, encoding='utf-8'))['dx'] * S        # 손목 롤로 집게가 앞으로 나온 거리 [m]
    L('=== TeamRobot URDF 만들기 ===', time.strftime('%Y-%m-%d %H:%M:%S'))
    L('원천 데이터', SRC, src['generated'], '/ 모델', FC)
    tmp = tempfile.mkdtemp()
    shutil.copy(FC, os.path.join(tmp, 'model.FCStd'))
    doc = App.openDocument(os.path.join(tmp, 'model.FCStd'))
    J = src['joints']
    M_ARM = App.Matrix(*J['arm_matrix'])

    # ---- 링크 원점 (URDF base 좌표 m): 관절 위치. 팔은 ROBOTIS 링크 이름·간격 ----
    add3 = lambda a, b: tuple(x + y for x, y in zip(a, b))
    origin = OrderedDict(base_link=(0.0, 0.0, 0.0))
    for tag, w in J['wheels'].items():
        origin[WHEEL_NAME[tag]] = r_pt(w['c'])
    j2, j3, j4, jr = r_pt(J['j2']['p']), r_pt(J['j3']['p']), r_pt(J['j4']['p']), r_pt(J['roll']['p'])
    j1 = sub(j2, RB['j2'])                                    # ROBOTIS joint1 = 맨 아래 서보 원점 높이
    yaw = r_pt(J['yaw']['p'])
    origin['link1'] = sub(j1, RB['j1_from_link1'])
    origin['link2'], origin['link3'], origin['link4'], origin['link5'] = j1, j2, j3, j4
    origin['gripper_link'] = jr
    for fn, ax_ in FINGER_AXIS.items():
        origin[fn] = add3(j4, (RB['gripper'][0] + DX, ax_[1] * RB['gripper'][1], 0.0))
    # 형상·관성 기준 좌표: 손가락은 닫힘 (q = GRIPPER_CLOSED) 자리 = STEP 손가락 위치
    gorg = OrderedDict(origin)
    for fn, ax_ in FINGER_AXIS.items():
        gorg[fn] = add3(origin[fn], tuple(GRIPPER_CLOSED * a for a in ax_))
    chk = dict(yaw_axis_xy=max(abs(yaw[0] - j1[0]), abs(yaw[1] - j1[1])),
               j3_minus_j2=max(abs(a - b) for a, b in zip(sub(j3, j2), RB['j3'])),
               j4_minus_j3=max(abs(a - b) for a, b in zip(sub(j4, j3), RB['j4'])))
    L(f"ROBOTIS 관절 간격과 STEP 측정 차이 [m]: {chk}, 롤 면 - joint4 = {sub(jr, j4)}, 집게 앞으로 {DX:.3f}")
    assert all(v < 1e-4 for v in chk.values()), 'STEP 관절 위치가 ROBOTIS URDF 와 다름'
    parts = {p['label']: p for p in src['parts']}
    for fn, labs in FINGER_PARTS.items():
        assert all(l_ in parts and parts[l_]['link'] == 'arm5' for l_ in labs), f'{fn} 부품 라벨 없음'
    L('링크 원점 (m):')
    for k, v in origin.items():
        L(f'  {k}: ({v[0]:.4f}, {v[1]:.4f}, {v[2]:.4f})' + (f'  형상 기준 ({gorg[k][0]:.4f}, {gorg[k][1]:.4f}, {gorg[k][2]:.4f})' if gorg[k] != v else ''))
    # 축 확인 (모델 -> ROS): 요축 = +z, J2~J4 = 모델 +X (STEP Z) = -y, 롤 = +x
    ax = {k: r_dir(J[k]['axis']) for k in ('yaw', 'j2', 'j3', 'j4', 'roll')}
    L('관절 축 (ROS):', {k: tuple(round(c, 6) for c in v) for k, v in ax.items()})
    assert abs(ax['yaw'][2] - 1) < 1e-6 and abs(ax['roll'][0] - 1) < 1e-6
    for k in ('j2', 'j3', 'j4'):
        assert abs(abs(ax[k][1]) - 1) < 1e-6, k

    # ---- 요소 (부품) -> 링크 ----
    def link_of_item(it):
        l_ = it['link']
        if l_ == 'base':
            return 'base_link'
        if l_.startswith('wheel_'):
            return WHEEL_NAME[l_[6:]]
        return ARM_NAME[l_]

    finger_of = {l_: fn for fn, labs in FINGER_PARTS.items() for l_ in labs}
    elems = []      # dict(link, name, kind, mass kg, c mm, bbox mm, shape_fn, color, mesh_obj)
    for it in src['items']:
        elems.append(dict(link=link_of_item(it), name=it['name'], kind='item', cat=it['cat'], mass=it['mass_est'] * 1e-3, c=it['c'],
                          bbox=it['bbox'], color=tuple(it['color']), mesh_obj=it['mesh_obj']))
    arm_link_obj = doc.getObject(src['arm_link'])
    for p in src['parts']:
        lk = 'link1' if p['link'] == 'base' else ARM_NAME[p['link']]
        elems.append(dict(link=finger_of.get(p['label'], lk), name=p['label'], kind='part', cat='arm', mass=p['mass'] * 1e-3, c=p['c'],
                          bbox=p['bbox'], color=None, mesh_obj=None, obj=p['obj']))
    # 손가락에 붙은 나사·너트 (집게 부품 중 작은 것): 손가락 부품에 닿고 집게 몸통 (IRB) 에 안 닿으면 손가락
    shp_cache = {}

    def shape_of(e):
        if e['name'] in shp_cache:
            return shp_cache[e['name']]
        if e['kind'] == 'part':
            o = doc.getObject(e['obj'])
            sh = Part.getShape(o, '', needSubElement=False, transform=True).transformed(M_ARM, True)
        else:
            sh = Part.getShape(doc.getObject(e['name']), '', needSubElement=False, transform=True)
        shp_cache[e['name']] = sh
        return sh

    byname = {e['name']: e for e in elems}

    def touches(sh, labels):
        # 부품 하나씩 (작은 형상끼리만 거리 계산, bbox 가 0.1 mm 안으로 겹칠 때만)
        for l_ in labels:
            t = shape_of(byname[l_])
            bb = t.BoundBox
            bb.enlarge(0.1)
            if sh.BoundBox.intersect(bb) and sh.distToShape(t)[0] < 0.05:
                return True
        return False

    moved = []
    for e in elems:
        if e['kind'] == 'part' and e['link'] == 'gripper_link' and e['name'] not in finger_of and e['name'].startswith(('WBH', 'NUT2')):
            sh = shape_of(e)
            for fn, labs in FINGER_PARTS.items():
                if touches(sh, labs) and not touches(sh, ('IRB-A01_OPEN', 'IRB-A02_OPEN', 'DC12_STD001', 'ICA-A01_OPEN')):
                    e['link'] = fn
                    moved.append((e['name'], fn))
                    break
    L(f'손가락에 붙은 나사·너트: {moved}')
    # 부품 bbox 확인 (FCStd 형상 vs 원천 데이터)
    worst = 0.0
    for e in elems:
        if e['kind'] == 'part':
            b = shape_of(e).BoundBox
            worst = max(worst, max(abs(a - c) for a, c in zip([b.XMin, b.XMax, b.YMin, b.YMax, b.ZMin, b.ZMax], e['bbox'])))
    L(f'팔 부품 형상 위치 확인 (FCStd vs 원천 데이터 bbox): 최대 차이 {worst:.4f} mm')
    assert worst < 0.05, '팔 부품 위치가 원천 데이터와 다름'

    # ---- 질량 배정 ----
    PM = PR['mass']
    # (1) PLA 출력물: 합계 = 사용자 값, 판별 슬라이스 무게 비율 (한 판에 여러 부품이면 추정 질량 비율로 나눔)
    sl = json.load(open(SLICE, encoding='utf-8'))
    pla_share = {}
    for f_, fd in sl['files'].items():
        for pl in fd['plates']:
            objs = pl['objects']
            est = {o: byname[o]['mass'] for o in objs}
            for o in objs:
                pla_share[o] = pl['grams'] * est[o] / sum(est.values())
    for w_ in ('SideWall_L', 'SideWall_R'):
        pla_share[w_] = PM['pla_wall_slice_g']['value']
    assert all(n in byname for n in pla_share), [n for n in pla_share if n not in byname]
    # 사용자 합계 (1.8 kg) 를 잰 뒤에 더한 출력물은 배분에서 빼고 슬라이스 무게 그대로 (예: 2026-10-22 LDS-03 브래킷)
    late = {n: pla_share.pop(n) for n in PM['pla_total_g'].get('added_after', []) if n in pla_share}
    for n, g in late.items():
        byname[n]['mass'] = g * 1e-3
    if late:
        L(f"사용자 합계 뒤에 더한 출력물 (슬라이스 무게 그대로): {', '.join(f'{n} {g:.1f} g' for n, g in late.items())}")
    k_pla = PM['pla_total_g']['value'] / sum(pla_share.values())
    pla_old = sum(byname[n]['mass'] for n in pla_share)
    for n, g in pla_share.items():
        byname[n]['mass'] = g * k_pla * 1e-3
    L(f"PLA 출력물 {len(pla_share)}개: 슬라이스 합 {sum(pla_share.values()):.1f} g -> 사용자 합계 {PM['pla_total_g']['value']} g (배율 {k_pla:.4f}), "
      f"이전 추정 {pla_old * 1000:.1f} g")
    # (2) 값 파일: 집게 카메라, D435 브래킷 (차체 모델의 가정 질량을 바꿈), 배선
    byname['GripperCam_UC684']['mass'] = PM['gripper_camera_g']['value'] * 1e-3
    extras = []
    for ex in src['extra_masses']:          # (2026-10-22 부터 비어 있음: D435 브래킷이 실제 형상으로 들어옴)
        extras.append(dict(name=ex['name'], mass=ex['mass'] * 1e-3, c=ex['c']))
    if PM['cables_g']['value'] > 0:
        extras.append(dict(name='cables', mass=PM['cables_g']['value'] * 1e-3, c=PM['cables_g']['pos_mm']))
    # (3) RM-X52: link1 (차체 고정 서보) = 합계 711.37 - 표 Joint1~4, link2~4 = 표 Joint1~3 (아래에서 링크째 바꿈),
    #     joint4 앞 (link5 J4 브래킷 + 집게 + 손가락) = 표 Joint4 235.51 g 을 CAD 부피 분포로 나눔
    docs = RB['docs']
    link1_g = RB['total_g'] - sum(v['mass'] for v in docs.values())
    j4set = [e for e in elems if e['kind'] == 'part' and e['link'] in ('link5', 'gripper_link') + tuple(FINGER_PARTS)]
    k_j4 = docs['Joint4']['mass'] * 1e-3 / sum(e['mass'] for e in j4set)
    for e in j4set:
        e['mass'] *= k_j4
    for e in elems:
        if e['kind'] == 'part' and e['link'] == 'link1':
            e['mass'] = link1_g * 1e-3
            e['c_ros'] = add3(origin['link1'], RB['link1']['com'])
            e['I_ros'] = [[x * e['mass'] / RB['link1']['mass'] for x in row] for row in RB['link1']['I']]
    # 표 Joint4 무게중심 (joint4 기준) 과 CAD 분포 비교 (손목 롤로 앞으로 옮긴 집게는 DX 만큼 되돌려서)
    m4 = sum(e['mass'] for e in j4set)
    c4 = [sum(e['mass'] * (r_pt(e['c'])[k] - (DX if k == 0 and e['link'] != 'link5' else 0.0)) for e in j4set) / m4 - j4[k] for k in range(3)]
    d4 = [sum(C_ROT['C34'][r][c] * docs['Joint4']['cog'][c] for c in range(3)) * S for r in range(3)]
    L(f"RM-X52: link1 {link1_g:.2f} g (합계 {RB['total_g']} - 표 Joint1~4), joint4 앞 CAD 질량 x {k_j4:.3f} = {m4 * 1000:.1f} g, "
      f"무게중심 (joint4 기준, 롤 전) CAD {[round(x * 1000, 1) for x in c4]} mm / 표 {[round(x * 1000, 1) for x in d4]} mm")
    L(f"손가락 질량 (표 Joint4 를 CAD 분포로 나눔): " + ', '.join(f"{fn} {sum(e['mass'] for e in j4set if e['link'] == fn) * 1000:.1f} g" for fn in FINGER_PARTS))

    # ---- 질량·관성 ----
    W = src['wheel']
    wmesh = {}
    for e in elems:
        if e['cat'] == 'wheel':
            mo = doc.getObject(e['mesh_obj'])
            me = mo.Mesh.copy()
            me.Placement = App.Placement()
            me.transform(mo.Placement.toMatrix())
            com, I = mesh_inertia(me, e['mass'])
            e['c'], e['I_model'] = com, I
            wmesh[e['name']] = me
    links = OrderedDict((k, dict(mass=0.0, mc=[0.0, 0.0, 0.0], elems=[])) for k in origin)
    for e in elems:
        links[e['link']]['elems'].append(e)
    for ex in extras:
        links['base_link']['elems'].append(dict(link='base_link', name=ex['name'], kind='extra', cat='extra', mass=ex['mass'],
                                                c=ex['c'], bbox=None, color=None, mesh_obj=None))
    pos_r = lambda e: e['c_ros'] if 'c_ros' in e else r_pt(e['c'])
    inert = OrderedDict()
    for ln, d in links.items():
        m = sum(e['mass'] for e in d['elems'])
        assert m > 0, f'{ln} 질량 0'
        com = [sum(e['mass'] * pos_r(e)[k] for e in d['elems']) / m - gorg[ln][k] for k in range(3)]
        I = [[0.0] * 3 for _ in range(3)]
        for e in d['elems']:
            if e.get('I_ros') is not None:
                Ii = e['I_ros']
            elif e.get('I_model') is not None:
                Ii = rot_tensor_model_to_ros(e['I_model'])
            elif e['bbox'] is not None:
                Ii = box_inertia(e['mass'], bbox_r(e['bbox'])[1])
            else:
                Ii = [[0.0] * 3 for _ in range(3)]
            dv = [pos_r(e)[k] - gorg[ln][k] - com[k] for k in range(3)]
            d2 = sum(x * x for x in dv)
            for i in range(3):
                for j in range(3):
                    I[i][j] += Ii[i][j] + e['mass'] * ((d2 if i == j else 0.0) - dv[i] * dv[j])
        src_ = 'CAD'
        dk = {'link2': ('Joint1', 'C12', add3(j1, (0, 0, C1_Z))), 'link3': ('Joint2', 'C12', j2), 'link4': ('Joint3', 'C34', j3)}.get(ln)
        if dk:                                                   # ROBOTIS 표로 링크째 바꿈 (CAD 값은 비교용으로 로그)
            tb, rot, corg = docs[dk[0]], C_ROT[dk[1]], dk[2]
            cad = (m, com)
            m = tb['mass'] * 1e-3
            com = [corg[r] + sum(rot[r][c] * tb['cog'][c] for c in range(3)) * S - gorg[ln][r] for r in range(3)]
            I = [[sum(rot[a][i_] * tb['I'][i_][j_] * rot[b][j_] for i_ in range(3) for j_ in range(3)) * 1e-9 for b in range(3)] for a in range(3)]
            src_ = f"ROBOTIS 표 {dk[0]} (CAD {cad[0] * 1000:.1f} g, 무게중심 {[round(x * 1000, 1) for x in cad[1]]} mm)"
        inert[ln] = dict(mass=m, com=com, I=I, src=src_)
        ev = sorted([I[0][0], I[1][1], I[2][2]])
        L(f'  {ln}: 질량 {m * 1000:.1f} g, 무게중심 (링크) ({com[0]:.4f}, {com[1]:.4f}, {com[2]:.4f}), Ixx {I[0][0]:.3e} Iyy {I[1][1]:.3e} Izz {I[2][2]:.3e}, '
          f'부품 {len(d["elems"])}, {src_}')
        assert ev[0] + ev[1] >= ev[2] * 0.999 and ev[0] > 0, f'{ln} 관성 비정상'
    m_tot = sum(v['mass'] for v in inert.values())
    m_src = sum(it['mass_est'] for it in src['items']) + sum(p['mass'] for p in src['parts']) + sum(x['mass'] for x in src['extra_masses'])
    m_arm = link1_g * 1e-3 + sum(inert[k]['mass'] for k in ('link2', 'link3', 'link4')) + m4
    L(f"질량 합 {m_tot * 1000:.1f} g (차체 모델 추정 {m_src:.1f} g). RM-X52 {m_arm * 1000:.1f} g (ROBOTIS {RB['total_g']} g), "
      f"PLA {PM['pla_total_g']['value']} g")
    assert abs(m_arm * 1000 - RB['total_g']) < 0.05
    # 로봇 전체 무게중심 (홈 자세) 과 정적 전복각 (바퀴 접지점: x ±0.1, y ±(바퀴 중심 y), z 지면)
    cg = [sum(v['mass'] * (gorg[k][i] + v['com'][i]) for k, v in inert.items()) / m_tot for i in range(3)]
    gz_ = src['ground_z'] * S
    h = cg[2] - gz_
    wx, wy = origin['wheel_fl'][0], origin['wheel_fl'][1]
    tip = dict(front=math.degrees(math.atan((wx - cg[0]) / h)), rear=math.degrees(math.atan((wx + cg[0]) / h)),
               side=math.degrees(math.atan((wy - abs(cg[1])) / h)))
    L(f"전체 무게중심 (base_link, 홈 자세) ({cg[0]:.4f}, {cg[1]:.4f}, {cg[2]:.4f}) m, 지면 위 {h:.4f} m, "
      f"정적 전복각 앞 {tip['front']:.1f}° / 뒤 {tip['rear']:.1f}° / 옆 {tip['side']:.1f}°")

    # ---- 겉모양 메쉬 (링크·색별 STL) ----
    L('\n겉모양 메쉬:')
    vis = OrderedDict((k, []) for k in origin)
    tri_tot = 0

    def color_of(e):
        if e['color'] is not None:
            c = e['color']
        elif e['name'].startswith(('DC12', 'XM')):
            c = (0.15, 0.15, 0.17)
        elif e['name'].startswith(('WBH', 'NUT2', 'DC12_A01_SPACER')):
            c = (0.35, 0.35, 0.37)
        elif e['name'].startswith('PR33_SPD'):
            c = (0.25, 0.25, 0.25)
        else:
            c = (0.78, 0.79, 0.81)
        return tuple(round(round(x / 0.05) * 0.05, 2) for x in c)

    for ln, d in links.items():
        groups = OrderedDict()
        for e in d['elems']:
            if e['kind'] == 'extra':
                continue
            groups.setdefault(color_of(e), []).append(e)
        kind = 'base' if ln == 'base_link' else ('wheel' if ln.startswith('wheel') else ('finger' if ln in FINGER_PARTS else 'arm'))
        gm = []
        for col, es in groups.items():
            me = Mesh.Mesh()
            for e in es:
                if e['mesh_obj']:
                    if e['name'] in wmesh:
                        m2 = wmesh[e['name']].copy()
                    else:
                        mo = doc.getObject(e['mesh_obj'])
                        m2 = mo.Mesh.copy()
                        m2.Placement = App.Placement()
                        m2.transform(mo.Placement.toMatrix())
                else:
                    sh = shape_of(e)
                    if not sh.Faces:
                        continue
                    ld = max(0.05, min(0.5, sh.BoundBox.DiagonalLength / 400))
                    m2 = MeshPart.meshFromShape(Shape=sh, LinearDeflection=ld, AngularDeflection=math.radians(25), Relative=False)
                me.addMesh(m2)
            if me.CountFacets:
                gm.append((col, es, me))
        n_all = sum(me.CountFacets for _, _, me in gm)
        for gi, (col, es, me) in enumerate(gm):
            share = max(300, int(VIS_BUDGET[kind] * me.CountFacets / n_all))     # 링크 상한을 색 묶음 크기에 비례해 나눔
            if me.CountFacets > share:
                n0 = me.CountFacets
                me.decimate(0.2, min(0.97, 1.0 - share / me.CountFacets))
                L(f'    {ln} 색 {col}: 삼각형 {n0} -> {me.CountFacets} (줄임)')
            me.transform(to_link_matrix(gorg[ln]))
            fn = f'{ln}_{gi}.stl'
            me.write(os.path.join(MESH_DIR, fn))
            vis[ln].append(dict(file=f'meshes/visual/{fn}', color=col, tris=me.CountFacets, names=[e['name'] for e in es]))
            tri_tot += me.CountFacets
        L(f'  {ln}: STL {len(vis[ln])}개, 삼각형 {sum(v["tris"] for v in vis[ln])}')
    L(f'  겉모양 삼각형 합계 {tri_tot}')

    # ---- 충돌 형상 (상자·원통) ----
    L('\n충돌 형상:')
    coll = OrderedDict((k, []) for k in origin)

    def add_box(ln, bb, why):
        c, sz = bbox_r(bb)
        if min(sz) <= 0:
            return
        coll[ln].append(dict(type='box', xyz=sub(c, gorg[ln]), size=sz, why=why))

    def obj_bb(name):
        b = Part.getShape(doc.getObject(name), '', needSubElement=False, transform=True).BoundBox
        return [b.XMin, b.XMax, b.YMin, b.YMax, b.ZMin, b.ZMax]

    # 차체: 몸통 (하판 + 벽·버팀벽 + 윗판, 안쪽 부품 포함) 상자 1
    sw = [obj_bb('SideWall_L'), obj_bb('SideWall_R')]
    bp = [obj_bb('BasePlate_Front'), obj_bb('BasePlate_Rear')]
    xw = max(-sw[0][0], sw[1][1])
    add_box('base_link', [-xw, xw, min(b[2] for b in bp), max(b[3] for b in bp), -9.0, 89.0], '하판·벽·버팀벽·윗판 (속 포함)')
    for nm in ('Motor_L1', 'Motor_L2', 'Motor_L3', 'Motor_R1', 'Motor_R2', 'Motor_R3', 'OpenCR_Bottom', 'TFmini_Front', 'Lidar_Bracket',
               'Profile_L', 'Profile_R', 'Profile_Cross', 'D435_Front', 'D435_Rear', 'Arm_Holder', 'RealSense_Bracket', 'LidarMount_F', 'LidarMount_R'):
        bb = obj_bb(nm)
        if nm == 'Arm_Holder':
            bb[4] = 89.0               # 홀더는 윗판 위만
        if nm.startswith('Motor_'):    # 혼 Ø8 허브·Ø4.5 보스 (혼 면 밖 4.7 mm) 는 바퀴 허브 안으로 들어가므로 상자는 혼 면까지
            hf = abs(src['joints']['wheels'][nm[6:]]['c'][0]) - src['wheel']['center']
            bb[0], bb[1] = (max(bb[0], -hf), bb[1]) if bb[0] < 0 else (bb[0], min(bb[1], hf))
        add_box('base_link', bb, nm)
    # 퍽 컵 12개: 바닥판 + 벽 4 (두께 2.5, 안쪽 위 38 -> 바닥 32 의 평균), 뒤 줄 받침
    cb = obj_bb('Puck_Cups')
    L(f'  Puck_Cups bbox {[round(x, 2) for x in cb]}')
    assert abs(cb[0] + 120) < 0.01 and abs(cb[1] - 120) < 0.01 and abs(cb[5] - 169) < 0.01
    rows = [(-42.0, -2.0, 89.0), (-102.0, -62.0, 129.0)]          # (y0, y1, 컵 바닥 z)
    add_box('base_link', [-120.0, 120.0, -102.0, -62.0, 89.0, 129.0], '퍽 컵 뒤 줄 받침')
    for y0, y1, z0 in rows:
        for i in range(6):
            x0 = -120.0 + 40.0 * i
            x1 = x0 + 40.0
            add_box('base_link', [x0, x1, y0, y1, z0, z0 + 5.0], '컵 바닥')
            t = 2.5
            add_box('base_link', [x0, x0 + t, y0, y1, z0 + 5, z0 + 40], '컵 벽')
            add_box('base_link', [x1 - t, x1, y0, y1, z0 + 5, z0 + 40], '컵 벽')
            add_box('base_link', [x0 + t, x1 - t, y0, y0 + t, z0 + 5, z0 + 40], '컵 벽')
            add_box('base_link', [x0 + t, x1 - t, y1 - t, y1, z0 + 5, z0 + 40], '컵 벽')

    # 팔·집게: 부품마다. 꽉 찬 부품은 bbox, 속이 빈 부품 (L 자 손가락 등) 은 긴 축 (손가락은 두 축) 으로 잘라 조각 bbox
    def boxes_of(sh, two_axes=False, cell=10.0):
        b = sh.BoundBox
        vol = sum(abs(s_.Volume) for s_ in sh.Solids)
        bvol = b.XLength * b.YLength * b.ZLength
        if vol / bvol > 0.45 and not two_axes:
            return [[b.XMin, b.XMax, b.YMin, b.YMax, b.ZMin, b.ZMax]]
        dims = sorted([(b.XLength, 0), (b.YLength, 1), (b.ZLength, 2)], reverse=True)
        cuts = [dims[0]] + ([dims[1]] if two_axes else [])
        lo, hi = [b.XMin, b.YMin, b.ZMin], [b.XMax, b.YMax, b.ZMax]
        cells = [(list(lo), list(hi))]
        for ln_, axi in cuts:
            n = max(1, math.ceil(ln_ / cell))
            out = []
            for clo, chi in cells:
                for k in range(n):
                    a0, a1 = lo[axi] + ln_ * k / n, lo[axi] + ln_ * (k + 1) / n
                    nlo, nhi = list(clo), list(chi)
                    nlo[axi], nhi[axi] = a0, a1
                    out.append((nlo, nhi))
            cells = out
        res = []
        for clo, chi in cells:
            bx = Part.makeBox(chi[0] - clo[0] + 0.02, chi[1] - clo[1] + 0.02, chi[2] - clo[2] + 0.02, V(clo[0] - 0.01, clo[1] - 0.01, clo[2] - 0.01))
            c_ = sh.common(bx)
            if c_.Solids and sum(abs(s_.Volume) for s_ in c_.Solids) > 0.03 * bx.Volume:
                cb_ = c_.BoundBox
                res.append([cb_.XMin, cb_.XMax, cb_.YMin, cb_.YMax, cb_.ZMin, cb_.ZMax])
        return res

    for ln, d in links.items():
        if ln == 'base_link' or ln.startswith('wheel'):
            continue
        for e in d['elems']:
            if ln == 'link1' and e['kind'] == 'part':
                add_box(ln, e['bbox'], e['name'] + ' (팔 맨 아래 서보)')
                continue
            if e['kind'] == 'extra':
                continue
            sh = shape_of(e)
            if not sh.Solids or sum(abs(s_.Volume) for s_ in sh.Solids) < TINY_MM3:
                continue
            two = ln in FINGER_PARTS and e['name'].startswith('IGP')
            for bb in boxes_of(sh, two_axes=two, cell=8.0 if two else 12.0):
                add_box(ln, bb, e['name'])
    for tag in J['wheels']:
        coll[WHEEL_NAME[tag]].append(dict(type='cylinder', xyz=(0.0, 0.0, 0.0), rpy=(math.pi / 2, 0, 0), radius=W['D'] / 2 * S,
                                          length=W['W'] * S, why='바퀴 (타이어 바깥 원통)'))
    for ln, cs in coll.items():
        L(f'  {ln}: {len(cs)}개')

    # ---- URDF ----
    robot = ET.Element('robot', name='teamrobot_6wd')
    robot.append(ET.Comment(f' 자동 생성: make_urdf.py ({time.strftime("%Y-%m-%d %H:%M")}), 원천 {os.path.basename(SRC)} {src["generated"]}. '
                            f'좌표 x 앞 / y 왼쪽 / z 위, m·kg·rad. 홈 자세 = 모든 관절 0 '))
    mats = OrderedDict()
    for ln, vs in vis.items():
        for v in vs:
            key = 'c_' + ''.join(f'{int(round(c * 100)):03d}' for c in v['color'])
            mats[key] = v['color']
            v['mat'] = key
    for k, c in mats.items():
        m_ = ET.SubElement(robot, 'material', name=k)
        ET.SubElement(m_, 'color', rgba=f'{c[0]:.2f} {c[1]:.2f} {c[2]:.2f} 1')

    def add_link(ln):
        lk = ET.SubElement(robot, 'link', name=ln)
        if ln in inert:
            d = inert[ln]
            ie = ET.SubElement(lk, 'inertial')
            ET.SubElement(ie, 'origin', xyz=fmt(d['com']), rpy='0 0 0')
            ET.SubElement(ie, 'mass', value=f"{d['mass']:.6f}")
            I = d['I']
            ET.SubElement(ie, 'inertia', ixx=f'{I[0][0]:.4e}', ixy=f'{I[0][1]:.4e}', ixz=f'{I[0][2]:.4e}', iyy=f'{I[1][1]:.4e}',
                          iyz=f'{I[1][2]:.4e}', izz=f'{I[2][2]:.4e}')
        for v in vis.get(ln, []):
            ve = ET.SubElement(lk, 'visual')
            ET.SubElement(ve, 'origin', xyz='0 0 0', rpy='0 0 0')
            g = ET.SubElement(ve, 'geometry')
            ET.SubElement(g, 'mesh', filename=v['file'])
            ET.SubElement(ve, 'material', name=v['mat'])
        for c in coll.get(ln, []):
            ce = ET.SubElement(lk, 'collision')
            ET.SubElement(ce, 'origin', xyz=fmt(c['xyz']), rpy=fmt(c.get('rpy', (0, 0, 0))))
            g = ET.SubElement(ce, 'geometry')
            if c['type'] == 'box':
                ET.SubElement(g, 'box', size=fmt(c['size']))
            else:
                ET.SubElement(g, 'cylinder', radius=f"{c['radius']:.5f}", length=f"{c['length']:.5f}")
        return lk

    def add_joint(name, typ, parent, child, xyz, axis=None, rpy=(0, 0, 0), limit=None, dyn=None):
        j = ET.SubElement(robot, 'joint', name=name, type=typ)
        ET.SubElement(j, 'origin', xyz=fmt(xyz), rpy=fmt(rpy))
        ET.SubElement(j, 'parent', link=parent)
        ET.SubElement(j, 'child', link=child)
        if axis is not None:
            ET.SubElement(j, 'axis', xyz=fmt(axis, 3))
        if limit is not None:
            ET.SubElement(j, 'limit', **{k: f'{v:.6f}' for k, v in limit.items()})
        if dyn is not None:
            ET.SubElement(j, 'dynamics', **{k: f'{v:g}' for k, v in dyn.items()})
        return j

    for ln in origin:
        add_link(ln)
    # 지면 기준 좌표 (ROS 내비게이션용). Isaac 은 고정 관절을 부모에 합치므로 base_link 를 뿌리로 두고 base_footprint 를 자식으로
    gz = src['ground_z'] * S
    add_link('base_footprint')
    add_joint('base_footprint_joint', 'fixed', 'base_link', 'base_footprint', (0, 0, gz))
    mw, ma = MOTOR[src['motors']['wheel']], MOTOR[src['motors']['arm']]
    for tag in J['wheels']:
        ln = WHEEL_NAME[tag]
        add_joint(ln + '_joint', 'continuous', 'base_link', ln, origin[ln], axis=(0, 1, 0),
                  limit=dict(effort=mw['effort'], velocity=mw['velocity']), dyn=dict(damping=0.01, friction=0.0))
    # 팔 (ROBOTIS OpenMANIPULATOR-X 이름·간격) + 손목 롤
    add_joint('link1_joint', 'fixed', 'base_link', 'link1', origin['link1'])
    chain = [('joint1', 'link1', 'link2', (0, 0, 1)), ('joint2', 'link2', 'link3', (0, 1, 0)), ('joint3', 'link3', 'link4', (0, 1, 0)),
             ('joint4', 'link4', 'link5', (0, 1, 0)), ('wrist_roll_joint', 'link5', 'gripper_link', (1, 0, 0))]
    for jn, pa, ch, axis in chain:
        lo, hi = ARM_LIMIT[jn]
        add_joint(jn, 'revolute', pa, ch, sub(origin[ch], origin[pa]), axis=axis,
                  limit=dict(lower=lo, upper=hi, effort=ma['effort'], velocity=RB['velocity']), dyn=dict(damping=RB['damping'], friction=0.0))
    for fn, jn in (('gripper_left_link', 'gripper_left_joint'), ('gripper_right_link', 'gripper_right_joint')):
        lo, hi = RB['limit']['gripper']
        add_joint(jn, 'prismatic', 'gripper_link', fn, sub(origin[fn], origin['gripper_link']), axis=FINGER_AXIS[fn],
                  limit=dict(lower=lo, upper=hi, effort=20.0, velocity=RB['velocity']), dyn=dict(damping=RB['damping'], friction=0.0))
    # 집게 끝: ROBOTIS end_effector_link (joint4 + 0.126) 를 손목 롤 만큼 앞으로
    ee = add3(j4, (RB['ee'][0] + DX, 0.0, 0.0))
    add_link('end_effector_link')
    add_joint('end_effector_joint', 'fixed', 'gripper_link', 'end_effector_link', sub(ee, origin['gripper_link']))
    pads = [parts['PR33_SPD-A01'], parts['PR33_SPD-A001']]
    tcp_m = [(pads[0]['c'][k] + pads[1]['c'][k]) / 2 for k in range(3)]
    L(f"end_effector_link {tuple(round(c, 4) for c in ee)} (패드 가운데 {tuple(round(c, 4) for c in r_pt(tcp_m))})")
    # OpenCR IMU (보드 정중앙 U9) 기준 좌표: 축 = 보드 축 (x = micro USB 쪽 짧은 변, y = DYNAMIXEL 포트 반대쪽, z = 부품면)
    M_R = [[0, 1, 0], [-1, 0, 0], [0, 0, 1]]
    imus = OrderedDict()
    for nm_, ob_ in (('imu_link', 'OpenCR_Bottom'), ('imu_top_link', 'OpenCR_Top')):
        pl = doc.getObject(ob_).Placement
        pm = pl.multVec(V(*IMU_LOCAL_MM))
        rm = pl.Rotation.toMatrix()
        Rp = [[rm.A11, rm.A12, rm.A13], [rm.A21, rm.A22, rm.A23], [rm.A31, rm.A32, rm.A33]]
        Rr = [[sum(M_R[i_][k] * Rp[k][j_] for k in range(3)) for j_ in range(3)] for i_ in range(3)]
        rpy = rpy_from_matrix(Rr)
        add_link(nm_)
        add_joint(nm_ + '_joint', 'fixed', 'base_link', nm_, r_pt((pm.x, pm.y, pm.z)), rpy=rpy)
        imus[nm_] = dict(board=ob_, xyz=r_pt((pm.x, pm.y, pm.z)), rpy=rpy)
        L(f"{nm_} ({ob_} U9): 위치 {tuple(round(c, 4) for c in imus[nm_]['xyz'])}, rpy {tuple(round(c, 4) for c in rpy)}")
    # 센서 기준 좌표: <name>_link (x = 광축) + <name>_optical_frame (z = 광축, x 오른쪽, y 아래)
    sens = OrderedDict()
    for sn, sd in src['sensors'].items():
        parent = 'gripper_link' if sd['parent'] == 'arm5' else 'base_link'
        Rm = frame_from_x(r_dir(sd['axis']), up=r_dir(sd.get('up', (0, 0, 1))))      # up: D435 = 35° 기운 위, LDS-03 = 아래 (뒤집음)
        rpy = rpy_from_matrix(Rm)
        add_link(sn + '_link')
        add_joint(sn + '_joint', 'fixed', parent, sn + '_link', sub(r_pt(sd['p']), origin[parent]), rpy=rpy)
        if sd.get('kind') != 'lidar2d' and sn != 'tfmini':     # 광학 좌표는 카메라만
            add_link(sn + '_optical_frame')
            add_joint(sn + '_optical_joint', 'fixed', sn + '_link', sn + '_optical_frame', (0, 0, 0), rpy=(-math.pi / 2, 0, -math.pi / 2))
        sens[sn] = dict(parent=parent, xyz=sub(r_pt(sd['p']), origin[parent]), rpy=rpy, model=sd['model'])
        L(f'센서 {sn}: 부모 {parent}, 위치 {tuple(round(c, 4) for c in sens[sn]["xyz"])}, rpy {tuple(round(c, 4) for c in rpy)}')
    ET.indent(robot, space='  ')
    ET.ElementTree(robot).write(OUT_URDF, encoding='utf-8', xml_declaration=True)
    L(f'\nURDF {OUT_URDF} ({os.path.getsize(OUT_URDF)} bytes)')

    rep = dict(generated=time.strftime('%Y-%m-%d %H:%M:%S'), source=src['generated'], urdf=OUT_URDF, mass_total_kg=m_tot,
               links={k: dict(mass=v['mass'], com=v['com'], I=v['I'], visual=vis.get(k, []), collisions=len(coll.get(k, [])))
                      for k, v in inert.items()},
               origin=origin, geometry_origin=gorg, sensors=sens, imu=imus, ground_z_base=gz, visual_triangles=tri_tot, finger_screws=moved,
               joints=dict(wheels=dict(effort=mw['effort'], velocity=mw['velocity']), arm=dict(effort=ma['effort'], velocity=RB['velocity']),
                           arm_limits=ARM_LIMIT, gripper_limits=RB['limit']['gripper'], gripper_closed=GRIPPER_CLOSED),
               end_effector=ee, cg_home=cg, tip_deg=tip, pla_share_g={n: g * k_pla for n, g in pla_share.items()},
               robotis=dict(link1_g=link1_g, joint4_scale=k_j4, joint4_cog_cad_mm=[x * 1000 for x in c4], joint4_cog_docs_mm=[x * 1000 for x in d4]),
               params={k: v['value'] for k, v in PM.items()})
    json.dump(rep, open(REPORT, 'w', encoding='utf-8'), ensure_ascii=False, indent=1)
    App.closeDocument(doc.Name)
    shutil.rmtree(tmp, ignore_errors=True)
    L(f'\n완료 ({time.time() - t0:.1f}s)')


try:
    main()
except Exception:
    if logf:
        L('!!! 오류')
        L(traceback.format_exc())
finally:
    if logf:
        logf.close()
    os._exit(0)
