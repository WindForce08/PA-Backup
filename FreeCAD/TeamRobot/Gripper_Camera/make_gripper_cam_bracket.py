"""RM-X52 집게 위 Arducam UC-684_B0201 카메라 브래킷 (PLA 출력, M2.5 4점 고정)

카메라 용도: 퍽 색·거리(화면 속 퍽 크기로 거리 계산), 신호등, 마커 인식.
  -> 광축을 사용자 배치(../ArduCam_TF.FCStd)보다 CAM_RAISE 만큼 올리고 CAM_TILT 만큼 아래로 기울인다.
  -> 렌즈·초점 링 앞은 비워 두고, 카메라-집게 위치 관계가 변하지 않게 4점(위 2 + 옆 2)으로 고정한다.

좌표: RM-X52 STEP (X 앞 = 집게 방향, Y 위, Z 오른쪽). 집게 중심축 Y 210.5, Z 0.
고정:
  위 2  : 집게 윗판(IRB)·집게 서보 윗면을 잇는 원래 M2.5x5 2개 (X 187, Z +-8)를 풀고, 브래킷 바닥을 끼워 M2.5x8 로 다시 조임
  옆 2  : IRB 옆벽의 빈 구멍 (X 199, Y 238.5, Z +-16.8) -> 서보 옆 탭, 귀판 + M2.5x8
  카메라: 기판 구멍 4 (28 x 28) -> 받침 기둥 -> 세로판, M2.5x14 + 너트 (나사 머리는 기판 앞, 너트는 세로판 뒤)

실행 (FreeCAD 1.1 AppImage, 창 없이):
  FREECAD_USER_HOME=<임시> QT_QPA_PLATFORM=offscreen <FreeCAD_1.1.4 AppImage> make_gripper_cam_bracket.py
입력 STEP/FCStd 는 읽기만 한다. 출력: GripperCam_Bracket.FCStd/.step, STL/, preview_*.png, build.log, build_report.json
"""
import json
import math
import os
import time
import traceback

HERE = os.path.dirname(os.path.abspath(__file__)) if '__file__' in globals() else os.getcwd()
ARM_STEP = os.path.realpath(os.path.join(HERE, '..', 'Assembly', 'rm-x52.stp'))
CAM_STEP = os.path.realpath(os.path.join(HERE, '..', 'UC-684_B0201.step'))
TF_FC = os.path.realpath(os.path.join(HERE, '..', 'ArduCam_TF.FCStd'))      # 사용자 카메라 배치 (출발점)
OUT_FC = os.path.join(HERE, 'GripperCam_Bracket.FCStd')
OUT_STEP = os.path.join(HERE, 'GripperCam_Bracket.step')
OUT_STL = os.path.join(HERE, 'STL', 'GripperCam_Bracket.stl')
LOG_P = os.path.join(HERE, 'build.log')
REP_P = os.path.join(HERE, 'build_report.json')

# ---------------- 설계 값 ----------------
CAM_RAISE = 10.0        # 렌즈 앞면 중심을 사용자 배치보다 올리는 양
CAM_TILT = 15.0         # 광축을 아래로 기울이는 각 (집게 축 기준)
FOOT_BACK_MIN = 191.0   # 세로판 뒷면이 바닥 윗면에 닿는 X 의 최솟값 (위 나사 머리 X 189.25 + 육각 렌치 여유)
                        # -> 기울이면 세로판 발이 뒤로 가므로 카메라를 앞으로 이만큼 보낸다 (CAM_FWD, 자동 계산, 0.5 단위)
STANDOFF = 4.0          # 기판 뒷면 ~ 세로판 앞면 (뒷면 부품 1.75 + 여유. 커넥터 2개는 세로판 창으로 들어감)
PLATE_T = 4.0           # 세로판 두께
PLATE_TOP = 34.6        # 세로판 윗변 (카메라 로컬 Y, 기판 윗변 34.07)
BOSS_D = 5.0            # 받침 기둥 지름 (아래 오른쪽 구멍 ~ 뒷면 커넥터 3.32 -> 여유 0.82)
CLR = 2.9               # M2.5 통과 구멍
BASE_T = 3.0            # 바닥 두께 (IRB 윗판 위)
BASE_X = (181.0, 205.0) # 바닥 앞뒤 (IRB 윗판 184.5 ~ 210.5, 뒤로 3.5 내밀어 위 나사 구멍 둘레 살 확보)
HALF_W = 19.9           # 바닥·세로판·귀판 바깥 반폭 (Z)
EAR_T = 3.0             # 귀판 두께
EAR_GAP = 0.1           # 귀판 ~ IRB 옆벽 틈
EAR_X = (194.5, 203.5)
EAR_Y0 = 234.0          # 귀판 아래 끝 (구멍 중심 238.5 아래 4.5)
GUSSET = 8.0            # 세로판 앞 삼각 보강 (바닥 위 길이 = 세로판 위 높이)
# 세로판 창 (카메라 로컬 X, Y). 커넥터 B0338 X[-23.42,-9.32] Y[-0.68,9.32], B0336 X[-17.07,-9.87] Y[26.57,30.07]
WIN = {'W1_main_connector': (-25.4, -8.9, -2.7, 11.3), 'W2_small_connector': (-18.1, -9.0, 25.6, 31.0)}
# 플러그 가정 외형 (카메라 로컬): 하우징 안쪽 크기, 하우징 뒤 끝에서 8 mm 뒤까지. 실물 확인 필요
PLUG = (-23.0, -9.8, -0.2, 8.8, 8.0)
SCREW = dict(dk=4.5, k=2.5, d=2.5)          # ISO 4762 M2.5
NUT = dict(s=5.0, m=2.0)                    # ISO 4032 M2.5
TOP_L, SIDE_L, CAM_L = 8.0, 8.0, 14.0
TAP_DEPTH = 3.0                             # XM430 도면 M2.5 탭 깊이 (../6WD_Chassis/build_rover.py XM430)
PLA = 1.24                                  # g/cm3
FOV_DIAG = 120.0                            # B0201 판매 정보 (대각, LN004 렌즈)
PUCK_D = (32.0, 38.0)                       # 화면 검사용 퍽 지름 예시 (퍽 컵 안쪽 38 이하)
EE_FROM_J4 = 126.0                          # ROS open_manipulator_x end_effector_link (J4 + 0.126 m, 확인 필요)

LOGF = open(LOG_P, 'w', encoding='utf-8')
REP = {}


def L(*a):
    LOGF.write(' '.join(str(x) for x in a) + '\n')
    LOGF.flush()


def rep(k, v):
    REP[k] = v


def main():
    import FreeCAD as App
    import Part
    import ImportGui
    import FreeCADGui as Gui
    V = App.Vector
    t0 = time.time()

    def fbb(b):
        return f"X[{b.XMin:.2f},{b.XMax:.2f}] Y[{b.YMin:.2f},{b.YMax:.2f}] Z[{b.ZMin:.2f},{b.ZMax:.2f}]"

    def r3(v):
        return f"({v.x:.2f}, {v.y:.2f}, {v.z:.2f})"

    def box(x0, x1, y0, y1, z0, z1):
        return Part.makeBox(x1 - x0, y1 - y0, z1 - z0, V(x0, y0, z0))

    def cyl(d, p0, p1):
        p0, p1 = V(*p0), V(*p1)
        return Part.makeCylinder(d / 2, (p1 - p0).Length, p0, p1 - p0)

    def gshape(o):
        s = Part.getShape(o, '', needSubElement=False, transform=False).copy()
        s.Placement = o.getGlobalPlacement()
        return s

    def leaves(o):
        if o.TypeId == 'Part::Feature':
            return [o]
        out = []
        for c in getattr(o, 'Group', []):
            out += leaves(c)
        return out

    App.ParamGet('User parameter:BaseApp/Preferences/Document').SetBool('CreateBackupFiles', False)
    App.ParamGet('User parameter:BaseApp/Preferences/Mod/Import/hSTEP').SetBool('ReadShowDialogImport', False)
    pi = App.ParamGet('User parameter:BaseApp/Preferences/Mod/Import')
    pi.SetInt('ImportMode', 0)
    pi.SetBool('UseLinkGroup', False)
    App.ParamGet('User parameter:BaseApp/Preferences/View').SetBool('UseNavigationAnimations', False)

    L('=== RM-X52 집게 카메라 브래킷 (UC-684_B0201) ===')
    L('FreeCAD', '.'.join(App.Version()[:3]), ' 시각', time.strftime('%Y-%m-%d %H:%M:%S'))
    for p in (ARM_STEP, CAM_STEP, TF_FC):
        L(f'  입력(읽기 전용) {p} {os.path.getsize(p)} B')
    rep('generated', time.strftime('%Y-%m-%d %H:%M:%S'))

    # ---- 0. 사용자 배치 읽기 ----
    tf = App.openDocument(TF_FC, True)          # 숨김으로 열고 저장하지 않음
    tfc = [o for o in tf.Objects if o.TypeId == 'App::Part' and o.Label.startswith('UC-684')
           and not [p for p in o.InList if p.TypeId == 'App::Part']]
    assert len(tfc) == 1, 'ArduCam_TF.FCStd 에서 카메라 루트를 찾지 못함'
    P_TF = App.Placement(tfc[0].Placement)
    L(f'\n[0] 사용자 배치 ArduCam_TF.FCStd: {tfc[0].Label} {P_TF}')
    App.closeDocument(tf.Name)

    doc = App.newDocument('GripperCam_Bracket')
    doc.Label = 'GripperCam_Bracket'

    def import_step(path):
        before = set(o.Name for o in doc.Objects)
        ImportGui.insert(path, doc.Name)
        new = [o for o in doc.Objects if o.Name not in before]
        roots = [o for o in new if o.TypeId == 'App::Part' and not [p for p in o.InList if p in new]]
        assert len(roots) == 1
        return roots[0], new

    # ---- 1. 카메라 STEP 측정 (로컬) ----
    cam_root, cam_new = import_step(CAM_STEP)
    cby = {o.Label: o for o in cam_new if o.TypeId == 'Part::Feature'}
    pcb = gshape(cby['UC-684_B0337'])
    zf = [f for f in pcb.Faces if isinstance(f.Surface, Part.Plane) and f.Area > 1000]
    PCB_BACK = min(f.BoundBox.ZMin for f in zf)
    PCB_FRONT = max(f.BoundBox.ZMax for f in zf)
    holes = sorted({(round(f.Surface.Center.x, 3), round(f.Surface.Center.y, 3)) for f in pcb.Faces
                    if isinstance(f.Surface, Part.Cylinder) and abs(f.Surface.Radius - 1.75) < 1e-3})
    lens = gshape(cby['UC-684_B0334'])
    lc = [f.Surface.Center for f in lens.Faces if isinstance(f.Surface, Part.Cylinder) and abs(f.Surface.Radius - 7.0) < 1e-3][0]
    LENS_FRONT = V(lc.x, lc.y, lens.BoundBox.ZMax)
    conn = {k: gshape(cby[k]).BoundBox for k in ('UC-684_B0338', 'UC-684_B0336')}
    back_min = {lab: gshape(o).BoundBox.ZMin for lab, o in cby.items() if gshape(o).BoundBox.ZMax <= PCB_BACK + 0.05}
    L('\n[1] 카메라 STEP (로컬, 광축 +Z)')
    L(f'  기판 뒷면 z {PCB_BACK:.3f}, 앞면 z {PCB_FRONT:.3f}, 구멍 Ø3.5 {holes}, 렌즈 앞면 중심 {r3(LENS_FRONT)}')
    for k, b in conn.items():
        L(f'  뒷면 커넥터 {k}: {fbb(b)}')
    deep = sorted(((z, k) for k, z in back_min.items()), key=lambda t: t[0])[:4]
    L(f'  뒷면 부품 가장 깊은 것 (z): {[(k, round(z, 2)) for z, k in deep]}')
    assert len(holes) == 4 and abs(holes[3][0] - holes[0][0] - 28) < 1e-3 and abs(holes[3][1] - holes[0][1] - 28) < 1e-3
    z_front = PCB_BACK - STANDOFF          # 세로판 앞면 (로컬 z)
    z_back = z_front - PLATE_T
    non_window = [(k, z) for k, z in back_min.items() if k not in ('UC-684_B0338', 'UC-684_B0336')]
    worst = min(non_window, key=lambda t: t[1])
    L(f'  세로판 앞면 z {z_front:.3f} -> 창 밖 뒷면 부품 최저 {worst[0]} z {worst[1]:.3f}, 틈 {worst[1] - z_front:.3f}')
    assert worst[1] - z_front > 0.5
    rep('camera_local', dict(pcb_back=PCB_BACK, pcb_front=PCB_FRONT, holes=holes, lens_front=list(LENS_FRONT),
                             connectors={k: [b.XMin, b.XMax, b.YMin, b.YMax, b.ZMin, b.ZMax] for k, b in conn.items()}))

    # ---- 2. 카메라 자세: 사용자 배치 -> 렌즈 앞면 중심 기준으로 아래로 CAM_TILT, 위로 CAM_RAISE, 앞으로 CAM_FWD ----
    pivot = P_TF.multVec(LENS_FRONT)
    rot = App.Rotation(V(0, 0, 1), -CAM_TILT)          # STEP +Z 축 회전 - 방향 = 집게 쪽(아래)으로 숙임
    P_rot = App.Placement(pivot, rot).multiply(App.Placement(-pivot, App.Rotation()))

    def cam_place(fwd):
        return App.Placement(V(fwd, CAM_RAISE, 0), App.Rotation()).multiply(P_rot).multiply(P_TF)

    # ---- 3. 집게 STEP 측정 ----
    arm_root, arm_new = import_step(ARM_STEP)
    top_of = {}                                   # 잎 객체 -> 팔 루트 바로 아래 부품 이름
    for ch in arm_root.Group:
        for x in leaves(ch):
            top_of[x.Name] = ch.Label
    aby = {}
    for o in arm_new:
        aby.setdefault(o.Label, []).append(o)
    irb = [gshape(aby[k][0]) for k in ('IRB-A01_OPEN', 'IRB-A02_OPEN')]
    IRB_TOP = max(f.BoundBox.YMax for s in irb for f in s.Faces
                  if isinstance(f.Surface, Part.Plane) and abs(f.normalAt(0, 0).y - 1) < 1e-6)
    IRB_OUT = max(f.BoundBox.ZMax for f in irb[1].Faces
                  if isinstance(f.Surface, Part.Plane) and abs(f.normalAt(0, 0).z - 1) < 1e-6 and f.BoundBox.YMax > 240)
    top_holes = sorted({(round(f.Surface.Center.x, 2), round(f.Surface.Center.z, 2)) for s in irb for f in s.Faces
                        if isinstance(f.Surface, Part.Cylinder) and abs(abs(f.Surface.Axis.y) - 1) < 1e-6 and f.BoundBox.YMin > 245})
    side_holes = sorted({(round(f.Surface.Center.x, 2), round(f.Surface.Center.y, 2)) for s in irb for f in s.Faces
                         if isinstance(f.Surface, Part.Cylinder) and abs(abs(f.Surface.Axis.z) - 1) < 1e-6 and f.Surface.Radius < 1.5})
    servo_part = [o for o in aby['DC12_STD001'] if o.TypeId == 'App::Part'][0]
    servo_case = max((gshape(o) for o in leaves(servo_part)), key=lambda s: s.Volume if s.Solids else 0)
    SERVO_TOP = servo_case.BoundBox.YMax
    SERVO_SIDE = servo_case.BoundBox.ZMax
    tap_bot = min(f.BoundBox.YMin for f in servo_case.Faces if isinstance(f.Surface, Part.Cylinder)
                  and abs(abs(f.Surface.Axis.y) - 1) < 1e-6 and abs(f.Surface.Center.x - 187) < 0.01)
    # 탭 입구 모따기 (탭 원통이 시작하는 곳 ~ 서보 면): 차체 모델의 나사 물림 비교값에서 뺀다
    TOP_ENTRY = SERVO_TOP - max(f.BoundBox.YMax for f in servo_case.Faces if isinstance(f.Surface, Part.Cylinder)
                                and abs(f.Surface.Radius - 1.025) < 1e-3 and abs(abs(f.Surface.Axis.y) - 1) < 1e-6
                                and abs(f.Surface.Center.x - 187) < 0.01)
    SIDE_ENTRY = SERVO_SIDE - max(f.BoundBox.ZMax for f in servo_case.Faces if isinstance(f.Surface, Part.Cylinder)
                                  and abs(f.Surface.Radius - 1.025) < 1e-3 and abs(abs(f.Surface.Axis.z) - 1) < 1e-6
                                  and abs(f.Surface.Center.x - 199) < 0.01 and abs(f.Surface.Center.y - 238.5) < 0.01)
    # 원래 위 나사 2개 (풀어서 M2.5x8 로 바꿈)
    orig_top = [o for o in arm_new if o.TypeId == 'App::Part' and o.Label.startswith('WBH_M2_5X')
                and abs(o.getGlobalPlacement().Base.x - 187) < 0.01 and o.getGlobalPlacement().Base.y > 245]
    used_side = [o for o in arm_new if o.TypeId == 'App::Part' and o.Label.startswith('WBH_M2_5X')
                 and abs(abs(o.getGlobalPlacement().Base.z) - 16.78) < 0.1]
    L('\n[2] 집게 STEP 측정')
    L(f'  IRB 윗판 윗면 Y {IRB_TOP:.3f}, 옆벽 바깥 Z +-{IRB_OUT:.3f}, 서보 윗면 Y {SERVO_TOP:.3f}, 서보 옆면 Z +-{SERVO_SIDE:.3f}')
    L(f'  IRB 윗판 구멍 (X, Z): {top_holes} / 서보 윗면 탭 바닥 Y {tap_bot:.3f} (탭 길이 {SERVO_TOP - tap_bot:.2f})')
    L(f'  IRB 옆벽 구멍 (X, Y): {side_holes}')
    L(f'  원래 위 나사 (풀 것): {[(o.Label, r3(o.getGlobalPlacement().Base)) for o in orig_top]}')
    L(f'  원래 옆 나사 (그대로): {sorted({(round(o.getGlobalPlacement().Base.x, 1), round(o.getGlobalPlacement().Base.y, 1)) for o in used_side})}')
    assert abs(IRB_TOP - 248.3) < 1e-3 and abs(IRB_OUT - 16.8) < 1e-3 and top_holes == [(187.0, -8.0), (187.0, 8.0)]
    assert (199.0, 238.5) in side_holes and len(orig_top) == 2
    assert not [o for o in used_side if abs(o.getGlobalPlacement().Base.x - 199) < 0.5], 'X 199 옆 구멍에 이미 나사가 있음'
    base_top = IRB_TOP + BASE_T
    rep('gripper', dict(irb_top=IRB_TOP, irb_side_out=IRB_OUT, servo_top=SERVO_TOP, servo_side=SERVO_SIDE, tap_bottom=tap_bot,
                        top_holes=top_holes, side_holes=side_holes, removed_screws=[o.Label for o in orig_top]))

    # ---- 4. 카메라 앞뒤 위치 (세로판 발이 위 나사를 덮지 않게) ----
    def foot_x(P, z_local):
        n = P.Rotation.multVec(V(0, 0, 1))
        p0 = P.multVec(V(LENS_FRONT.x, LENS_FRONT.y, z_local))
        return p0.x - (n.y / n.x) * (base_top - p0.y)          # 광축 n = (cos t, -sin t, 0) 에 수직인 면

    fb0 = foot_x(cam_place(0.0), z_back)
    CAM_FWD = max(0.0, math.ceil((FOOT_BACK_MIN - fb0) * 2) / 2)
    P_cam = cam_place(CAM_FWD)
    cam_root.Placement = P_cam
    FOOT_BACK = foot_x(P_cam, z_back)
    FOOT_FRONT = foot_x(P_cam, z_front)
    LF = P_cam.multVec(LENS_FRONT)
    AX = P_cam.Rotation.multVec(V(0, 0, 1))
    L('\n[3] 카메라 자세')
    L(f'  기울기 {CAM_TILT}° 아래, 올림 {CAM_RAISE}, 앞으로 {CAM_FWD} (세로판 뒷면 발 X {fb0:.2f} -> {FOOT_BACK:.2f}, 기준 >= {FOOT_BACK_MIN})')
    L(f'  카메라 루트 Placement {P_cam}')
    L(f'  렌즈 앞면 중심 {r3(LF)} (사용자 배치 {r3(pivot)}), 광축 {r3(AX)} = 아래로 {math.degrees(math.atan2(-AX.y, AX.x)):.2f}°')
    assert abs(LF.z) < 1e-6 and abs(math.degrees(math.atan2(-AX.y, AX.x)) - CAM_TILT) < 1e-6

    # ---- 5. 브래킷 형상 ----
    M = P_cam.toMatrix()

    def G(s):
        return s.transformed(M, True)

    xc = LENS_FRONT.x
    plate = G(box(xc - HALF_W, xc + HALF_W, -80.0, PLATE_TOP, z_back, z_front))
    plate = plate.cut(box(100, 300, 150, IRB_TOP, -50, 50))                 # 바닥 아래로 나간 부분 잘라냄
    bosses = [G(cyl(BOSS_D, (hx, hy, z_front - 0.5), (hx, hy, PCB_BACK))) for hx, hy in holes]
    base = box(BASE_X[0], BASE_X[1], IRB_TOP, base_top, -HALF_W, HALF_W)
    ear_in = IRB_OUT + EAR_GAP
    ears = [box(EAR_X[0], EAR_X[1], EAR_Y0, base_top, ear_in, ear_in + EAR_T),
            box(EAR_X[0], EAR_X[1], EAR_Y0, base_top, -ear_in - EAR_T, -ear_in)]
    tn = math.tan(math.radians(CAM_TILT))
    gp = [V(FOOT_FRONT - 2.0, base_top - 0.8, -HALF_W), V(FOOT_FRONT + GUSSET, base_top - 0.8, -HALF_W),
          V(FOOT_FRONT + GUSSET, base_top, -HALF_W), V(FOOT_FRONT + GUSSET * tn, base_top + GUSSET, -HALF_W),
          V(FOOT_FRONT - 2.0 + GUSSET * tn, base_top + GUSSET, -HALF_W)]
    gusset = Part.Face(Part.makePolygon(gp + [gp[0]])).extrude(V(0, 0, 2 * HALF_W))
    body = base.fuse(ears + [plate, gusset] + bosses).removeSplitter()
    cut = [G(cyl(CLR, (hx, hy, z_back - 1.0), (hx, hy, PCB_BACK + 0.01))) for hx, hy in holes]
    cut += [G(box(x0, x1, y0, y1, z_back - 1.0, z_front + 0.3)) for x0, x1, y0, y1 in WIN.values()]
    cut += [cyl(CLR, (hx, IRB_TOP - 1, hz), (hx, base_top + 1, hz)) for hx, hz in top_holes]
    cut += [cyl(CLR, (199.0, 238.5, s * (ear_in - 1)), (199.0, 238.5, s * (ear_in + EAR_T + 1))) for s in (1, -1)]
    body = body.cut(Part.makeCompound(cut)).removeSplitter()
    assert body.isValid() and len(body.Solids) == 1, '브래킷이 하나의 유효한 솔리드가 아님'
    bb = body.BoundBox
    vol = body.Volume
    L('\n[4] 브래킷')
    L(f'  {fbb(bb)} 크기 {bb.XLength:.1f} x {bb.YLength:.1f} x {bb.ZLength:.1f}, 부피 {vol / 1000:.2f} cm3 '
      f'-> PLA 100% {vol / 1000 * PLA:.1f} g, 면 {len(body.Faces)}')
    L(f'  세로판: 두께 {PLATE_T}, 기판 뒷면에서 {STANDOFF} 뒤, 발 X {FOOT_BACK:.2f} ~ {FOOT_FRONT:.2f} (바닥 윗면 Y {base_top:.2f})')
    L(f'  창: {WIN}')
    rep('bracket', dict(bbox=[bb.XMin, bb.XMax, bb.YMin, bb.YMax, bb.ZMin, bb.ZMax], volume_mm3=vol, mass_g_100=vol / 1000 * PLA,
                        foot_back_x=FOOT_BACK, foot_front_x=FOOT_FRONT, base_top=base_top))

    # ---- 6. 나사·너트·플러그 ----
    def shcs(head_p, axis, Lsh):
        a = V(*axis)
        a.normalize()
        hp = V(*head_p)
        head = Part.makeCylinder(SCREW['dk'] / 2, SCREW['k'], hp, -a)
        sh = Part.makeCylinder(SCREW['d'] / 2, Lsh, hp, a)
        return head.fuse(sh).removeSplitter()

    def hexnut(local_c, z0):
        r = NUT['s'] / math.sqrt(3)
        pts = [V(local_c[0] + r * math.cos(math.radians(90 + 60 * i)), local_c[1] + r * math.sin(math.radians(90 + 60 * i)), z0)
               for i in range(6)]
        n = Part.Face(Part.makePolygon(pts + [pts[0]])).extrude(V(0, 0, -NUT['m']))
        return G(n.cut(Part.makeCylinder(SCREW['d'] / 2, NUT['m'] + 2, V(local_c[0], local_c[1], z0 + 1), V(0, 0, -1))))

    fasteners = {}
    for i, (hx, hz) in enumerate(top_holes):
        fasteners[f'M25x8_Top_{i + 1}'] = shcs((hx, base_top, hz), (0, -1, 0), TOP_L)
    for i, s in enumerate((1, -1)):
        fasteners[f'M25x8_Side_{i + 1}'] = shcs((199.0, 238.5, s * (ear_in + EAR_T)), (0, 0, -s), SIDE_L)
    for i, (hx, hy) in enumerate(holes):
        fasteners[f'M25x14_Cam_{i + 1}'] = G(shcs((hx, hy, PCB_FRONT), (0, 0, -1), CAM_L))
        fasteners[f'M25_Nut_Cam_{i + 1}'] = hexnut((hx, hy), z_back)
    plug = G(box(PLUG[0], PLUG[1], PLUG[2], PLUG[3], conn['UC-684_B0338'].ZMin - PLUG[4], conn['UC-684_B0338'].ZMin))

    # ---- 7. 문서 객체 ----
    for o in orig_top:
        o.Visibility = False
        for c in leaves(o):
            c.Visibility = False
    g_new = doc.addObject('App::DocumentObjectGroup', 'Bracket_Assembly')
    g_new.Label = 'Bracket_Assembly (브래킷·나사·너트)'
    br = doc.addObject('Part::Feature', 'GripperCam_Bracket')
    br.Shape = body
    br.Label = 'GripperCam_Bracket'
    br.Label2 = f'PLA. 카메라 아래로 {CAM_TILT:g}°, 렌즈 +{CAM_RAISE:g} 위, +{CAM_FWD:g} 앞. 위 M2.5x8 2 + 옆 M2.5x8 2'
    g_new.addObject(br)
    fobj = {}
    for k, s in fasteners.items():
        o = doc.addObject('Part::Feature', k)
        o.Shape = s
        g_new.addObject(o)
        fobj[k] = o
    po = doc.addObject('Part::Feature', 'Plug_Envelope_Assumed')
    po.Shape = plug
    po.Label2 = '뒷면 커넥터 플러그 가정 외형 (실물 확인 필요). 검사용'
    g_new.addObject(po)
    # 보조선: 광축, 세로 화각 (보수 f-theta / 핀홀), 집게 축
    vh_ft = FOV_DIAG * 9 / math.hypot(16, 9) / 2
    vh_ph = math.degrees(math.atan(math.tan(math.radians(FOV_DIAG / 2)) * 9 / math.hypot(16, 9)))
    lines = []
    for ang, ln in [(0, 260), (vh_ft, 200), (-vh_ft, 200), (vh_ph, 160), (-vh_ph, 160)]:
        d = App.Rotation(V(0, 0, 1), ang).multVec(AX)
        lines.append(Part.LineSegment(LF, LF + d * ln).toShape())
    fov = doc.addObject('Part::Feature', 'FOV_Lines')
    fov.Shape = Part.makeCompound(lines)
    fov.Label2 = f'광축 + 세로 반화각 {vh_ft:.1f}° (f-theta 가정) / {vh_ph:.1f}° (핀홀 가정)'
    gax = doc.addObject('Part::Feature', 'Gripper_Axis')
    gax.Shape = Part.LineSegment(V(148, 210.5, 0), V(520, 210.5, 0)).toShape()
    doc.recompute()

    # ---- 8. 검사 ----
    L('\n[5] 간섭 검사 (겹침 부피 mm3, 0.001 넘으면 실패)')
    cam_solids = [(o.Label, gshape(o)) for o in cam_new if o.TypeId == 'Part::Feature']
    removed = set()
    for o in orig_top:
        removed |= {c.Name for c in leaves(o)}
    arm_solids = []
    for o in arm_new:
        if o.TypeId == 'Part::Feature' and o.Name not in removed:
            s = gshape(o)
            if s.Solids:
                arm_solids += [(top_of.get(o.Name, o.Label), so) for so in s.Solids]
    fails = []

    def common_v(a, s):
        """겹침 부피. OCC 가 면이 딱 맞는 경우 경고 없이 0 을 돌려주는 일이 있어 (위 나사 Z+8 ~ 서보, 2026-10-21),
        0 이면 a 를 1e-5 mm 옮겨 한 번 더 계산한다. 면이 닿게 설계한 곳은 옮기면서 생긴 겹침(접촉 면적 x 1e-5)이 생기므로
        다시 계산한 값은 0.01 이 넘을 때만 받는다. 격자 점 검사(isInside 반복)는 이 PC 에서 SIGKILL 과 겹쳐 쓰지 않는다"""
        v = a.common(s).Volume
        if v <= 1e-3:
            b = a.copy()
            b.translate(V(1e-5, 0, 1e-5))
            v2 = b.common(s).Volume
            v = v2 if v2 > 0.01 else v
        return v

    def overlap(a, others):
        """겹침 부피 (common_v)"""
        out = []
        for lab, s in others:
            if a.BoundBox.intersect(s.BoundBox):
                v = common_v(a, s)
                if v > 1e-3:
                    out.append((lab, round(v, 4)))
        return out

    chk = {}
    chk['bracket_vs_camera'] = overlap(body, cam_solids)
    chk['bracket_vs_arm'] = overlap(body, arm_solids)
    chk['camera_vs_arm'] = []
    for lab, s in cam_solids:
        chk['camera_vs_arm'] += overlap(s, arm_solids)
    chk['plug_vs_bracket_arm'] = overlap(plug, [('bracket', body)] + arm_solids)
    chk['plug_vs_fasteners'] = overlap(plug, [(k, s) for k, s in fasteners.items()])
    cam_f = {k: s for k, s in fasteners.items() if 'Cam' in k}
    chk['cam_fasteners_vs_camera'] = []
    for k, s in cam_f.items():
        chk['cam_fasteners_vs_camera'] += [(k,) + t for t in overlap(s, cam_solids)]
    chk['fasteners_vs_bracket'] = [(k,) + t for k, s in fasteners.items() for t in overlap(s, [('bracket', body)])]
    chk['cam_fasteners_vs_arm'] = [(k,) + t for k, s in cam_f.items() for t in overlap(s, arm_solids)]
    for k, v in chk.items():
        L(f'  {"OK " if not v else "NG "} {k}: {v if v else "0"}')
        if v:
            fails.append(k)
    # 나사 물림: 나사 축 둘레 r 1.14 (탭 Ø2.05 와 나사 Ø2.5 사이) 점 12개를 0.05 간격으로 찍어 어느 부품 안인지 센다
    L('  나사 물림 (축 둘레 r 1.14 점 검사, 0.05 간격):')
    servo_solids = [s for lab, s in arm_solids if lab == 'DC12_STD001']
    other_solids = [(lab, s) for lab, s in arm_solids if lab != 'DC12_STD001'] + [('bracket', body)]
    eng = {}
    for k in [k for k in fasteners if 'Cam' not in k]:
        if 'Top' in k:
            hx, hz = top_holes[int(k[-1]) - 1]
            head, ax = V(hx, base_top, hz), V(0, -1, 0)
            design = SERVO_TOP - (base_top - TOP_L)
        else:
            s_ = 1 if k.endswith('1') else -1
            head, ax = V(199.0, 238.5, s_ * (ear_in + EAR_T)), V(0, 0, -s_)
            design = SERVO_SIDE - (ear_in + EAR_T - SIDE_L)
        u = V(1, 0, 0) if abs(ax.x) < 0.5 else V(0, 1, 0)
        w = ax.cross(u)
        n_eng, hit_other = 0, set()
        for i in range(int(TOP_L / 0.05)):
            c = head + ax * (0.025 + 0.05 * i)
            ring = [c + u * (1.14 * math.cos(math.radians(30 * j))) + w * (1.14 * math.sin(math.radians(30 * j))) for j in range(12)]
            if sum(1 for p in ring if any(s.isInside(p, 1e-4, False) for s in servo_solids)) >= 9:
                n_eng += 1
            for lab, s in other_solids:
                if s.BoundBox.isInside(c) and any(s.isInside(p, 1e-4, False) for p in ring):
                    hit_other.add(lab)
        engl = n_eng * 0.05
        room = TAP_DEPTH - design
        ok = engl >= 1.8 and room > 0.3 and not hit_other
        eng[k] = dict(sampled_len=round(engl, 2), design_len=round(design, 3), tap_room=round(room, 3), other=sorted(hit_other))
        L(f'    {"OK " if ok else "NG "} {k}: 서보 탭 안 {engl:.2f} mm (설계 {design:.2f}, 입구 모따기 제외), 탭 바닥까지 여유 {room:.2f}, '
          f'다른 부품 걸림 {sorted(hit_other) if hit_other else "없음"}')
        if not ok:
            fails.append(k)
    L(f'  원래 위 나사 M2.5x5: 머리 아래 Y {IRB_TOP} -> 끝 Y {IRB_TOP - 5:.2f}, 새 M2.5x8 끝 Y {base_top - TOP_L:.2f} (같은 깊이)')
    rep('checks', dict(overlaps=chk, engagement=eng))

    # 거리 (접촉 설계가 아닌 부품)
    L('\n[6] 가까운 부품까지 거리')
    near = []
    for lab, s in arm_solids:
        if lab in ('IRB-A01_OPEN', 'IRB-A02_OPEN', 'DC12_STD001'):       # 닿게 설계한 부품
            continue
        b = s.BoundBox
        if max(b.XMin - bb.XMax, bb.XMin - b.XMax, b.YMin - bb.YMax, bb.YMin - b.YMax, b.ZMin - bb.ZMax, bb.ZMin - b.ZMax) < 12:
            near.append((round(body.distToShape(s)[0], 3), lab))
    near = sorted(set(near))[:8]
    for d, lab in near:
        L(f'  브래킷 ~ {lab}: {d}')
    rep('nearest', near)
    sc = [round(fasteners[k].distToShape(s)[0], 3) for k in ('M25x8_Side_1', 'M25x8_Side_2') for lab, s in arm_solids
          if lab.startswith('WBH_M2_5X') and abs(s.BoundBox.Center.z) > 11]
    L(f'  새 옆 나사 ~ 원래 옆 나사 (X 187): {min(sc):.3f}')

    # ---- 9. J4 회전 (카메라·브래킷·나사·플러그 vs 링크 3 쪽) ----
    L('\n[7] J4 손목 회전 (축 X 148, Y 210.5 // Z, + = 집게를 위로 듦)')
    moving_names = set()
    for ch in arm_root.Group:
        lv = [x for x in leaves(ch)]
        ss = [gshape(x) for x in lv]
        ss = [s for s in ss if not s.isNull() and s.Solids]
        if ss and Part.makeCompound(ss).BoundBox.XMin >= 145.0 and ch.Label != 'DC12_W-IDLE_ALT002':
            moving_names |= {x.Name for x in lv}
    static = []
    for o in arm_new:
        if o.TypeId == 'Part::Feature' and o.Name not in moving_names:
            s = gshape(o)
            if s.Solids:
                static += [(top_of.get(o.Name, o.Label), so) for so in s.Solids]
    added = [body, plug] + [s for _, s in cam_solids if s.Solids] + list(fasteners.values())
    c4 = V(148.0, 210.5, 0.0)

    def rotz(s, ang):
        m = App.Matrix()
        m.move(-c4)
        r = App.Matrix()
        r.rotateZ(math.radians(ang))
        m = r.multiply(m)
        t = App.Matrix()
        t.move(c4)
        return s.transformed(t.multiply(m), True)

    def hit(ang):
        """겹침 부피 > 0.01 이면 닿음 (common_v)"""
        out = {}
        for s in added:
            rs = rotz(s, ang)
            for lab, st in static:
                if rs.BoundBox.intersect(st.BoundBox):
                    v = common_v(rs, st)
                    if v > 0.01:
                        out[lab] = out.get(lab, 0) + v
        return out

    j4 = {}
    for sign in (1, -1):
        a, first = 0, None
        while abs(a) <= 180:
            h = hit(a)
            if h:
                first = a
                break
            a += 5 * sign
        if first is not None:
            for k in range(1, 6):
                t = first - 5 * sign + k * sign
                h = hit(t)
                if h:
                    first = t
                    break
        j4['up' if sign > 0 else 'down'] = first
        L(f'  {"위로" if sign > 0 else "아래로"}: 첫 접촉 {first}° {sorted((k, round(v, 1)) for k, v in (h or {}).items()) if first is not None else "(180° 까지 없음)"}')
    L('  참고: 카메라 없이 집게 자체는 위로 110°, 아래로 -128° 에서 링크 3 에 닿음 (2026-10-21 분석)')
    rep('j4_first_contact_deg', j4)
    if j4['up'] is not None and j4['up'] < 110:
        fails.append('j4_up')

    # ---- 10. 차체 (요 회전·높이). 팔 홈 자세, 차체 X = STEP Z, 차체 Y = STEP X + 100 (요축), 차체 Z = STEP Y + 85 ----
    allc = Part.makeCompound(added)
    rmax = max(math.hypot(v.X, v.Z) for v in allc.Vertexes)
    far_pts = []
    for s in added:
        for e in s.Edges:
            try:
                ps = e.discretize(8)
            except Part.OCCError:                    # 길이 0 모서리
                ps = [v.Point for v in e.Vertexes]
            for p in ps:
                if math.hypot(p.x, p.z) >= 228:
                    far_pts.append((p.x, p.z))
    prof = [(-120.0, -100.0, -130.75, -110.75), (100.0, 120.0, -130.75, -110.75)]     # build_rover.log Profile_L / R (Z 0 ~ 450)
    yaw_hit = None
    for i in range(0, 361):
        a = math.radians(i * 0.5)
        for x, z in far_pts:
            for sgn in (1, -1):
                rx = z * math.cos(sgn * a) + x * math.sin(sgn * a)
                ry = -z * math.sin(sgn * a) + x * math.cos(sgn * a) + 100.0
                if any(p[0] <= rx <= p[1] and p[2] <= ry <= p[3] for p in prof):
                    yaw_hit = i * 0.5
                    break
            if yaw_hit is not None:
                break
        if yaw_hit is not None:
            break
    L('\n[8] 차체 쪽')
    L(f'  요축(STEP X 0, Z 0)에서 가장 먼 점 {rmax:.2f} -> 세로 프로파일에 처음 닿는 요 각도 ±{yaw_hit} '
      f'(집게는 ±142° 에서 먼저 닿음, build_rover.log)')
    L(f'  홈 자세 최고점 Z (차체) {allc.BoundBox.YMax + 85:.2f} (팔만 335.25), 가로 프로파일 아래 Z 430, D435_Front 아래 Z 427.5')
    rep('rover', dict(yaw_radius=rmax, yaw_first_contact=yaw_hit, top_z_rover=allc.BoundBox.YMax + 85))
    if yaw_hit is not None and yaw_hit <= 142:
        fails.append('yaw')

    # ---- 11. 시야 ----
    L('\n[9] 시야 (렌즈 앞면 중심 기준, 집게를 수평으로 둔 상태, 각도 = 광축에서 아래 +)')
    tilt = CAM_TILT

    def below(p):
        return math.degrees(math.atan2(LF.y - p[1], p[0] - LF.x)) - tilt

    L(f'  대각 화각 {FOV_DIAG}° (판매 정보) -> 16:9 세로 반화각 {vh_ft:.1f}° (f-theta, 보수) ~ {vh_ph:.1f}° (핀홀)')
    pts = [('손가락 끝 윗면', (294.6, 239.5)), ('패드 앞 윗모서리', (292.8, 217.5)), ('패드 가운데 (잡는 곳)', (274.3, 210.5))]
    fv = {}
    for nm, p in pts:
        a = below(p)
        fv[nm] = round(a, 1)
        L(f'  {nm}: 광축 아래 {a:.1f}° -> {"보임" if a <= vh_ft else ("핀홀 가정이면 보임" if a <= vh_ph else "안 보임")}')
    for D in PUCK_D:
        for vh, nm in ((vh_ft, 'f-theta'), (vh_ph, '핀홀')):
            d = 0.0
            while d < 400:
                lo = math.degrees(math.atan2(LF.y - (210.5 - D / 2), 294.6 + d - LF.x)) - tilt
                if lo <= vh:
                    break
                d += 0.5
            fv[f'puck{D:g}_{nm}'] = d
            L(f'  지름 {D:g} 퍽 (집게 축 위) 전체가 보이는 거리: 퍽 중심이 손가락 끝 앞 {d:.1f} mm 이상 ({nm})')
    up_ft, up_ph = vh_ft - tilt, vh_ph - tilt
    L(f'  화면 윗변: 집게 축 수평일 때 수평선 위 {up_ft:.1f}° (f-theta) ~ {up_ph:.1f}° (핀홀). 신호등은 J4 로 집게를 {tilt:g}° 들면 광축이 수평')
    for d in (100, 200, 300, 500):
        L(f'  집게 축 위 손가락 끝 {d} mm 앞 점: 화면 중심에서 {below((294.6 + d, 210.5)):.1f}° 아래')
    rep('view', fv)

    # 카메라 위치 (손-눈 보정 초기값)
    rel_j4 = (LF.x - 148.0, LF.y - 210.5, LF.z)
    rel_ee = (LF.x - 148.0 - EE_FROM_J4, LF.y - 210.5, LF.z)
    L('\n[10] 카메라 위치 (CAD 기준, 렌즈 앞면 중심. 실제 투영 중심은 렌즈 안쪽 -> 보정으로 맞출 것)')
    L(f'  STEP: {r3(LF)}, 광축 {r3(AX)}')
    L(f'  J4 축 기준 (ROS x 앞, y 왼쪽, z 위, m): xyz ({rel_j4[0] / 1000:.4f}, {-rel_j4[2] / 1000:.4f}, {rel_j4[1] / 1000:.4f}), '
      f'rpy (0, {math.radians(tilt):.4f}, 0)')
    L(f'  end_effector_link (J4 + {EE_FROM_J4 / 1000:.3f} m 가정) 기준: xyz ({rel_ee[0] / 1000:.4f}, {-rel_ee[2] / 1000:.4f}, {rel_ee[1] / 1000:.4f}), '
      f'rpy (0, {math.radians(tilt):.4f}, 0)')
    rep('camera_pose', dict(placement=str(P_cam), lens_front=list(LF), axis=list(AX), tilt_deg=tilt, raise_mm=CAM_RAISE, fwd_mm=CAM_FWD,
                            rel_j4_ros_m=[rel_j4[0] / 1000, -rel_j4[2] / 1000, rel_j4[1] / 1000],
                            rel_ee_ros_m=[rel_ee[0] / 1000, -rel_ee[2] / 1000, rel_ee[1] / 1000], rpy=[0, math.radians(tilt), 0]))

    # ---- 12. 출력 (STEP, STL: 아래쪽(-Z) 귀판을 베드에) ----
    import Import
    import MeshPart
    L('\n[11] 내보내기')
    os.makedirs(os.path.dirname(OUT_STL), exist_ok=True)
    Import.export([br], OUT_STEP)
    # 6WD 차체 모델(../6WD_Chassis/build_rover.py)이 읽는 장착 정보. 좌표는 RM-X52 STEP, 카메라에 붙는 것은 카메라 로컬 + 카메라 Placement
    q = P_cam.Rotation.Q
    mount = dict(
        note='make_gripper_cam_bracket.py 출력. RM-X52 STEP 좌표 (X 앞, Y 위, Z 오른쪽). *_local 은 카메라 STEP 로컬 좌표',
        generated=time.strftime('%Y-%m-%d %H:%M:%S'),
        bracket_step=os.path.basename(OUT_STEP), camera_step=os.path.relpath(CAM_STEP, HERE),
        camera_placement=dict(base=list(P_cam.Base), rotation_q=list(q)),
        camera_mass_g_assumed=25.0, camera_mass_note='Arducam B0201 순수 무게 미공개 (배송 무게 70 g 은 포장·케이블 포함). 보드+렌즈 가정, 실측 필요',
        removed_arm_screws=[dict(label=o.Label, pos=list(o.getGlobalPlacement().Base), spec='M2.5x5 (원래 IRB 윗판 -> 집게 서보 윗면)')
                            for o in orig_top],
        screws=[dict(name=f'Top_{i + 1}', spec='M2.5x8 SHCS', head=[hx, base_top, hz], axis=[0, -1, 0], L=TOP_L,
                     engage_design=SERVO_TOP - (base_top - TOP_L), engage_entry=TOP_ENTRY, note='원래 M2.5x5 대신, 브래킷 바닥 -> IRB 윗판 -> 집게 서보 윗면 탭')
                for i, (hx, hz) in enumerate(top_holes)] +
               [dict(name=f'Side_{i + 1}', spec='M2.5x8 SHCS', head=[199.0, 238.5, s * (ear_in + EAR_T)], axis=[0, 0, -s], L=SIDE_L,
                     engage_design=SERVO_SIDE - (ear_in + EAR_T - SIDE_L), engage_entry=SIDE_ENTRY, note='귀판 -> IRB 옆벽 빈 구멍 -> 집게 서보 옆 탭')
                for i, s in enumerate((1, -1))],
        screw_dims=dict(dk=SCREW['dk'], k=SCREW['k'], d=SCREW['d'], tap_d=2.05, tap_depth=TAP_DEPTH),
        cam_screws_local=[dict(name=f'Cam_{i + 1}', spec=f'M2.5x{CAM_L:g} SHCS', head=[hx, hy, PCB_FRONT], axis=[0, 0, -1], L=CAM_L)
                          for i, (hx, hy) in enumerate(holes)],
        cam_nuts_local=[dict(name=f'Cam_{i + 1}', spec='M2.5 nut ISO 4032', face=[hx, hy, z_back], axis=[0, 0, -1], s=NUT['s'], m=NUT['m'],
                             vertex_angle_deg=90.0) for i, (hx, hy) in enumerate(holes)],
        plug_local=dict(box=[PLUG[0], PLUG[1], PLUG[2], PLUG[3], conn['UC-684_B0338'].ZMin - PLUG[4], conn['UC-684_B0338'].ZMin],
                        cable_bend=15.0, note='USB 플러그 가정 외형 + 케이블 굽힘 15'),
        fov_local=dict(apex=list(LENS_FRONT), axis=[0, 0, 1], half_h_deg=FOV_DIAG * 16 / math.hypot(16, 9) / 2, half_v_deg=vh_ft,
                       length=80.0, note='대각 120° (판매 정보), f-theta 가정 (보수). 앞 80 mm 만'),
        lens_front=list(LF), optical_axis=list(AX), tilt_deg=CAM_TILT, raise_mm=CAM_RAISE, fwd_mm=CAM_FWD,
        bracket=dict(volume_mm3=vol, bbox=[bb.XMin, bb.XMax, bb.YMin, bb.YMax, bb.ZMin, bb.ZMax], print_up_step='+Z',
                     print_note='STEP -Z 쪽(아래) 귀판 바깥면을 베드에, 위 귀판 아래만 서포트'),
        j4_first_contact_deg=j4, yaw_first_contact_deg=yaw_hit)
    json.dump(mount, open(os.path.join(HERE, 'GripperCam_Mount.json'), 'w', encoding='utf-8'), ensure_ascii=False, indent=1)
    L(f'  장착 정보 {os.path.join(HERE, "GripperCam_Mount.json")} (6WD 차체 모델이 읽음)')
    m = App.Matrix()
    m.move(V(-bb.XMin, -bb.YMin, -bb.ZMin))
    sp = body.transformed(m, True)
    mesh = MeshPart.meshFromShape(Shape=sp, LinearDeflection=0.01, AngularDeflection=math.radians(8), Relative=False)
    mesh.write(OUT_STL)
    mb = mesh.BoundBox
    L(f'  STEP {OUT_STEP} ({os.path.getsize(OUT_STEP)} B)')
    L(f'  STL  {OUT_STL}: 베드 {mb.XLength:.1f} x {mb.YLength:.1f}, 높이 {mb.ZLength:.1f}, 면 {mesh.CountFacets}, '
      f'닫힘 {mesh.isSolid()}, 비다양체 {mesh.hasNonManifolds()}')
    L('  출력 자세: -Z 쪽 귀판 바깥면이 베드. 위쪽(+Z) 귀판 아래만 서포트 필요')
    if not (mesh.isSolid() and not mesh.hasNonManifolds() and max(mb.XLength, mb.YLength, mb.ZLength) <= 256):
        fails.append('stl')
    rep('stl', dict(path=OUT_STL, size=[mb.XLength, mb.YLength, mb.ZLength], facets=mesh.CountFacets))

    # ---- 13. 그림 ----
    L('\n[12] 미리보기')
    Gui.setActiveDocument(doc.Name)
    gd = Gui.getDocument(doc.Name)
    gd.getObject(br.Name).ShapeColor = (0.95, 0.55, 0.10)
    for o in fobj.values():
        gd.getObject(o.Name).ShapeColor = (0.25, 0.25, 0.30)
    gd.getObject(po.Name).ShapeColor = (0.30, 0.70, 0.95)
    gd.getObject(po.Name).Transparency = 60
    gd.getObject(fov.Name).LineColor = (0.10, 0.45, 0.90)
    gd.getObject(fov.Name).LineWidth = 2.0
    gd.getObject(gax.Name).LineColor = (0.80, 0.10, 0.10)
    gd.getObject(gax.Name).LineWidth = 2.0
    v = gd.ActiveView
    v.setCameraType('Orthographic')
    far = [ch for ch in arm_root.Group if Part.getShape(ch, '', needSubElement=False, transform=True).BoundBox.XMax < 140]

    def look(name, d, up, w=1600, h=1200):
        d = V(*d)
        d.normalize()
        up = V(*up)
        x = up.cross(d)
        x.normalize()
        y = d.cross(x)
        mm = App.Matrix(x.x, y.x, d.x, 0, x.y, y.y, d.y, 0, x.z, y.z, d.z, 0, 0, 0, 0, 1)
        v.setCameraOrientation(App.Rotation(mm).Q)
        Gui.updateGui()
        v.fitAll()
        for _ in range(3):
            Gui.updateGui()
        p = os.path.join(HERE, name)
        v.saveImage(p, w, h, '#FFFFFF')
        L(f'  {name}: {os.path.getsize(p)} B')

    for ch in far:
        ch.Visibility = False
    look('preview_side.png', (0, 0, 1), (0, 1, 0))
    fov.Visibility = False
    gax.Visibility = False
    look('preview_front_iso.png', (1.0, 0.8, 1.2), (0, 1, 0))
    look('preview_back_iso.png', (-1.0, 0.9, -0.9), (0, 1, 0))
    for o in doc.Objects:
        if o.TypeId in ('Part::Feature', 'App::Part'):
            o.Visibility = False
    br.Visibility = True
    look('preview_bracket.png', (-0.9, 0.8, -1.0), (0, 1, 0))
    look('preview_bracket_front.png', (1.0, 0.7, 0.9), (0, 1, 0))
    for o in doc.Objects:
        if o.TypeId in ('Part::Feature', 'App::Part'):
            o.Visibility = True
    for o in orig_top:
        o.Visibility = False
        for c in leaves(o):
            c.Visibility = False
    fov.Visibility = True
    doc.saveAs(OUT_FC)
    L(f'\n  FCStd {OUT_FC} ({os.path.getsize(OUT_FC)} B)')

    L(f'\n=== 결과: {"통과" if not fails else "실패 " + str(fails)} ({time.time() - t0:.0f} s) ===')
    rep('fails', fails)
    rep('params', dict(CAM_RAISE=CAM_RAISE, CAM_TILT=CAM_TILT, CAM_FWD=CAM_FWD, STANDOFF=STANDOFF, PLATE_T=PLATE_T, BOSS_D=BOSS_D,
                       BASE_T=BASE_T, BASE_X=BASE_X, HALF_W=HALF_W, EAR_T=EAR_T, EAR_GAP=EAR_GAP, EAR_X=EAR_X, EAR_Y0=EAR_Y0,
                       WIN=WIN, TOP_L=TOP_L, SIDE_L=SIDE_L, CAM_L=CAM_L))


try:
    main()
except Exception:
    L(traceback.format_exc())
    REP['fails'] = REP.get('fails', []) + ['exception']
finally:
    json.dump(REP, open(REP_P, 'w', encoding='utf-8'), ensure_ascii=False, indent=1, default=str)
    LOGF.close()
    os._exit(0)
