"""RM-X52 손목 롤 (XM430-W350-T 추가 + RW-01 롤 컵 브래킷, 커넥터 창) 모델·검사

구조 (사용자 확인 2026-10-21):
  J4 서보 -> FR12_H104 (그대로) -> [M2x3 x8, PCD 16] 롤 모터 혼 -> 롤 모터 몸통 (혼이 뒤, 축 = 집게 축)
  -> RW-01 날개 2장이 몸통 양옆을 잡음 [M2.5x5 x8, 옆 탭] -> RW-01 앞판 [M2.5x16 x4, 40 x 22] -> 집게 서보 뒷면
  롤 모터 몸통·RW-01·집게·집게 카메라가 롤 축 (집게 축, Y 210.5, Z 0) 으로 함께 돈다. 집게는 원래보다 DX(41) 앞.
RW-01: 사용자 ../RW-01_roll_cup_bracket.stl (RM-X52 STEP 좌표 그대로 모델링됨) 을 같은 치수의 솔리드로 다시 만들고
  (STL 꼭짓점과의 거리로 같은 형상인지 확인), 롤 모터 양옆 TTL 커넥터 자리에 창을 낸다. 원본 STL 은 읽기만 한다.
좌표: RM-X52 STEP (X 앞 = 집게 방향, Y 위, Z 오른쪽).

실행 (FreeCAD 1.1 AppImage, 창 없이):
  FREECAD_USER_HOME=<임시> QT_QPA_PLATFORM=offscreen <AppImage> make_wrist_roll.py
출력: RW-01_roll_cup_bracket_conn.step (팔 좌표), STL/RW-01_roll_cup_bracket_conn.stl (출력 자세), Wrist_Roll_Mount.json
  (6WD 차체 모델이 읽음), WristRoll.FCStd, img/*.png, build.log, build_report.json
"""
import hashlib
import json
import math
import os
import time
import traceback

HERE = os.path.dirname(os.path.abspath(__file__)) if '__file__' in globals() else os.getcwd()
TR = os.path.realpath(os.path.join(HERE, '..'))
ARM_STEP = os.path.join(TR, 'Assembly', 'rm-x52.stp')
RW_STL = os.path.join(TR, 'RW-01_roll_cup_bracket.stl')
GC_DIR = os.path.join(TR, 'Gripper_Camera')
GC_MOUNT = os.path.join(GC_DIR, 'GripperCam_Mount.json')
GC_BRACKET = os.path.join(GC_DIR, 'GripperCam_Bracket.step')
CAM_STEP = os.path.join(TR, 'UC-684_B0201.step')
NAME = 'RW-01_roll_cup_bracket_conn'
OUT_STEP = os.path.join(HERE, NAME + '.step')
OUT_STL = os.path.join(HERE, 'STL', NAME + '.stl')
OUT_JSON = os.path.join(HERE, 'Wrist_Roll_Mount.json')
OUT_FC = os.path.join(HERE, 'WristRoll.FCStd')
IMG = os.path.join(HERE, 'img')
LOG_P = os.path.join(HERE, 'build.log')
REP_P = os.path.join(HERE, 'build_report.json')

# ---------------- RW-01 치수 (사용자 STL 단면 측정) ----------------
RW = dict(x0=184.0, x1=217.0, plate_x=212.0, y0=199.25, y1=245.75, z_in=14.35, z_out=16.85, edge_r=1.5,
          side_d=2.7, side_xy=[(189.0, 214.5), (189.0, 238.5), (201.0, 214.5), (201.0, 238.5)],
          back_d=2.7, back_cb_d=5.0, back_cb_x=214.6, back_yz=[(202.5, -11.0), (202.5, 11.0), (242.5, -11.0), (242.5, 11.0)],
          slot_y=(219.0, 226.0), slot_zr=3.5)
WIN_MARGIN = 0.5            # 커넥터 창 = 롤 모터 커넥터 홈 + 이 값 (사방)
ROLL_CENTER_X = 194.0       # 집게 서보를 이 X 의 Y 축 나란한 선으로 180° 돌리면 롤 모터 (케이스 X 178~212, 혼 면 X 176)
ROLL_AXIS = ((0.0, 210.5, 0.0), (1.0, 0.0, 0.0))
M2 = dict(dk=3.8, k=2.0, d=2.0)             # ISO 4762 M2
M25 = dict(dk=4.5, k=2.5, d=2.5)            # ISO 4762 M2.5
HORN_L, SIDE_L, BACK_L = 3.0, 5.0, 16.0
TAP_DEPTH = 3.0                             # XM430 옆 M2.5 탭 깊이 (도면)
ROLL_G = 82.0                               # XM430-W350-T (e-Manual)
CAM_G = 25.0                                # 집게 카메라 (가정, ../Gripper_Camera)
PLA = 1.24
PLUG_OUT = 35.0                             # 플러그 + 케이블 굽힘 여유: 커넥터 홈 바닥에서 바깥으로 (|Z| 까지)
KEY_D = 6.0

LOGF = open(LOG_P, 'w', encoding='utf-8')
REP = {}


def L(*a):
    LOGF.write(' '.join(str(x) for x in a) + '\n')
    LOGF.flush()


def sha256(p):
    h = hashlib.sha256()
    with open(p, 'rb') as f:
        for b in iter(lambda: f.read(1 << 20), b''):
            h.update(b)
    return h.hexdigest()


def main():
    import FreeCAD as App
    import FreeCADGui as Gui
    import Part
    import Mesh
    import ImportGui
    V = App.Vector
    t0 = time.time()
    fails = []

    def fbb(b):
        return f"X[{b.XMin:.2f},{b.XMax:.2f}] Y[{b.YMin:.2f},{b.YMax:.2f}] Z[{b.ZMin:.2f},{b.ZMax:.2f}]"

    def box(x0, x1, y0, y1, z0, z1):
        return Part.makeBox(x1 - x0, y1 - y0, z1 - z0, V(x0, y0, z0))

    def cylx(d, x0, x1, y, z):
        return Part.makeCylinder(d / 2, x1 - x0, V(x0, y, z), V(1, 0, 0))

    def cylz(d, z0, z1, x, y):
        return Part.makeCylinder(d / 2, z1 - z0, V(x, y, z0), V(0, 0, 1))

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

    def mat_rot(p, d, deg):
        m = App.Matrix()
        m.move(V(*p) * -1)
        m = App.Rotation(V(*d), deg).toMatrix().multiply(m)
        t = App.Matrix()
        t.move(V(*p))
        return t.multiply(m)

    def mat_move(dx):
        m = App.Matrix()
        m.move(V(dx, 0, 0))
        return m

    def tr(shapes, m):
        return [s.transformed(m, True) for s in shapes]

    def common_v(a, s):
        """겹침 부피. OCC 가 면이 맞닿는 원통끼리 경고 없이 0 을 주는 일이 있어 0 이면 1e-5 옮겨 다시 (0.05 넘을 때만 인정)"""
        v = a.common(s).Volume
        if v <= 1e-3:
            b = a.copy()
            b.translate(V(1e-5, 0, 1e-5))
            v2 = b.common(s).Volume
            v = v2 if v2 > 0.05 else v
        return v

    def hits(ga, gb, thr=0.01, skip=()):
        out = {}
        for la, a in ga:
            for lb, b in gb:
                if (la, lb) in skip or (lb, la) in skip:
                    continue
                if a.BoundBox.intersect(b.BoundBox):
                    v = common_v(a, b)
                    if v > thr:
                        out[(la, lb)] = out.get((la, lb), 0) + v
        return out

    App.ParamGet('User parameter:BaseApp/Preferences/Document').SetBool('CreateBackupFiles', False)
    App.ParamGet('User parameter:BaseApp/Preferences/Mod/Import/hSTEP').SetBool('ReadShowDialogImport', False)
    pi = App.ParamGet('User parameter:BaseApp/Preferences/Mod/Import')
    pi.SetInt('ImportMode', 0)
    pi.SetBool('UseLinkGroup', False)
    App.ParamGet('User parameter:BaseApp/Preferences/View').SetBool('UseNavigationAnimations', False)

    L('=== RM-X52 손목 롤 (XM430-W350-T + RW-01 롤 컵 브래킷, 커넥터 창) ===')
    L('FreeCAD', '.'.join(App.Version()[:3]), ' 시각', time.strftime('%Y-%m-%d %H:%M:%S'))
    hashes = {}
    for p in (ARM_STEP, RW_STL, GC_MOUNT, GC_BRACKET, CAM_STEP):
        hashes[p] = sha256(p)
        L(f'  입력(읽기 전용) {p} {os.path.getsize(p)} B sha256={hashes[p][:16]}')
    REP['generated'] = time.strftime('%Y-%m-%d %H:%M:%S')

    doc = App.newDocument('WristRoll')
    doc.Label = 'WristRoll'

    def import_step(path):
        before = set(o.Name for o in doc.Objects)
        ImportGui.insert(path, doc.Name)
        new = [o for o in doc.Objects if o.Name not in before]
        roots = [o for o in new if o.TypeId == 'App::Part' and not [p for p in o.InList if p in new]]
        assert len(roots) == 1
        return roots[0], new

    # ---------- 1. 팔 ----------
    arm_root, arm_new = import_step(ARM_STEP)
    child = {}
    for ch in arm_root.Group:
        sols = [so for x in leaves(ch) for so in gshape(x).Solids]
        if sols:
            child[ch.Label] = sols
    GC = json.load(open(GC_MOUNT, encoding='utf-8'))
    REMOVED = {r['label'] for r in GC['removed_arm_screws']}       # 집게 윗면 M2.5x5 (카메라 브래킷 M2.5x8 로 바뀜)
    moving = sorted(k for k, v in child.items() if Part.makeCompound(v).BoundBox.XMin >= 145.0 and k != 'DC12_W-IDLE_ALT002')
    assert 'FR12_H104' in moving and 'DC12_STD001' in moving
    GRIP_CHILDREN = [k for k in moving if k != 'FR12_H104']
    static = {k: v for k, v in child.items() if k not in moving}
    FR = child['FR12_H104']
    servo = child['DC12_STD001']
    s_case = max(servo, key=lambda s: s.Volume)
    sbb = Part.makeCompound(servo).BoundBox
    REAR_X = sbb.XMin
    L(f'\n[1] RM-X52: 최상위 부품 {len(child)}, J4 앞 {len(moving)} (FR12_H104 + 집게 {len(GRIP_CHILDREN)}), 고정 {len(static)}')
    L(f'    집게 서보 DC12_STD001 {fbb(sbb)} -> 뒷면 X {REAR_X:.3f}')
    fr_front = max(f.BoundBox.XMax for f in FR[0].Faces if isinstance(f.Surface, Part.Plane) and abs(f.normalAt(0, 0).x - 1) < 1e-6)
    fr_back = min(f.BoundBox.XMin for f in FR[0].Faces if isinstance(f.Surface, Part.Plane) and abs(f.normalAt(0, 0).x + 1) < 1e-6 and f.Area > 1000)
    fr_pcd = sorted({(round(f.Surface.Center.y, 3), round(f.Surface.Center.z, 3)) for f in FR[0].Faces
                     if isinstance(f.Surface, Part.Cylinder) and abs(f.Surface.Radius - 1.0) < 1e-3 and abs(abs(f.Surface.Axis.x) - 1) < 1e-6
                     and abs(math.hypot(f.Surface.Center.y - 210.5, f.Surface.Center.z) - 8.0) < 0.01})
    fr_c8 = [f for f in FR[0].Faces if isinstance(f.Surface, Part.Cylinder) and abs(f.Surface.Radius - 4.0) < 1e-3
             and abs(f.Surface.Center.y - 210.5) < 1e-3 and abs(f.Surface.Center.z) < 1e-3]
    L(f'    FR12_H104 판 X {fr_back:.2f} ~ {fr_front:.2f}, 집게 축 자리 혼 구멍: 가운데 Ø8 {len(fr_c8) > 0}, Ø2 PCD 16 {len(fr_pcd)}개')
    assert abs(fr_front - REAR_X) < 1e-3 and len(fr_pcd) == 8 and fr_c8

    # ---------- 2. 롤 모터 (집게 서보와 같은 XM430-W350-T 형상, 혼이 -X) ----------
    MR = mat_rot((ROLL_CENTER_X, 0, 0), (0, 1, 0), 180)
    roll = tr(servo, MR)
    r_case = max(roll, key=lambda s: s.Volume)
    rbb = Part.makeCompound(roll).BoundBox
    horn_face = min(f.BoundBox.XMin for f in r_case.Faces if isinstance(f.Surface, Part.Plane) and abs(f.normalAt(0, 0).x + 1) < 1e-6
                    and math.hypot(f.BoundBox.Center.y - 210.5, f.BoundBox.Center.z) < 1 and f.Area > 150)
    side_taps = sorted({(round(f.Surface.Center.x, 3), round(f.Surface.Center.y, 3)) for f in r_case.Faces
                        if isinstance(f.Surface, Part.Cylinder) and abs(f.Surface.Radius - 1.025) < 1e-3 and abs(abs(f.Surface.Axis.z) - 1) < 1e-6})
    side_entry = r_case.BoundBox.ZMax - max(f.BoundBox.ZMax for f in r_case.Faces if isinstance(f.Surface, Part.Cylinder)
                                            and abs(f.Surface.Radius - 1.025) < 1e-3 and abs(abs(f.Surface.Axis.z) - 1) < 1e-6
                                            and abs(f.Surface.Center.x - 201.0) < 0.01 and abs(f.Surface.Center.y - 214.5) < 0.01)
    horn_taps = [f for f in r_case.Faces if isinstance(f.Surface, Part.Cylinder) and abs(f.Surface.Radius - 0.8) < 1e-3
                 and abs(abs(f.Surface.Axis.x) - 1) < 1e-6]
    horn_tap_yz = sorted({(round(f.Surface.Center.y, 3), round(f.Surface.Center.z, 3)) for f in horn_taps})
    horn_tap_x = (min(f.BoundBox.XMin for f in horn_taps), max(f.BoundBox.XMax for f in horn_taps))
    rec = [f.BoundBox for f in r_case.Faces if isinstance(f.Surface, Part.Plane) and abs(abs(f.normalAt(0, 0).z) - 1) < 1e-6
           and 9.0 < abs(f.BoundBox.ZMin) < 14.2 and f.Area > 4]
    CONN = dict(x=(min(b.XMin for b in rec), max(b.XMax for b in rec)), y=(min(b.YMin for b in rec), max(b.YMax for b in rec)),
                floor=min(abs(b.ZMin) for b in rec))
    L(f'\n[2] 롤 모터 (집게 서보 복제를 X={ROLL_CENTER_X:g} 의 Y 나란한 선으로 180°): {fbb(rbb)}, 혼 면 X {horn_face:.3f} (FR12_H104 앞면 {fr_front:.3f})')
    L(f'    옆 M2.5 탭 (X, Y): {side_taps}, 입구 모따기 {side_entry:.3f}')
    L(f'    혼 M2 탭 {len(horn_tap_yz)}개, X {horn_tap_x[0]:.2f} ~ {horn_tap_x[1]:.2f} (혼 면에서 {horn_tap_x[0] - horn_face:.2f} ~ {horn_tap_x[1] - horn_face:.2f})')
    L(f'    TTL 커넥터 홈 (양 옆면): X {CONN["x"][0]:.2f} ~ {CONN["x"][1]:.2f}, Y {CONN["y"][0]:.2f} ~ {CONN["y"][1]:.2f}, 바닥 |Z| {CONN["floor"]:.2f}')
    assert abs(horn_face - fr_front) < 1e-3 and len(horn_tap_yz) == 8 and len(side_taps) == 4

    # ---------- 3. RW-01 다시 만들기 + STL 과 비교 ----------
    body = box(RW['plate_x'], RW['x1'], RW['y0'], RW['y1'], -RW['z_out'], RW['z_out']).fuse(
        [box(RW['x0'], RW['x1'], RW['y0'], RW['y1'], RW['z_in'], RW['z_out']),
         box(RW['x0'], RW['x1'], RW['y0'], RW['y1'], -RW['z_out'], -RW['z_in'])]).removeSplitter()
    edges = [e for e in body.Edges if isinstance(e.Curve, Part.Line) and abs(abs(e.Curve.Direction.x) - 1) < 1e-9
             and abs(abs(e.BoundBox.ZMin) - RW['z_out']) < 1e-6 and min(abs(e.BoundBox.YMin - RW['y0']), abs(e.BoundBox.YMin - RW['y1'])) < 1e-6]
    assert len(edges) == 4, len(edges)
    body = body.makeFillet(RW['edge_r'], edges)
    cuts = [cylz(RW['side_d'], -RW['z_out'] - 1, RW['z_out'] + 1, x, y) for x, y in RW['side_xy']]
    cuts += [cylx(RW['back_d'], RW['plate_x'] - 1, RW['x1'] + 1, y, z) for y, z in RW['back_yz']]
    cuts += [cylx(RW['back_cb_d'], RW['plate_x'] - 1, RW['back_cb_x'], y, z) for y, z in RW['back_yz']]
    sy0, sy1 = RW['slot_y']
    zr = RW['slot_zr']
    cuts.append(box(RW['plate_x'] - 1, RW['x1'] + 1, sy0, sy1, -zr, zr).fuse(
        [cylx(sy1 - sy0, RW['plate_x'] - 1, RW['x1'] + 1, (sy0 + sy1) / 2, s * zr) for s in (1, -1)]))
    rw0 = body.cut(Part.makeCompound(cuts)).removeSplitter()
    msh = Mesh.Mesh(RW_STL)
    dmax, dsum = 0.0, 0.0
    for p in msh.Points:
        d = rw0.distToShape(Part.Vertex(V(p.x, p.y, p.z)))[0]
        dmax = max(dmax, d)
        dsum += d
    L(f'\n[3] RW-01 다시 만들기: 부피 {rw0.Volume:.2f} (STL {msh.Volume:.2f}, 차이 {rw0.Volume - msh.Volume:+.2f} = 원 구멍을 다각형으로 근사한 몫), '
      f'유효 {rw0.isValid()}, STL 꼭짓점 {msh.CountPoints}개 ~ 다시 만든 면 거리 최대 {dmax:.4f} 평균 {dsum / msh.CountPoints:.5f} mm')
    if not (rw0.isValid() and dmax < 0.02 and abs(rw0.Volume - msh.Volume) < 2.0):
        fails.append('rw01_rebuild')
    REP['rw01_rebuild'] = dict(volume=rw0.Volume, stl_volume=msh.Volume, max_vertex_dist=dmax)

    # 커넥터 창 (날개만 뚫음, 앞판·날개 이음 띠 X 212.5 ~ 217 은 남김)
    m_ = WIN_MARGIN
    WIN = (CONN['x'][0] - m_, CONN['x'][1] + m_, CONN['y'][0] - m_, CONN['y'][1] + m_)
    wins = [box(WIN[0], WIN[1], WIN[2], WIN[3], RW['z_in'] - 0.2, RW['z_out'] + 0.2),
            box(WIN[0], WIN[1], WIN[2], WIN[3], -RW['z_out'] - 0.2, -RW['z_in'] + 0.2)]
    rw = rw0.cut(Part.makeCompound(wins)).removeSplitter()
    assert rw.isValid() and len(rw.Solids) == 1
    hole_edge = min(abs(WIN[2] - (y + RW['side_d'] / 2)) for x, y in RW['side_xy'] if y < WIN[2])
    L(f'    커넥터 창 (양 날개): X {WIN[0]:.2f} ~ {WIN[1]:.2f}, Y {WIN[2]:.2f} ~ {WIN[3]:.2f} (커넥터 홈 + {m_:g}). '
      f'옆 나사 구멍 가장자리 ~ 창 {hole_edge:.2f} mm, 나사 머리(Ø{M25["dk"]:g}) ~ 창 {WIN[2] - (214.5 + M25["dk"] / 2):.2f} mm')
    L(f'    RW-01 (창 포함): 부피 {rw.Volume:.1f} mm3 -> PLA 100% {rw.Volume / 1000 * PLA:.1f} g, {fbb(rw.BoundBox)}')
    REP['window'] = dict(box=WIN, conn=CONN, hole_edge=hole_edge, volume=rw.Volume)

    # ---------- 4. 집게 이동, 카메라 ----------
    DX = round(RW['x1'] - REAR_X, 4)
    MD = mat_move(DX)
    grip = {k: tr(child[k], MD) for k in GRIP_CHILDREN if k not in REMOVED}
    gcb = Part.Shape()
    gcb.read(GC_BRACKET)
    cam_root, cam_new = import_step(CAM_STEP)
    Pc = App.Placement(V(*GC['camera_placement']['base']), App.Rotation(*GC['camera_placement']['rotation_q']))
    Pc_s = App.Placement(V(DX, 0, 0), App.Rotation()).multiply(Pc)
    cam_root.Placement = Pc_s
    cam_sols = [so for x in leaves(cam_root) for so in gshape(x).Solids]
    gd_ = GC['screw_dims']

    def screw(head, axis, Ls, dk, k, d):
        a_, hp = V(*axis), V(*head)
        return Part.makeCylinder(dk / 2, k, hp, a_ * -1).fuse(Part.makeCylinder(d / 2, Ls, hp, a_)).removeSplitter()
    gc_parts = {'GripperCam_Bracket': [gcb.Solids[0].transformed(MD, True)]}
    for s_ in GC['screws']:
        gc_parts[f"GC_{s_['name']}"] = [screw(s_['head'], s_['axis'], s_['L'], gd_['dk'], gd_['k'], gd_['d']).transformed(MD, True)]
    Mc = Pc_s.toMatrix()
    for s_ in GC['cam_screws_local']:
        gc_parts[f"GC_Cam{s_['name']}"] = [screw(s_['head'], s_['axis'], s_['L'], gd_['dk'], gd_['k'], gd_['d']).transformed(Mc, True)]
    for s_ in GC['cam_nuts_local']:
        c_, r_ = V(*s_['face']), s_['s'] / math.sqrt(3)
        pts_ = [c_ + V(r_ * math.cos(math.radians(s_['vertex_angle_deg'] + 60 * k)), r_ * math.sin(math.radians(s_['vertex_angle_deg'] + 60 * k)), 0)
                for k in range(6)]
        nut_ = Part.Face(Part.makePolygon(pts_ + [pts_[0]])).extrude(V(*s_['axis']) * s_['m'])
        nut_ = nut_.cut(Part.makeCylinder(gd_['d'] / 2, s_['m'] + 2, c_ - V(*s_['axis']), V(*s_['axis'])))
        gc_parts[f"GC_Nut{s_['name']}"] = [nut_.transformed(Mc, True)]
    L(f'\n[4] 집게 이동 DX = RW-01 앞면 X {RW["x1"]:g} - 집게 서보 뒷면 X {REAR_X:.2f} = {DX:.2f} mm (집게 {len(grip)} 부품, 카메라 브래킷·나사 {len(gc_parts)}, 카메라 {len(cam_sols)})')

    # ---------- 5. 나사 ----------
    FS = {}
    for i, (y, z) in enumerate(fr_pcd):
        FS[f'M2x3_SHCS_Roll_Horn_{i + 1}'] = dict(head=(fr_back, y, z), axis=(1, 0, 0), L=HORN_L, dims=M2, target='roll_motor', tap_d=1.6,
                                                   tap0=horn_tap_x[0], note='FR12_H104 뒤 -> 판 1.5 -> 롤 모터 혼 M2 탭')
    for i, (x, y) in enumerate(RW['side_xy']):
        for s, sn in ((1, 'R'), (-1, 'L')):
            FS[f'M25x5_SHCS_Roll_{sn}{i + 1}'] = dict(head=(x, y, s * RW['z_out']), axis=(0, 0, -s), L=SIDE_L, dims=M25, target='roll_motor',
                                                       tap_d=2.05, tap0=None, note='RW-01 날개 -> 롤 모터 옆 탭')
    rear_tap = [f for f in s_case.Faces if isinstance(f.Surface, Part.Cylinder) and abs(f.Surface.Radius - 1.025) < 1e-3
                and abs(abs(f.Surface.Axis.x) - 1) < 1e-6
                and any(abs(f.Surface.Center.y - y) < 0.01 and abs(f.Surface.Center.z - z) < 0.01 for y, z in RW['back_yz'])]
    L(f'    집게 서보 뒷면 긴 구멍 탭 Ø2.05: X {min(f.BoundBox.XMin for f in rear_tap):.2f} ~ {max(f.BoundBox.XMax for f in rear_tap):.2f} (옮기기 전)')
    rear_tap_x0 = min(f.BoundBox.XMin for f in rear_tap) + DX
    rear_tap_x1 = max(f.BoundBox.XMax for f in rear_tap) + DX
    for i, (y, z) in enumerate(RW['back_yz']):
        FS[f'M25x16_SHCS_Roll_Back_{i + 1}'] = dict(head=(RW['back_cb_x'], y, z), axis=(1, 0, 0), L=BACK_L, dims=M25, target='arm',
                                                     tap_d=2.05, tap0=rear_tap_x0, note='RW-01 앞판 안쪽 카운터보어 -> 집게 서보 뒷면 긴 구멍 탭')
    fs_shapes = {k: [screw(v['head'], v['axis'], v['L'], v['dims']['dk'], v['dims']['k'], v['dims']['d'])] for k, v in FS.items()}
    for k, v in FS.items():
        hp, ax = V(*v['head']), V(*v['axis'])
        tip = hp + ax * v['L']
        if v['target'] == 'roll_motor' and v['tap0'] is not None:            # 혼 탭
            v['engage_design'] = tip.x - v['tap0']
            v['tap_room'] = horn_tap_x[1] - tip.x
        elif v['target'] == 'roll_motor':                                     # 옆 탭
            v['engage_design'] = r_case.BoundBox.ZMax - abs(tip.z)
            v['tap_room'] = TAP_DEPTH - v['engage_design']
        else:
            v['engage_design'] = tip.x - v['tap0']
            v['tap_room'] = rear_tap_x1 - tip.x
    L('\n[5] 나사 (설계 물림)')
    for grp in ('Horn', 'Roll_R', 'Roll_L', 'Back'):
        ks = [k for k in FS if grp in k]
        v = FS[ks[0]]
        L(f'    {ks[0]} 외 {len(ks) - 1}개: {v["note"]}, 설계 물림 {v["engage_design"]:.2f}, 탭 끝까지 여유 {v["tap_room"]:.2f}')

    # ---------- 6. 검사 ----------
    L('\n[6] 구멍 정렬 (차이 mm)')
    al = {}
    al['rw_side_vs_roll_taps'] = max(min(math.hypot(a[0] - b[0], a[1] - b[1]) for b in side_taps) for a in RW['side_xy'])
    al['roll_horn_vs_fr_pcd'] = max(min(math.hypot(a[0] - b[0], a[1] - b[1]) for b in fr_pcd) for a in horn_tap_yz)
    rear4 = sorted({(round(f.Surface.Center.y, 3), round(f.Surface.Center.z, 3)) for f in s_case.Faces
                    if isinstance(f.Surface, Part.Cylinder) and abs(f.Surface.Radius - 2.4) < 1e-3 and f.BoundBox.XMax < REAR_X + 4})
    al['rw_back_vs_grip_rear'] = max(min(math.hypot(a[0] - b[0], a[1] - b[1]) for b in rear4) for a in RW['back_yz'])
    for k, v in al.items():
        L(f'    {"OK " if v < 1e-3 else "NG "} {k}: {v:.4f}')
        if v >= 1e-3:
            fails.append(k)
    REP['align'] = al

    roll_set = [('ROLL_MOTOR', s) for s in roll]
    rw_set = [('RW-01', rw)]
    grip_set = [(k, s) for k, v in grip.items() for s in v]
    gc_set = [(k, s) for k, v in gc_parts.items() for s in v] + [('CAMERA', s) for s in cam_sols]
    fs_set = [(k, s) for k, v in fs_shapes.items() for s in v]
    fixed_set = [('FR12_H104', s) for s in FR] + [(k, s) for k, v in static.items() for s in v]
    L('\n[7] 간섭 (롤 0°, 겹침 > 0.01 mm3, 나사 물림은 아래 점 검사)')
    chk = {}
    chk['roll_motor_vs_rw_fr'] = hits(roll_set, rw_set + [('FR12_H104', s) for s in FR])
    chk['rw_vs_all'] = hits(rw_set, grip_set + gc_set + fixed_set)
    chk['grip_cam_vs_fixed_roll'] = hits(grip_set + gc_set, fixed_set + roll_set)
    chk['screws_vs_rw_fr'] = hits(fs_set, rw_set + [('FR12_H104', s) for s in FR])
    chk['screws_vs_others'] = hits(fs_set, [(k, s) for k, s in fixed_set if k != 'FR12_H104'] + gc_set +
                                   [(k, s) for k, s in grip_set if k != 'DC12_STD001'])
    chk['screws_vs_screws'] = {k: v for k, v in hits(fs_set, fs_set).items() if k[0] != k[1]}
    for k, v in chk.items():
        L(f'    {"OK " if not v else "NG "} {k}: {[(a, round(b, 3)) for a, b in v.items()] if v else "0"}')
        if v:
            fails.append(k)
    REP['interference'] = {k: {str(a): b for a, b in v.items()} for k, v in chk.items()}

    # 나사 물림 (축 둘레 점 12개, 0.05 간격)
    L('    나사 물림 (점 검사):')
    eng = {}
    tgt = {'roll_motor': [s for s in roll], 'arm': [s for k, v in grip.items() if k == 'DC12_STD001' for s in v]}
    others = rw_set + [('FR12_H104', s) for s in FR] + [(k, s) for k, s in grip_set if k != 'DC12_STD001']
    for k, v in FS.items():
        hp, ax = V(*v['head']), V(*v['axis'])
        u = V(1, 0, 0) if abs(ax.x) < 0.5 else V(0, 1, 0)
        w = ax.cross(u)
        r_s = (v['dims']['d'] / 2 + v['tap_d'] / 2) / 2
        n_in, hit_o = 0, set()
        for i in range(int(v['L'] / 0.05)):
            c = hp + ax * (0.025 + 0.05 * i)
            ring = [c + u * (r_s * math.cos(math.radians(30 * j))) + w * (r_s * math.sin(math.radians(30 * j))) for j in range(12)]
            if sum(1 for p in ring if any(s.isInside(p, 1e-4, False) for s in tgt[v['target']])) >= 9:
                n_in += 1
            for lab, s in others:
                if s.BoundBox.isInside(c) and any(s.isInside(p, 1e-4, False) for p in ring):
                    hit_o.add(lab)
        e_len = n_in * 0.05
        ok = e_len >= (1.0 if 'Horn' in k else 1.8) and v['tap_room'] > 0.2 and not hit_o
        eng[k] = dict(sampled=round(e_len, 2), design=round(v['engage_design'], 3), room=round(v['tap_room'], 3), other=sorted(hit_o))
        if not ok:
            fails.append(k)
    for grp in ('Horn', 'Roll_R', 'Roll_L', 'Back'):
        ks = [k for k in FS if grp in k]
        L(f'      {"OK " if all(k not in fails for k in ks) else "NG "} {grp}: 점 검사 물림 {sorted({eng[k]["sampled"] for k in ks})}, '
          f'설계 {eng[ks[0]]["design"]}, 탭 끝까지 {eng[ks[0]]["room"]}, 다른 부품 걸림 {sorted({o for k in ks for o in eng[k]["other"]}) or "없음"}')
    REP['engagement'] = eng

    # 플러그 공간 (양 옆, 커넥터 홈 바닥에서 |Z| PLUG_OUT 까지)
    plug = [box(CONN['x'][0], CONN['x'][1], CONN['y'][0], CONN['y'][1], CONN['floor'], PLUG_OUT),
            box(CONN['x'][0], CONN['x'][1], CONN['y'][0], CONN['y'][1], -PLUG_OUT, -CONN['floor'])]
    plug_set = [('PLUG', s) for s in plug]
    hp_ = hits(plug_set, rw_set + grip_set + gc_set + fixed_set + fs_set)
    L(f'    {"OK " if not hp_ else "NG "} 롤 모터 TTL 플러그·케이블 공간 (홈 바닥 |Z| {CONN["floor"]:.2f} ~ {PLUG_OUT:g}): '
      f'{[(a, round(b, 2)) for a, b in hp_.items()] if hp_ else "비어 있음 (RW-01 창으로 나감)"}')
    hp0 = hits(plug_set, [('RW-01_no_window', rw0)])
    L(f'    (창이 없던 RW-01 이면 플러그 공간과 겹침 {sum(hp0.values()):.1f} mm3)')
    if hp_:
        fails.append('plug')
    tool = []
    for k, v in FS.items():
        hp, ax = V(*v['head']), V(*v['axis'])
        top = hp - ax * v['dims']['k']
        if 'Horn' in k:
            tool.append((k, Part.makeCylinder(2.0, 12.0, top, ax * -1)))
        elif 'Roll_' in k and 'Back' not in k:
            tool.append((k, Part.makeCylinder(KEY_D / 2, 60.0, top, ax * -1)))
    ht = hits(tool, rw_set + grip_set + gc_set + fixed_set + roll_set)
    L(f'    {"OK " if not ht else "NG "} 나사 공구 공간 (혼 M2 뒤 Ø4 x 12, 날개 M2.5 옆 Ø{KEY_D:g} x 60): '
      f'{sorted({a[1] for a in ht}) if ht else "비어 있음"} (앞판 M2.5x16 4개는 롤 모터를 넣기 전에 안쪽에서 조임)')
    if ht:
        fails.append('tool')
    REP['plug_tool'] = dict(plug=len(hp_), plug_no_window=sum(hp0.values()), tool=len(ht))

    # 롤 회전 (롤 모터 몸통·RW-01·집게·카메라·날개/앞판 나사·플러그가 돎, FR12_H104·혼 나사·팔은 고정)
    L('\n[8] 롤 회전 (축 Y 210.5, Z 0 // X)')
    rot_parts = roll_set + rw_set + grip_set + gc_set + [(k, s) for k, s in fs_set if 'Horn' not in k] + plug_set
    fix_parts = fixed_set + [(k, s) for k, s in fs_set if 'Horn' in k]
    skip = {('ROLL_MOTOR', 'FR12_H104')} | {('ROLL_MOTOR', k) for k in FS if 'Horn' in k}
    rhits = {}
    for ang in range(0, 360, 15):
        m = mat_rot(*ROLL_AXIS, ang)
        h = hits([(k, s.transformed(m, True)) for k, s in rot_parts], fix_parts, skip=skip)
        if h:
            rhits[ang] = sorted({f'{a[0]}~{a[1]}' for a in h})
    rmax = max(math.hypot(v.Point.y - 210.5, v.Point.z) for k, s in rot_parts if k != 'PLUG' for v in s.Vertexes)
    L(f'    0 ~ 345° (15° 간격) 닿는 각도: {rhits if rhits else "없음 (360° 자유, 케이블 꼬임만 제한)"}, 롤 축에서 가장 먼 점 {rmax:.1f} mm')
    if rhits:
        fails.append('roll')
    REP['roll'] = dict(hits=rhits, rmax=rmax)

    # J4 손목 회전 (롤 0/90/180/270)
    L('\n[9] J4 손목 회전 (축 X 148, Y 210.5 // Z, + = 집게를 위로), 롤 각도별')
    C4 = (148.0, 210.5, 0.0)
    stat = [(k, s) for k, v in static.items() for s in v]

    def j4_first(setx, sign):
        a, first = 0, None
        while abs(a) <= 180:
            if hits([(k, s.transformed(mat_rot(C4, (0, 0, 1), a), True)) for k, s in setx], stat):
                first = a
                break
            a += 5 * sign
        if first is None:
            return None, []
        for kk in range(1, 6):
            t_ = first - 5 * sign + kk * sign
            h = hits([(k, s.transformed(mat_rot(C4, (0, 0, 1), t_), True)) for k, s in setx], stat)
            if h:
                return t_, sorted({x[1] for x in h})
        return first, []
    j4 = {}
    base_j4 = [('FR12_H104', s) for s in FR] + [(k, s) for k, s in fs_set if 'Horn' in k]
    old_set = [('FR12_H104', s) for s in FR] + [(k, s) for k in GRIP_CHILDREN if k not in REMOVED for s in child[k]] + \
        [(k, s.transformed(mat_move(-DX), True)) for k, s in gc_set]
    for nm, roll_deg in (('지금 (롤 없음)', None), ('롤 0°', 0), ('롤 90°', 90), ('롤 180°', 180)):     # 270° 는 Z 대칭이라 90° 와 같음
        if roll_deg is None:
            setx = old_set
        else:
            m = mat_rot(*ROLL_AXIS, roll_deg)
            setx = base_j4 + [(k, s.transformed(m, True)) for k, s in rot_parts if k != 'PLUG']
        up, wu = j4_first(setx, 1)
        dn, wd = j4_first(setx, -1)
        j4[nm] = dict(up=up, down=dn, up_by=wu, down_by=wd)
        L(f'    {nm}: 위로 {up}° {wu}, 아래로 {dn}° {wd}')
    REP['j4'] = j4

    # 차체 요 회전 (홈 자세, 2D: 차체 X = STEP Z, 차체 Y = STEP X + 100, 세로 프로파일 build_rover.log)
    def yaw_first(shapes):
        pts = []
        for s in shapes:
            for e in s.Edges:
                try:
                    ps_ = e.discretize(6)
                except Exception:
                    ps_ = [v_.Point for v_ in e.Vertexes]
                pts += [(p.x, p.z) for p in ps_ if math.hypot(p.x, p.z) >= 200]
        prof = [(-120.0, -100.0, -130.75, -110.75), (100.0, 120.0, -130.75, -110.75)]
        for i in range(0, 361):
            a = math.radians(i * 0.5)
            for x, z in pts:
                for sg in (1, -1):
                    rx = z * math.cos(sg * a) + x * math.sin(sg * a)
                    ry = -z * math.sin(sg * a) + x * math.cos(sg * a) + 100.0
                    if any(p[0] <= rx <= p[1] and p[2] <= ry <= p[3] for p in prof):
                        return i * 0.5
        return None
    arm_rest = [s for k, v in static.items() if k != 'DC12_STD' for s in v]
    yaw = dict(old=yaw_first(arm_rest + [s for k, s in old_set]))
    for rd in (0, 90):
        m = mat_rot(*ROLL_AXIS, rd)
        yaw[f'roll{rd}'] = yaw_first(arm_rest + [s for k, s in base_j4] + [s.transformed(m, True) for k, s in rot_parts if k != 'PLUG'])
    tip_old = max(s.BoundBox.XMax for k, s in old_set)
    tip_new = max(s.BoundBox.XMax for k, s in rot_parts if k != 'PLUG')
    L(f'\n[10] 차체 요 회전 (홈 자세, 2D): 지금 ±{yaw["old"]}° -> 롤 0° ±{yaw["roll0"]}°, 롤 90° ±{yaw["roll90"]}°. 집게 끝 X {tip_old:.1f} -> {tip_new:.1f}')
    REP['yaw'] = yaw
    REP['tip'] = dict(old=tip_old, new=tip_new)

    # 무게·J4 부하 (홈 자세 수평, 팔 질량 분포는 6WD 차체 build_rover 와 같은 방식)
    servo_labels = {'DC12_STD', 'DC12_W-IDLE_ALT1', 'DC12_W-IDLE_ALT001', 'DC12_W-IDLE_ALT002', 'DC12_STD001'}
    vol = {k: sum(s.Volume for s in v) for k, v in child.items()}
    steel = {k for k in child if k.startswith(('WBH', 'NUT2'))}
    rho = (700.0 - 5 * 82.0 - sum(vol[k] for k in steel) / 1000 * 7.85) / sum(v for k, v in vol.items() if k not in servo_labels and k not in steel)

    def mass(k, sols):
        if k in servo_labels or k == 'ROLL_MOTOR':
            return 82.0
        if k.startswith(('WBH', 'NUT2', 'GC_', 'M2x', 'M25')):
            return sum(s.Volume for s in sols) / 1000 * 7.85
        if k in ('RW-01', 'GripperCam_Bracket'):
            return sum(s.Volume for s in sols) / 1000 * PLA
        if k == 'CAMERA':
            return CAM_G
        return sum(s.Volume for s in sols) * rho

    def moment(pairs):
        grp = {}
        for k, s in pairs:
            grp.setdefault(k, []).append(s)
        mt, mx = 0.0, 0.0
        for k, sols in grp.items():
            m = mass(k, sols)
            so_ = [x for s in sols for x in s.Solids]
            cx = sum(x.CenterOfMass.x * x.Volume for x in so_) / sum(x.Volume for x in so_)
            mt, mx = mt + m, mx + m * (cx - C4[0])
        return mt, mx
    mo, Mo = moment(old_set)
    mn, Mn = moment(base_j4 + [x for x in rot_parts if x[0] != 'PLUG'])
    add = mn - mo
    L(f'\n[11] J4 앞 질량 {mo:.0f} -> {mn:.0f} g (+{add:.0f}: 롤 모터 {ROLL_G:g}, RW-01 {rw.Volume / 1000 * PLA:.1f}, 나사), '
      f'J4 수평 정적 부하 {Mo * 9.81e-6:.3f} -> {Mn * 9.81e-6:.3f} N·m (+{(Mn / Mo - 1) * 100:.0f}%)')
    REP['mass'] = dict(before=mo, after=mn, M_before=Mo * 9.81e-6, M_after=Mn * 9.81e-6, rw_g=rw.Volume / 1000 * PLA)

    # ---------- 7. 내보내기 ----------
    import Import
    import MeshPart
    L('\n[12] 내보내기')
    os.makedirs(os.path.dirname(OUT_STL), exist_ok=True)
    os.makedirs(IMG, exist_ok=True)
    rwo = doc.addObject('Part::Feature', 'RW01_Roll_Bracket')
    rwo.Shape = rw
    rwo.Label = 'RW01_Roll_Bracket'
    Import.export([rwo], OUT_STEP)
    m = App.Matrix()
    m.rotateY(math.radians(90))                      # -X (앞판 바깥면) -> 베드
    sp = rw.transformed(m, True)
    b = sp.BoundBox
    m2 = App.Matrix()
    m2.move(V(-b.XMin, -b.YMin, -b.ZMin))
    sp = sp.transformed(m2, True)
    mesh = MeshPart.meshFromShape(Shape=sp, LinearDeflection=0.01, AngularDeflection=math.radians(8), Relative=False)
    mesh.write(OUT_STL)
    mb = mesh.BoundBox
    L(f'    STEP {OUT_STEP} ({os.path.getsize(OUT_STEP)} B, 팔 좌표)')
    L(f'    STL {OUT_STL}: 베드 {mb.XLength:.1f} x {mb.YLength:.1f}, 높이 {mb.ZLength:.1f}, 닫힘 {mesh.isSolid()}, 비다양체 {mesh.hasNonManifolds()} '
      f'(앞판 바깥면을 베드에, 날개는 세워짐, 서포트 없음 - 창 윗변은 {WIN[3] - WIN[2]:.1f} 다리)')
    if not (mesh.isSolid() and not mesh.hasNonManifolds()):
        fails.append('stl')
    zl = []
    for k, s in tool:
        v = FS[k]
        hp, ax = V(*v['head']), V(*v['axis'])
        top = hp - ax * v['dims']['k']
        horn = 'Horn' in k
        zl.append(dict(name=f'Zone_RollTool_{k.replace("_SHCS_Roll", "")}', kind='cyl', p0=list(top), dir=list(ax * -1), d=4.0 if horn else KEY_D,
                       L=12.0 if horn else 60.0, owners=[], desc=f'손목 롤 {k} 나사 공구 공간' + (' (FR12_H104 를 J4 에 달기 전에 조이는 것을 권장)' if horn else '')))
    for i, s in enumerate(plug):
        zl.append(dict(name=f'Zone_RollTTL_{"R" if i == 0 else "L"}', kind='box', box=[s.BoundBox.XMin, s.BoundBox.XMax, s.BoundBox.YMin, s.BoundBox.YMax,
                                                                                     s.BoundBox.ZMin, s.BoundBox.ZMax],
                       owners=['roll_motor'], desc='롤 모터 TTL 플러그 + 케이블 굽힘 (RW-01 창으로 나감)'))
    mount = dict(
        note='make_wrist_roll.py 출력. RM-X52 STEP 좌표 (X 앞, Y 위, Z 오른쪽). 6WD 차체 build_rover.py 가 읽음',
        generated=REP['generated'], dx=DX, roll_axis=dict(point=list(ROLL_AXIS[0]), dir=list(ROLL_AXIS[1])),
        gripper_children=GRIP_CHILDREN,
        roll_motor=dict(source_label='DC12_STD001', spec='DYNAMIXEL XM430-W350-T (RM-X52 STEP 의 집게 서보 형상 복사)', mass_g=ROLL_G,
                        matrix=[MR.A11, MR.A12, MR.A13, MR.A14, MR.A21, MR.A22, MR.A23, MR.A24, MR.A31, MR.A32, MR.A33, MR.A34, MR.A41, MR.A42, MR.A43, MR.A44],
                        matrix_note='원래 위치(집게를 옮기기 전)의 DC12_STD001 형상에 곱함'),
        bracket_step=os.path.basename(OUT_STEP), bracket_volume=rw.Volume, bracket_bbox=[rw.BoundBox.XMin, rw.BoundBox.XMax, rw.BoundBox.YMin,
                                                                                         rw.BoundBox.YMax, rw.BoundBox.ZMin, rw.BoundBox.ZMax],
        print_up_step='-X', print_note='앞판 바깥면(+X)을 베드에, 날개 세움, 서포트 없음',
        window=dict(box=list(WIN), connector=CONN),
        screws=[dict(name=k, spec=f"M{'2' if v['dims'] is M2 else '2.5'}x{v['L']:g} SHCS", head=list(v['head']), axis=list(v['axis']), L=v['L'],
                     dk=v['dims']['dk'], k=v['dims']['k'], d=v['dims']['d'], target=v['target'], tap_d=v['tap_d'],
                     engage_design=v['engage_design'], engage_entry=(side_entry if v['target'] == 'roll_motor' and v['tap0'] is None else 0.0),
                     note=v['note']) for k, v in FS.items()],
        zones=zl,
        checks=dict(j4=j4, yaw=yaw, roll=dict(free=not rhits, rmax=rmax), mass=REP['mass'], tip=REP['tip']))
    json.dump(mount, open(OUT_JSON, 'w', encoding='utf-8'), ensure_ascii=False, indent=1, default=str)
    L(f'    장착 정보 {OUT_JSON} (6WD 차체 모델이 읽음)')

    # ---------- 8. FCStd + 그림 ----------
    L('\n[13] FCStd·그림')
    Gui.setActiveDocument(doc.Name)
    gd = Gui.getDocument(doc.Name)
    arm_root.Visibility = False
    for o in leaves(arm_root) + [arm_root]:
        o.Visibility = False
    cam_root.Visibility = False
    for o in leaves(cam_root):
        o.Visibility = False
    COL = dict(static=(0.72, 0.74, 0.78), fr=(0.20, 0.45, 0.85), roll=(0.12, 0.12, 0.14), rw=(0.95, 0.50, 0.08), grip=(0.60, 0.62, 0.66),
               gcb=(0.98, 0.78, 0.20), dark=(0.25, 0.25, 0.28), red=(0.90, 0.10, 0.10), white=(1, 1, 1), plug=(0.30, 0.70, 0.95))
    F = {}

    def feat(name, shapes, col, transp=0, label2=''):
        o = doc.addObject('Part::Feature', name)
        o.Shape = Part.makeCompound(shapes)
        o.Label2 = label2
        gd.getObject(o.Name).ShapeColor = col
        gd.getObject(o.Name).Transparency = transp
        return o
    F['static'] = feat('Arm_Fixed', [s for v in static.values() for s in v], COL['static'], label2='RM-X52 J4 까지 (그대로)')
    F['fr'] = feat('FR12_H104', FR, COL['fr'], label2='J4 모터 축의 브래킷 (그대로)')
    F['roll'] = feat('Wrist_Roll_Motor', roll, COL['roll'], label2='추가 롤 모터 XM430-W350-T (혼이 FR12_H104 에)')
    gd.getObject(rwo.Name).ShapeColor = COL['rw']
    F['rw'] = rwo
    F['grip'] = feat('Gripper_Moved', [s for v in grip.values() for s in v], COL['grip'], label2=f'RM-X52 집게 (+{DX:g})')
    F['gc'] = feat('GripCam_Bracket_Moved', gc_parts['GripperCam_Bracket'], COL['gcb'], label2=f'집게 카메라 브래킷 (+{DX:g})')
    F['gcf'] = feat('GripCam_Parts_Moved', [s for k, v in gc_parts.items() if k != 'GripperCam_Bracket' for s in v] + cam_sols, COL['dark'])
    F['fs'] = feat('Roll_Fasteners', [s for v in fs_shapes.values() for s in v], COL['dark'], label2='M2x3 8, M2.5x5 8, M2.5x16 4')
    F['plug'] = feat('Roll_TTL_Plug_Zone', plug, COL['plug'], transp=60, label2='롤 모터 TTL 플러그 공간 (가정)')
    F['old_grip'] = feat('Gripper_Original', [s for k in GRIP_CHILDREN if k not in REMOVED for s in child[k]], COL['grip'])
    F['old_gc'] = feat('GripCam_Original', [s.transformed(mat_move(-DX), True) for k, s in gc_set], COL['gcb'])
    axis_l = doc.addObject('Part::Feature', 'Roll_Axis')
    axis_l.Shape = Part.LineSegment(V(150, 210.5, 0), V(420, 210.5, 0)).toShape()
    gd.getObject(axis_l.Name).LineColor = COL['red']
    gd.getObject(axis_l.Name).LineWidth = 3.0
    mk = doc.addObject('Part::Feature', 'Frame_Marker')
    doc.recompute()
    v = gd.ActiveView
    v.setCameraType('Orthographic')

    def frame(x0, x1, y0, y1, z0, z1):
        mk.Shape = Part.makeCompound([Part.LineSegment(V(x0, y0, z0), V(x0 + 0.01, y0, z0)).toShape(),
                                      Part.LineSegment(V(x1, y1, z1), V(x1 - 0.01, y1, z1)).toShape()])
        gd.getObject(mk.Name).LineColor = COL['white']
        doc.recompute()

    def show(names, axis=True):
        for k, o in F.items():
            gd.getObject(o.Name).Visibility = k in names
        gd.getObject(axis_l.Name).Visibility = axis
        gd.getObject(mk.Name).Visibility = True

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
        p = os.path.join(IMG, name)
        v.saveImage(p, w, h, '#FFFFFF')
        L(f'    {name}: {os.path.getsize(p)} B')

    def set_roll(deg):
        pl = App.Placement(V(0, 0, 0), App.Rotation(V(*ROLL_AXIS[1]), deg), V(*ROLL_AXIS[0]))
        for k in ('roll', 'rw', 'grip', 'gc', 'gcf', 'plug'):
            F[k].Placement = pl
        doc.recompute()

    NEW = {'static', 'fr', 'roll', 'rw', 'grip', 'gc', 'gcf', 'fs'}
    SIDE = ((0, 0, 1), (0, 1, 0))
    ISO = ((1.0, 0.75, 1.1), (0, 1, 0))
    frame(-45, 390, 0, 310, -70, 70)
    show({'static', 'fr', 'old_grip', 'old_gc'}, axis=False)
    look('01a_side_before.png', *SIDE)
    show(NEW)
    look('01b_side_after.png', *SIDE)
    J4S = feat('J4_Servo', child['DC12_W-IDLE_ALT002'], COL['static'])
    F['j4s'] = J4S
    frame(105, 385, 170, 320, -70, 70)
    show((NEW - {'static'}) | {'j4s'})
    look('02a_wrist_iso_front.png', *ISO)
    look('02b_wrist_iso_back.png', (-0.9, 0.8, 1.0), (0, 1, 0))
    frame(105, 510, 170, 320, -70, 70)
    ex = {'roll': 30.0, 'rw': 85.0, 'fs': 0.0, 'grip': 140.0, 'gc': 140.0, 'gcf': 140.0}
    for k, dxx in ex.items():
        F[k].Placement = App.Placement(V(dxx, 0, 0), App.Rotation())
    axis_l.Shape = Part.LineSegment(V(140, 210.5, 0), V(560, 210.5, 0)).toShape()
    doc.recompute()
    show((NEW - {'static', 'fs'}) | {'j4s'})
    look('03_exploded_iso.png', *ISO)
    axis_l.Shape = Part.LineSegment(V(150, 210.5, 0), V(420, 210.5, 0)).toShape()
    F['fs'].Placement = App.Placement()
    frame(105, 385, 100, 320, -110, 110)
    show((NEW - {'static', 'fs'}) | {'j4s'})
    for deg in (0, 90, 180):
        set_roll(deg)
        look(f'04_roll_{deg:03d}.png', *ISO)
    set_roll(0)
    frame(165, 225, 195, 250, -40, 40)
    show({'fr', 'roll', 'rw', 'fs', 'plug'}, axis=False)
    look('05a_window_side.png', *SIDE)
    look('05b_window_iso.png', (0.6, 0.5, 1.0), (0, 1, 0))
    frame(180, 220, 195, 250, -20, 20)
    show({'rw'}, axis=False)
    look('06a_rw01_iso_back.png', (-0.9, 0.7, 1.0), (0, 1, 0))
    look('06b_rw01_iso_front.png', (1.0, 0.7, 0.9), (0, 1, 0))
    show(NEW | {'plug'})
    gd.getObject(F['plug'].Name).Visibility = False
    for k in ('old_grip', 'old_gc'):
        gd.getObject(F[k].Name).Visibility = False
    doc.saveAs(OUT_FC)
    L(f'    FCStd {OUT_FC} ({os.path.getsize(OUT_FC)} B)')
    for p, h in hashes.items():
        assert sha256(p) == h, f'입력 파일이 바뀜: {p}'
    REP['fails'] = fails
    L(f'\n=== 결과: {"통과" if not fails else "실패 " + str(fails)} ({time.time() - t0:.0f} s) ===')


try:
    main()
except Exception:
    L(traceback.format_exc())
    REP['fails'] = REP.get('fails', []) + ['exception']
finally:
    json.dump(REP, open(REP_P, 'w', encoding='utf-8'), ensure_ascii=False, indent=1, default=str)
    LOGF.close()
    os._exit(0)
