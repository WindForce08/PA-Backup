# -*- coding: utf-8 -*-
"""공차 시험편 STL 생성 (FreeCAD 1.1.4, 창 없이 실행). 결과: STL/test_coupons/*.stl, preview_test_coupons.png, test_coupons.log

출력해서 실제 부품(2020 프로파일, M3 인서트, 나사)을 끼워 보고, 맞는 틈 값을 build_rover.py 에 넣는다.
  - Coupon_Collar.stl    : 프로파일 칼라 4개. 틈 c = 0.05 / 0.10 / 0.15 / 0.20 (벽과 T홈 키 모두 같은 c). 현재 모델 = 벽 0.15, 키 0.1
                           -> CLIP['fit'] = c, CLIP['key_w'] = 6.2 - 2 * (키 틈)
  - Coupon_Dovetail.stl  : 주먹장 짝 4쌍 (소켓 블록 + 탭 블록). 틈 c = 0.05 / 0.10 / 0.15 / 0.20. 현재 모델 = 0.15 -> SPLIT['c']
  - Coupon_Holes.stl     : 두께 9 판 (하판과 같음). 줄 1 인서트 구멍 Ø3.8~4.2 (깊이 7), 줄 2 M3 통과 Ø3.2~3.6,
                           줄 3 M2.5 통과 Ø2.7~3.1, 줄 4 M5 통과 Ø5.3/5.5/5.7 + 카운터보어 Ø5.5x3 (M2.5 머리) / Ø6.5x3.4 (M3 머리)
                           현재 모델 = 인서트 4.0, M3 3.4, M2.5 2.9, M5 5.5 -> INS['hole_d'], M3_CLEAR_D, M25_CLEAR_D, M5_CLEAR_D
  - 번호 표시: 각 시험 칸 앞의 작은 돌기 개수 = 값 순서 (1 개 = 가장 작은 값). 구멍판은 왼쪽 돌기 = 줄 번호, 위쪽 돌기 = 칸 번호
치수는 build_rover.py 의 PROF / CLIP / SPLIT 값을 옮겨 적은 것이다 (바꾸면 두 파일을 같이 고칠 것).
"""
import os, math, traceback
import FreeCAD as App
import FreeCADGui as Gui
import Part
import MeshPart

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, 'STL', 'test_coupons')
logf = open(os.path.join(HERE, 'test_coupons.log'), 'w', encoding='utf-8')
V = App.Vector

# build_rover.py 와 같은 값
PROF = dict(a=20.0, slot=6.2, lip=1.8)          # 2020: 슬롯 입구 6.2, 립 1.8
CLIP = dict(wall=3.5, key_in=8.4, lead=0.8)       # 칼라 벽 3.5, 키 끝 = 중심에서 8.4
SPLIT = dict(neck=10.0, head=14.0, depth=8.0)     # 주먹장
PLATE_T = 9.0
FITS = (0.05, 0.10, 0.15, 0.20)


def L(*a):
    logf.write(' '.join(str(x) for x in a) + '\n')
    logf.flush()


def box(x0, x1, y0, y1, z0, z1):
    return Part.makeBox(x1 - x0, y1 - y0, z1 - z0, V(x0, y0, z0))


def cyl(d, z0, z1, x=0.0, y=0.0):
    return Part.makeCylinder(d / 2, z1 - z0, V(x, y, z0))


def fuse_all(sh):
    r = sh[0]
    for t in sh[1:]:
        r = r.fuse(t)
    return r.removeSplitter()


def dots(n, x0, y0, z0, pitch=4.0, d=2.5, h=1.0, along='x'):
    """번호 표시 돌기 n 개 (z0 위에)"""
    out = []
    for i in range(n):
        x, y = (x0 + i * pitch, y0) if along == 'x' else (x0, y0 - i * pitch)
        out.append(cyl(d, z0 - 0.2, z0 + h, x, y))
    return out


def collar(c, h=12.0):
    """프로파일 칼라 (원점 = 프로파일 중심, Z 0 = 바닥판 윗면). 벽·키 틈 모두 c"""
    a = PROF['a'] / 2
    ai, ao = a + c, a + c + CLIP['wall']
    kw = PROF['slot'] / 2 - c
    ring = box(-ao, ao, -ao, ao, -0.5, h).cut(box(-ai, ai, -ai, ai, -1, h + 1))
    keys = [box(CLIP['key_in'], ai + 0.5, -kw, kw, -0.5, h), box(-ai - 0.5, -CLIP['key_in'], -kw, kw, -0.5, h),
            box(-kw, kw, CLIP['key_in'], ai + 0.5, -0.5, h), box(-kw, kw, -ai - 0.5, -CLIP['key_in'], -0.5, h)]
    ld = CLIP['lead']
    lead = Part.makeLoft([Part.makePolygon([V(-ai, -ai, h - ld), V(ai, -ai, h - ld), V(ai, ai, h - ld), V(-ai, ai, h - ld), V(-ai, -ai, h - ld)]),
                          Part.makePolygon([V(-ai - ld, -ai - ld, h), V(ai + ld, -ai - ld, h), V(ai + ld, ai + ld, h),
                                            V(-ai - ld, ai + ld, h), V(-ai - ld, -ai - ld, h)])], True)
    return fuse_all([ring] + keys).cut(lead)


def dovetail_face(grow):
    """주먹장 단면 (뿌리 y = 0, 끝 y = -depth). grow > 0 이면 바깥 오프셋 (소켓)"""
    n, hd, dp = SPLIT['neck'] / 2, SPLIT['head'] / 2, SPLIT['depth']
    f = Part.Face(Part.makePolygon([V(-n, 1.0, 0), V(n, 1.0, 0), V(n, 0, 0), V(hd, -dp, 0), V(-hd, -dp, 0), V(-n, 0, 0), V(-n, 1.0, 0)]))
    if grow > 0:
        f = f.makeOffset2D(grow, join=2)
    return f.Faces[0]


def make_collar_coupon():
    pitch = 40.0
    base = box(-20, pitch * (len(FITS) - 1) + 20, -26, 20, -4, 0)
    parts = [base]
    for i, c in enumerate(FITS):
        cx = i * pitch
        co = collar(c)
        co.translate(V(cx, 0, 0))
        parts.append(co)
        parts += dots(i + 1, cx - (i * 2.0), -22, 0)
    sh = fuse_all(parts)
    assert len(sh.Solids) == 1
    return sh


def make_dovetail_coupon():
    """주먹장 짝 4쌍: 소켓 블록 (40 x 20) 과 탭 블록 (40 x 16 + 탭 8). 두 블록을 15 mm 떨어뜨려 같은 판에 배치 (서로 다른 솔리드)"""
    solids = []
    for i, c in enumerate(FITS):
        x0 = i * 50.0
        sock = box(x0 - 20, x0 + 20, -20, 0, 0, PLATE_T)
        cut = Part.Face(dovetail_face(c).OuterWire).extrude(V(0, 0, PLATE_T + 2))
        cut.translate(V(x0, 0, -1))
        # 소켓: 블록의 +Y 가장자리(y = 0)에서 -Y 로 파인 홈 (틈 c 만큼 크게)
        sock = sock.cut(cut)
        sock = fuse_all([sock] + dots(i + 1, x0 - 15, -16, PLATE_T))
        tab_blk = box(x0 - 20, x0 + 20, 16, 32, 0, PLATE_T)
        tab = Part.Face(dovetail_face(0).OuterWire).extrude(V(0, 0, PLATE_T))
        tab.translate(V(x0, 16, 0))           # 뿌리 y = 16, 끝 y = 8 (소켓에 끼울 때 블록 사이 틈 0)
        tab_blk = fuse_all([tab_blk, tab] + dots(i + 1, x0 - 15, 28, PLATE_T))
        solids += [sock.Solids[0], tab_blk.Solids[0]]
    return Part.makeCompound(solids)


def make_holes_coupon():
    rows = [('인서트 구멍 (깊이 7)', (3.8, 3.9, 4.0, 4.1, 4.2), 'blind'),
            ('M3 통과', (3.2, 3.3, 3.4, 3.5, 3.6), 'thru'),
            ('M2.5 통과', (2.7, 2.8, 2.9, 3.0, 3.1), 'thru'),
            ('M5 통과 + 카운터보어', (5.3, 5.5, 5.7), 'thru')]
    px, py = 18.0, 13.0
    W, H = 20 + px * 5, 22 + py * len(rows)
    plate = box(0, W, 0, H, 0, PLATE_T)
    cuts, add = [], []
    for r, (nm, ds, kind) in enumerate(rows):
        y = H - 14 - r * py
        add += dots(r + 1, 4, y + 2.0, PLATE_T, pitch=3.0, d=2.0, h=0.8, along='y')
        for j, d in enumerate(ds):
            x = 18 + j * px
            cuts.append(cyl(d, PLATE_T - 7 if kind == 'blind' else -1, PLATE_T + 1, x, y))
        if r == 3:          # 카운터보어 2개 (M2.5 머리용 Ø5.5x3, M3 머리용 Ø6.5x3.4 + Ø3.4 통과)
            for j, (cd, ch, hd) in enumerate(((5.5, 3.0, 2.9), (6.5, 3.4, 3.4))):
                x = 18 + (3 + j) * px
                cuts += [cyl(cd, PLATE_T - ch, PLATE_T + 1, x, y), cyl(hd, -1, PLATE_T + 1, x, y)]
    for j in range(5):
        add += dots(j + 1, 18 + j * px - (j * 1.5), H - 4, PLATE_T, pitch=3.0, d=2.0, h=0.8)
    sh = plate
    for c in cuts:
        sh = sh.cut(c)
    sh = fuse_all([sh] + add)
    assert len(sh.Solids) == 1
    return sh, rows


def write_stl(name, sh):
    pth = os.path.join(OUT, name)
    b = sh.BoundBox
    m = App.Matrix()
    m.move(V(-b.XMin, -b.YMin, -b.ZMin))
    s2 = sh.transformed(m, True)
    mesh = MeshPart.meshFromShape(Shape=s2, LinearDeflection=0.01, AngularDeflection=math.radians(8), Relative=False)
    mesh.write(pth)
    mb = mesh.BoundBox
    L(f"  {name}: {mb.XLength:.1f} x {mb.YLength:.1f} x {mb.ZLength:.1f}, 면 {mesh.CountFacets}, 솔리드 {len(sh.Solids)}")
    return s2


def main():
    os.makedirs(OUT, exist_ok=True)
    L('=== 공차 시험편 ===')
    L(f"  틈 값 (돌기 1~4 개): {FITS}")
    shapes = {}
    shapes['Coupon_Collar.stl'] = write_stl('Coupon_Collar.stl', make_collar_coupon())
    shapes['Coupon_Dovetail.stl'] = write_stl('Coupon_Dovetail.stl', make_dovetail_coupon())
    hs, rows = make_holes_coupon()
    shapes['Coupon_Holes.stl'] = write_stl('Coupon_Holes.stl', hs)
    for r, (nm, ds, _) in enumerate(rows):
        L(f"  구멍판 줄 {r + 1} (왼쪽 돌기 {r + 1}개): {nm} {ds}")
    # 미리보기
    doc = App.newDocument('Coupons')
    x = 0.0
    cols = {'Coupon_Collar.stl': (0.95, 0.55, 0.15), 'Coupon_Dovetail.stl': (0.62, 0.78, 0.92), 'Coupon_Holes.stl': (0.80, 0.82, 0.86)}
    for nm, sh in shapes.items():
        s3 = sh.copy()
        m = App.Matrix()
        m.move(V(0, x, 0))
        s3 = s3.transformed(m, True)
        o = doc.addObject('Part::Feature', nm.replace('.stl', ''))
        o.Shape = s3
        o.ViewObject.ShapeColor = cols[nm]
        x += s3.BoundBox.YLength + 15
    doc.recompute()
    App.ParamGet('User parameter:BaseApp/Preferences/View').SetBool('UseNavigationAnimations', False)
    v = Gui.ActiveDocument.ActiveView
    v.setCameraType('Orthographic')
    v.viewIsometric()
    Gui.updateGui()
    v.fitAll()
    for _ in range(3):
        Gui.updateGui()
    img = os.path.join(HERE, 'preview_test_coupons.png')
    v.saveImage(img, 1600, 1100, '#FFFFFF')
    L(f"  미리보기 {img}")
    L('완료')


try:
    main()
except Exception:
    L(traceback.format_exc())
finally:
    logf.close()
    os._exit(0)
