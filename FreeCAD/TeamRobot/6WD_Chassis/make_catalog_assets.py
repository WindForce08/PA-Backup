# -*- coding: utf-8 -*-
"""부품 도감용 그림·3D 메쉬·측정값 만들기 (FreeCAD 1.1.4 GUI, 창 없이 실행).

TeamRobot_6WD_Chassis.FCStd 를 임시 사본으로 열어 (저장하지 않음) 부품마다
  - catalog/img/<id>_part.png : 그 부품만 (첫 번째 인스턴스)
  - catalog/img/<id>_loc.png  : 로봇 전체(반투명 회색) 위에 그 부품의 모든 인스턴스를 색으로 표시
  - catalog/stl/<id>.stl      : 3D 보기용 메쉬 (첫 번째 인스턴스, 중심 = 원점, 모델 방향)
  - catalog/data_model.json   : 인스턴스 이름·개수, 크기, 부피, 질량(나사·인서트·브래킷)
를 만든다. 페이지는 make_catalog_page.py 가 만든다.

실행: FREECAD_USER_HOME=<임시> QT_QPA_PLATFORM=offscreen <FreeCAD AppImage> make_catalog_assets.py
"""
import os, csv, json, math, shutil, tempfile, time, traceback
import FreeCAD as App
import FreeCADGui as Gui
import Part
import Mesh
import MeshPart

HERE = os.path.dirname(os.path.abspath(__file__))
FC = os.path.join(HERE, 'TeamRobot_6WD_Chassis.FCStd')
OUT = os.path.join(HERE, 'catalog')
IMG, STL = os.path.join(OUT, 'img'), os.path.join(OUT, 'stl')
LOG = os.path.join(OUT, 'make_catalog_assets.log')
BG = '#F1F3F5'
HI = (0.93, 0.42, 0.12)          # 강조 색
GHOST = (0.62, 0.65, 0.70)
V = App.Vector
DENS = dict(steel=7.85, brass=8.50, al=2.70, nylon=1.15)
MAX_FACETS = 60000

# BOM 번호 -> 모델에서 찾을 객체 (이름 앞부분 또는 정확한 이름), proxy = 모델에 없어 상대 부품으로 위치만 표시
P_ = lambda *n: dict(pre=list(n))
E_ = lambda *n: dict(exact=list(n))
MAP = {
    'F01': P_('M25x8_SHCS_'), 'F02': P_('M3x12_SHCS_'), 'F05': P_('M5x20_SHCS_'), 'F06': P_('M5x10_BHCS_'),
    'F07': P_('PH_M3x8_'), 'F08': P_('PH_M2x6_'), 'F09': P_('Standoff_M3_'), 'F10': P_('M25x6_SHCS_Arm'),
    'F11': P_('M25x14_SHCS_GripCam'), 'N03': P_('M25_Nut_GripCam'),
    'F12': P_('M2x3_SHCS_Roll'), 'F13': P_('M25x5_SHCS_Roll'), 'F14': P_('M25x16_SHCS_Roll'),
    'F15': P_('UNC14x38_SHCS_'), 'F16': E_('M3x10_BHCS_RealSense'), 'N04': dict(exact=['M3x10_BHCS_RealSense'], proxy=True),
    'F17': P_('M3x18_SHCS_Top_'),
    'N01': dict(pre=['Insert_'], mat='brass'), 'N02': dict(pre=['M5x10_BHCS_'], proxy=True),
    'W01': dict(pre=['PH_M3x8_OpenCR_'], proxy=True), 'W02': dict(pre=['M5x20_SHCS_'], proxy=True),
    'S01': E_('Profile_L', 'Profile_R'), 'S02': E_('Profile_Cross'),
    'S04': dict(pre=['Battery_Strap_'], mat='nylon'),
    'E01': P_('Motor_'), 'E02': E_('OpenCR_Top', 'OpenCR_Bottom'), 'E03': E_('Jetson_Top'), 'E04': E_('TFmini_Front'),
    'E05': E_('Battery_1', 'Battery_2'), 'E06': E_('D435_Front', 'D435_Rear'), 'E07': E_('Arm_RMX52'), 'E08': E_('GripperCam_UC684'),
    'E09': E_('Wrist_Roll_Motor'), 'E10': E_('LDS03_Front', 'LDS03_Rear'),
    'L01': dict(pre=['Motor_'], exact=['Arm_RMX52', 'OpenCR_Bottom', 'OpenCR_Top'], proxy=True),
    'L02': dict(exact=['OpenCR_Bottom'], proxy=True), 'L03': dict(exact=['D435_Front', 'D435_Rear', 'Jetson_Top'], proxy=True),
    'L04': dict(exact=['OpenCR_Bottom', 'OpenCR_Top', 'Jetson_Top'], proxy=True),
    'L05': dict(exact=['Battery_1', 'Battery_2', 'OpenCR_Bottom', 'OpenCR_Top'], proxy=True), 'L06': dict(exact=['Jetson_Top'], proxy=True),
    'L07': dict(exact=['GripperCam_UC684', 'Jetson_Top'], proxy=True), 'L08': dict(exact=['Wrist_Roll_Motor', 'Arm_RMX52'], proxy=True),
    'L09': dict(exact=['LDS03_Front', 'LDS03_Rear', 'Jetson_Top'], proxy=True),
    'T01': E_('Wheel_L1', 'Wheel_L2', 'Wheel_L3', 'Wheel_R1', 'Wheel_R2', 'Wheel_R3'),
    'T04': P_('M2x3_SHCS_Wheel_'), 'T05': dict(exact=['Battery_1', 'Battery_2'], proxy=True),
    'C01': dict(image='preview_detail_plate_split.png', proxy=True),
    'C02': dict(exact=['BasePlate_Front', 'BasePlate_Rear', 'TopPlate_Front', 'TopPlate_Rear', 'SideWall_L', 'SideWall_R',
                       'Lidar_Bracket', 'Jetson_Clamp_RL', 'Jetson_Clamp_RR', 'Jetson_Clamp_FL', 'Jetson_Clamp_FR',
                       'Corner_Bracket_L', 'Corner_Bracket_R', 'GripperCam_Bracket', 'RW01_Roll_Bracket', 'LidarMount_F', 'LidarMount_R'], proxy=True),
}
PRINTED = [('P01', ['BasePlate_Front']), ('P02', ['BasePlate_Rear']), ('P03', ['TopPlate_Front']), ('P04', ['TopPlate_Rear']),
           ('P05', ['SideWall_L', 'SideWall_R']), ('P06', ['Lidar_Bracket']),
           ('P07', ['Jetson_Clamp_FL', 'Jetson_Clamp_FR', 'Jetson_Clamp_RL', 'Jetson_Clamp_RR']),
           ('P08', ['Corner_Bracket_L', 'Corner_Bracket_R']), ('P09', ['GripperCam_Bracket']), ('P10', ['RW01_Roll_Bracket']),
           ('P11', ['RealSense_Bracket']), ('P12', ['LidarMount_F', 'LidarMount_R'])]
SKIP = ('Zone_', 'ShaftDir_', 'TFmini_FOV_Display', 'SplitTool', 'TopSplitTool', 'TopProfileHole')

logf = None


def L(*a):
    logf.write(' '.join(str(x) for x in a) + '\n')
    logf.flush()


def crop(path, margin=18):
    from PySide import QtGui
    import numpy as np
    im = QtGui.QImage(path).convertToFormat(QtGui.QImage.Format_RGB32)
    w, h, bpl = im.width(), im.height(), im.bytesPerLine()
    arr = np.frombuffer(bytes(im.constBits())[:bpl * h], dtype=np.uint8).reshape(h, bpl)[:, :w * 4].reshape(h, w, 4)
    bg = np.array([0xF5, 0xF3, 0xF1])          # BGRA 순서 (Format_RGB32)
    diff = np.abs(arr[:, :, :3].astype(int) - bg).max(axis=2)
    ys, xs = np.where(diff > 10)
    if len(xs) == 0:
        return
    x0, x1 = max(int(xs.min()) - margin, 0), min(int(xs.max()) + margin, w - 1)
    y0, y1 = max(int(ys.min()) - margin, 0), min(int(ys.max()) + margin, h - 1)
    im.copy(x0, y0, x1 - x0 + 1, y1 - y0 + 1).save(path)


def main():
    global logf
    os.makedirs(IMG, exist_ok=True)
    os.makedirs(STL, exist_ok=True)
    for d in (IMG, STL):
        for f in os.listdir(d):
            os.remove(os.path.join(d, f))
    logf = open(LOG, 'w', encoding='utf-8')
    t0 = time.time()
    App.ParamGet('User parameter:BaseApp/Preferences/View').SetBool('UseNavigationAnimations', False)
    App.ParamGet('User parameter:BaseApp/Preferences/Document').SetBool('CreateBackupFiles', False)
    tmp = tempfile.mkdtemp()
    src = os.path.join(tmp, 'model.FCStd')
    shutil.copy(FC, src)
    doc = App.openDocument(src)
    Gui.setActiveDocument(doc.Name)
    gdoc = Gui.ActiveDocument
    view = gdoc.ActiveView
    view.setCameraType('Orthographic')
    L('열기', FC, f'{time.time() - t0:.1f}s', len(doc.Objects), '객체')

    # 실제 메쉬 (바퀴·OpenCR, 사용자 STL): 이름 = <검사용 솔리드>_Mesh. 솔리드는 숨겨져 있지만 고르기·위치 그림에는 솔리드를 쓰고,
    #   전체 그림·부품 그림·3D 보기에는 메쉬를 쓴다
    meshes = {o.Name[:-5]: o for o in doc.Objects if o.TypeId == 'Mesh::Feature' and o.Name.endswith('_Mesh')}
    for mo in meshes.values():
        mo.ViewObject.Visibility = False
    # 보이는 실제 형상 (지금 화면에 나오는 것). 가져온 STEP 원본(App::Part 아래)은 링크가 그리므로 건드리지 않음
    vis, hide = [], []
    for o in doc.Objects:
        vo = o.ViewObject
        if vo is None or (not vo.Visibility and o.Name not in meshes) or o.TypeId in ('App::DocumentObjectGroup', 'App::Part', 'Spreadsheet::Sheet'):
            continue
        if not hasattr(o, 'Shape') or any(p.TypeId == 'App::Part' for p in o.InListRecursive):
            continue
        hide.append(o)
        if o.Name.startswith(SKIP):
            continue
        try:
            sh = Part.getShape(o, '', needSubElement=False, transform=True)
        except Exception:
            continue
        if sh.isNull() or not sh.Solids:
            continue
        vis.append((o, sh))
    shapes = {o.Name: sh for o, sh in vis}
    L('보이는 실제 형상', len(vis), '/ 숨길 객체', len(hide))
    for o in hide:
        o.ViewObject.Visibility = False
    # 반투명 회색 고스트 (원본 하나마다 하나 - 대상 부품의 고스트만 숨기면 겹쳐 그려지지 않음)
    ghost = {}
    for o, sh in vis:
        g = doc.addObject('Part::Feature', 'GH_' + o.Name)
        g.Shape = Part.makeCompound(sh.Solids)
        g.ViewObject.ShapeColor = GHOST
        g.ViewObject.DisplayMode = 'Shaded'
        g.ViewObject.Transparency = 78
        g.ViewObject.Visibility = False
        ghost[o.Name] = g
    doc.recompute()

    def look(d, up=(0, 0, 1)):
        d = V(*d); d.normalize(); up = V(*up)
        x = up.cross(d); x.normalize(); y = d.cross(x)
        m = App.Matrix(x.x, y.x, d.x, 0, x.y, y.y, d.y, 0, x.z, y.z, d.z, 0, 0, 0, 0, 1)
        view.setCameraOrientation(App.Rotation(m).Q)

    def snap(path, d, w, h):
        look(d)
        Gui.updateGui()
        view.fitAll()
        for _ in range(3):
            Gui.updateGui()
        view.saveImage(path, w, h, BG)
        crop(path)

    def select(spec):
        names = []
        for o, _ in vis:
            n = o.Name
            if n in spec.get('exact', []) or any(n.startswith(p) for p in spec.get('pre', [])):
                names.append(n)
        return names

    def render_part(name, path):
        o = meshes.get(name) or doc.getObject(name)
        tr = o.ViewObject.Transparency if hasattr(o.ViewObject, 'Transparency') else 0
        if hasattr(o.ViewObject, 'Transparency'):
            o.ViewObject.Transparency = 0
        o.ViewObject.Visibility = True
        snap(path, (1.0, 1.25, 0.95), 900, 700)
        o.ViewObject.Visibility = False
        if hasattr(o.ViewObject, 'Transparency'):
            o.ViewObject.Transparency = tr

    def render_loc(names, path):
        for n, g in ghost.items():
            g.ViewObject.Visibility = n not in names
        his = []
        for n in names:
            h = doc.addObject('Part::Feature', 'HI_' + n)
            h.Shape = Part.makeCompound(shapes[n].Solids)
            h.ViewObject.ShapeColor = HI
            h.ViewObject.LineColor = (0.55, 0.22, 0.05)
            his.append(h)
            b = shapes[n].BoundBox
            if b.DiagonalLength < 25:              # 작은 부품 (나사·인서트): 위치 표시 원
                r = doc.addObject('Part::Feature', 'HR_' + n)
                r.Shape = Part.makeSphere(8.0, b.Center)
                r.ViewObject.ShapeColor = HI
                r.ViewObject.DisplayMode = 'Shaded'
                r.ViewObject.Transparency = 55
                his.append(r)
        doc.recompute()
        zmax = max(shapes[n].BoundBox.ZMax for n in names)
        d = (1.0, 1.25, -0.85) if zmax <= 0.5 else (1.0, 1.25, 0.95)
        snap(path, d, 1500, 1250)
        for h in his:
            doc.removeObject(h.Name)
        for g in ghost.values():
            g.ViewObject.Visibility = False
        return 'bottom' if zmax <= 0.5 else 'top'

    def export_mesh(sh, path):
        sh = Part.makeCompound(sh.Solids)
        c = sh.BoundBox.Center
        m = App.Matrix(); m.move(c * -1)
        sh = sh.transformed(m, True)
        ld = max(0.02, sh.BoundBox.DiagonalLength / 2000)
        for _ in range(6):
            me = MeshPart.meshFromShape(Shape=sh, LinearDeflection=ld, AngularDeflection=math.radians(20), Relative=False)
            if me.CountFacets <= MAX_FACETS:
                break
            ld *= 2.0
        if me.CountFacets > MAX_FACETS:            # 작은 솔리드가 많은 STEP (Jetson): 메쉬 줄이기
            me.decimate(2.0, min(0.95, 1.0 - MAX_FACETS / me.CountFacets))
        me.write(path)
        return me.CountFacets, round(ld, 3)

    def export_real_mesh(mo, path):
        me = mo.Mesh.copy()
        me.Placement = App.Placement()
        me.transform(mo.Placement.toMatrix())
        m = App.Matrix(); m.move(me.BoundBox.Center * -1)
        me.transform(m)
        if me.CountFacets > MAX_FACETS:
            me.decimate(0.05, min(0.95, 1.0 - MAX_FACETS / me.CountFacets))
        me.write(path)
        return me.CountFacets, 0.0

    def measure(names, mat=None):
        sh = shapes[names[0]]
        b = sh.BoundBox
        vol = sum(abs(s.Volume) for s in sh.Solids)
        out = dict(bbox=[round(b.XLength, 2), round(b.YLength, 2), round(b.ZLength, 2)], volume_mm3=round(vol, 1))
        if mat:
            out['mass_each_g'] = round(vol / 1000 * DENS[mat], 2)
        return out

    data = dict(generated=time.strftime('%Y-%m-%d %H:%M'), source=os.path.basename(FC), items={})
    # 전체 로봇 그림 (페이지 머리)
    for o, _ in vis:
        (meshes.get(o.Name) or o).ViewObject.Visibility = True
    snap(os.path.join(IMG, 'robot.png'), (1.0, 1.25, 0.95), 1600, 1400)
    for o, _ in vis:
        (meshes.get(o.Name) or o).ViewObject.Visibility = False

    rows = list(csv.DictReader(open(os.path.join(HERE, 'BOM_purchased_parts.csv'), encoding='utf-8-sig')))
    jobs = [(r['No'], MAP.get(r['No'], {})) for r in rows] + [(pid, dict(exact=names, printed=True)) for pid, names in PRINTED]
    for pid, spec in jobs:
        t1 = time.time()
        it = dict(id=pid, proxy=bool(spec.get('proxy')), ref=bool(spec.get('ref')))
        if 'image' in spec:
            shutil.copy(os.path.join(HERE, spec['image']), os.path.join(IMG, f'{pid}_loc.png'))
            it.update(loc_img=f'img/{pid}_loc.png', instances=[])
            data['items'][pid] = it
            L(pid, '기존 그림 사용', spec['image'])
            continue
        names = select(spec)
        if not names:
            L(pid, '모델 객체 없음')
            data['items'][pid] = it
            continue
        it['instances'] = names
        it['view'] = render_loc(names, os.path.join(IMG, f'{pid}_loc.png'))
        it['loc_img'] = f'img/{pid}_loc.png'
        if not spec.get('proxy'):
            render_part(names[0], os.path.join(IMG, f'{pid}_part.png'))
            it['part_img'] = f'img/{pid}_part.png'
            if names[0] in meshes:
                nf, ld = export_real_mesh(meshes[names[0]], os.path.join(STL, f'{pid}.stl'))
            else:
                nf, ld = export_mesh(shapes[names[0]], os.path.join(STL, f'{pid}.stl'))
            it.update(stl=f'stl/{pid}.stl', facets=nf, deflection=ld)
            it.update(measure(names, spec.get('mat')))
        data['items'][pid] = it
        L(pid, len(names), '개', names[:3], f'{time.time() - t1:.1f}s', it.get('facets', ''))
    json.dump(data, open(os.path.join(OUT, 'data_model.json'), 'w', encoding='utf-8'), ensure_ascii=False, indent=1)
    tot = sum(os.path.getsize(os.path.join(d, f)) for d in (IMG, STL) for f in os.listdir(d))
    L(f'완료 {time.time() - t0:.1f}s, 파일 {len(os.listdir(IMG))} 그림 + {len(os.listdir(STL))} STL, {tot / 1e6:.1f} MB')
    App.closeDocument(doc.Name)
    shutil.rmtree(tmp, ignore_errors=True)


try:
    main()
except Exception:
    if logf:
        L(traceback.format_exc())
finally:
    if logf:
        logf.close()
    os._exit(0)
