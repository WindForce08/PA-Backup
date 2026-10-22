# -*- coding: utf-8 -*-
"""build_rover.py 결과물 독립 검사 (새 FreeCAD 프로세스에서 실행, 파일은 저장하지 않음).

  1. TeamRobot_6WD_Chassis.FCStd 열기 -> 재계산 -> 오류 객체 / 주요 객체 / 하판 치수 확인
  2. 파라메트릭 갱신 확인: Params 의 MotorPitch, PlateW, ProfileX, SplitY, ArmY 를 바꿔 모터·나사·버팀벽·프로파일·
     하판/벽 구멍·하판 분할 조각·RM-X52 팔과 윗판 홀더가 따라오는지 확인 후 원래 값으로 복원
  3. TeamRobot_6WD_Chassis.step 을 ImportGui 로 다시 가져와 최상위 부품 이름, 부품별 솔리드 수·부피, 전체 bbox 를
     build_rover.py 가 기록한 모델 값(build_report.json)과 비교

실행: FREECAD_USER_HOME=<임시> QT_QPA_PLATFORM=offscreen <FreeCAD 1.1.4 AppImage> verify_outputs.py
결과: verify_outputs.log
"""
import os, math, time, traceback
import FreeCAD as App
import FreeCADGui as Gui
import Part
import Mesh

HERE = os.path.dirname(os.path.abspath(__file__))
FC = os.path.join(HERE, 'TeamRobot_6WD_Chassis.FCStd')
ST = os.path.join(HERE, 'TeamRobot_6WD_Chassis.step')
logf = open(os.path.join(HERE, 'verify_outputs.log'), 'w', encoding='utf-8')
RESULT = []


def L(*a):
    logf.write(' '.join(str(x) for x in a) + '\n')
    logf.flush()


def check(name, ok, detail=''):
    RESULT.append((name, bool(ok)))
    L(f"  {'OK' if ok else 'NG'}  {name}  {detail}")


def fbb(b):
    return f"X[{b.XMin:.2f},{b.XMax:.2f}] Y[{b.YMin:.2f},{b.YMax:.2f}] Z[{b.ZMin:.2f},{b.ZMax:.2f}]"


def holes(shape, d, zlen=None):
    """Z 축 구멍 중심. zlen 을 주면 깊이(면 높이)가 같은 것만 (Ø5.5 M5 통과 구멍 9 vs 모터 카운터보어 3 구분)"""
    return sorted({(round(f.Surface.Center.x, 3), round(f.Surface.Center.y, 3)) for f in shape.Faces
                   if isinstance(f.Surface, Part.Cylinder) and abs(f.Surface.Radius * 2 - d) < 1e-3
                   and abs(abs(f.Surface.Axis.z) - 1) < 1e-6 and (zlen is None or abs(f.BoundBox.ZLength - zlen) < 1e-3)})


def holes_x(shape, d):
    """축이 X 인 구멍의 (Y, Z) 중심"""
    return sorted({(round(f.Surface.Center.y, 3), round(f.Surface.Center.z, 3)) for f in shape.Faces
                   if isinstance(f.Surface, Part.Cylinder) and abs(f.Surface.Radius * 2 - d) < 1e-3
                   and abs(abs(f.Surface.Axis.x) - 1) < 1e-6})


BUTS = [f'Buttress_{s}{k}' for s in 'LR' for k in (1, 2, 3)]


def main():
    L('=== 결과물 독립 검사 ===', time.strftime('%Y-%m-%d %H:%M:%S'))
    L('FreeCAD', '.'.join(App.Version()[:3]), App.Version()[3])
    L(f"\n[1] FCStd 열기: {FC} ({os.path.getsize(FC)} bytes)")
    t = time.time()
    doc = App.openDocument(FC)
    L(f"  열기 {time.time() - t:.1f}s, 객체 {len(doc.Objects)}개")
    doc.recompute()
    bad = [o.Name for o in doc.Objects if 'Invalid' in o.State or 'Error' in o.State]
    check('재계산 후 오류 객체 없음', not bad, str(bad))
    need = ['Params', 'BasePlate', 'Motor_L1', 'Motor_L2', 'Motor_L3', 'Motor_R1', 'Motor_R2', 'Motor_R3', 'OpenCR_Bottom',
            'TFmini_Front', 'Jetson_Top', 'OpenCR_Top', 'Battery_1', 'Battery_2', 'Mounting_Brackets', 'Fasteners',
            'SideWall_L', 'SideWall_R', 'Profile_L', 'Profile_R', 'Profile_Collar_L', 'Profile_Collar_R', 'BasePlate_Master', 'BasePlate_Front', 'TopPlate', 'TopPlate_Front', 'TopPlate_Rear',
            'BasePlate_Rear', 'Profile_Cross', 'Corner_Bracket_L', 'Corner_Bracket_R', 'D435_Front', 'D435_Rear', 'SideWall_L_Base', 'SideWall_R_Base',
            'Arm_RMX52', 'Arm_Holder', 'TopPlate_Master', 'GripperCam_Bracket', 'GripperCam_UC684', 'FS_GripperCam',
            'Wrist_Roll_Motor', 'RW01_Roll_Bracket', 'FS_WristRoll', 'Wheels', 'OpenCR_Bottom_Mesh', 'OpenCR_Top_Mesh',
            'RealSense', 'RealSense_Bracket', 'FS_RealSense', 'M3x10_BHCS_RealSense', 'UNC14x38_SHCS_D435_Front', 'UNC14x38_SHCS_D435_Rear',
            'LDS03', 'LDS03_Front', 'LDS03_Rear', 'LidarMount_F', 'LidarMount_R', 'FS_LDS03'] + \
        [f'M3x18_SHCS_Top_{t}' for t in ('FootL1_1', 'FootL1_2', 'FootR1_1', 'FootR1_2', 'LEnd', 'REnd')] + BUTS + \
        [f'Wheel_{t}{k}' for t in 'LR' for k in ('1', '2', '3')] + [f'Wheel_{t}{k}_Mesh' for t in 'LR' for k in ('1', '2', '3')]
    labels = {o.Label for o in doc.Objects}
    check('요청 객체 이름 모두 존재', all(n in labels for n in need), str([n for n in need if n not in labels]))
    plate = doc.getObject('BasePlate')
    b = plate.Shape.BoundBox
    check('하판 250 x 270 x 9, 윗면 Z=0', abs(b.XLength - 250) < 1e-6 and abs(b.YLength - 270) < 1e-6 and
          abs(b.ZLength - 9) < 1e-6 and abs(b.ZMax) < 1e-6, fbb(b))
    check('하판 단일 유효 솔리드', len(plate.Shape.Solids) == 1 and plate.Shape.isValid())
    for n in ('SideWall_L', 'SideWall_R'):
        wb = doc.getObject(n + '_Base').Shape.BoundBox
        check(f'{n} 벽 판 높이 80, 두께 7, 길이 270, 하판 윗면 위', abs(wb.ZLength - 80) < 1e-6 and abs(wb.XLength - 7) < 1e-6 and
              abs(wb.YLength - 270) < 1e-6 and abs(wb.ZMin) < 1e-6, fbb(wb))
        ws_ = doc.getObject(n).Shape
        check(f'{n} 벽 + 버팀벽 3개가 한 몸 (두께 방향 7 + 24)', len(ws_.Solids) == 1 and abs(ws_.BoundBox.XLength - 31) < 1e-6,
              fbb(ws_.BoundBox))
    for n, sx in (('Profile_L', -1), ('Profile_R', 1)):
        pb = doc.getObject(n).Shape.BoundBox
        check(f'{n} 20 x 20 x 450, 하판 윗면에서 수직, 중심 ({sx * 110}, -120.75)',
              abs(pb.XLength - 20) < 1e-6 and abs(pb.YLength - 20) < 1e-6 and abs(pb.ZLength - 450) < 1e-6 and abs(pb.ZMin) < 1e-6
              and abs(pb.Center.x - sx * 110) < 1e-6 and abs(pb.Center.y + 120.75) < 1e-6, fbb(pb))
        fsg = doc.getObject(f'FS_{n}')
        check(f'{n} 고정 나사 M5 1개', fsg is not None and [o.Label for o in fsg.Group] == [f'M5x20_SHCS_{n}'],
              str([o.Label for o in fsg.Group]) if fsg else '그룹 없음')
    BED = 256.0
    for n in ('BasePlate_Front', 'BasePlate_Rear', 'TopPlate_Front', 'TopPlate_Rear'):
        o = doc.getObject(n)
        bb = o.Shape.BoundBox
        check(f'{n} 단일 유효 솔리드, 베드 {BED:g} 안 (X {bb.XLength:.1f}, Y {bb.YLength:.1f}, 두께 {bb.ZLength:.1f})',
              len(o.Shape.Solids) == 1 and o.Shape.isValid() and max(bb.XLength, bb.YLength, bb.ZLength) <= BED, fbb(bb))
    check('하판 두 조각이 겹치지 않음', doc.getObject('BasePlate_Front').Shape.common(doc.getObject('BasePlate_Rear').Shape).Volume < 1e-3)
    rb = doc.getObject('BasePlate_Rear').Shape.BoundBox
    check('하판 뒤 조각에 칼라가 한 몸 (윗면 Z 25, 단일 솔리드)', abs(rb.ZMax - 25) < 1e-6 and len(doc.getObject('BasePlate_Rear').Shape.Solids) == 1,
          fbb(rb))
    tb_ = doc.getObject('TopPlate').Shape.BoundBox
    tr_ = doc.getObject('TopPlate_Rear').Shape.BoundBox
    check('윗판 250 x 270 x 9 가 벽 윗면 위 (Z 80 ~ 89), 뒤 조각에 칼라·퍽 컵 12 (맨 위 Z 169)',
          abs(tb_.XLength - 250) < 1e-6 and abs(tb_.YLength - 270) < 1e-6 and abs(tb_.ZMin - 80) < 1e-6 and abs(tb_.ZMax - 89) < 1e-6
          and abs(tr_.ZMax - 169) < 1e-6, fbb(tb_))
    check('윗판 두 조각이 겹치지 않음', doc.getObject('TopPlate_Front').Shape.common(doc.getObject('TopPlate_Rear').Shape).Volume < 1e-3)
    tf_ = doc.getObject('TopPlate_Front').Shape
    check('윗판 앞 조각에 RM-X52 홀더가 한 몸 (윗면 Z 120, 단일 솔리드)', abs(tf_.BoundBox.ZMax - 120) < 1e-6 and len(tf_.Solids) == 1,
          fbb(tf_.BoundBox))
    arm = doc.getObject('Arm_RMX52')
    ab = Part.getShape(arm, '', needSubElement=False, transform=True).BoundBox
    fwd = arm.Placement.Rotation.multVec(App.Vector(1, 0, 0))
    check('RM-X52: 요축 (0, 100), 맨 아래 서보 바닥 Z 91 (윗판 윗면 + 2), 팔이 +Y 앞을 봄',
          abs(arm.Placement.Base.x) < 1e-9 and abs(arm.Placement.Base.y - 100) < 1e-9 and abs(ab.ZMin - 91) < 0.02
          and fwd.y > 0.999999 and ab.YMax > 350, f"{fbb(ab)}, 앞 방향 {tuple(round(c, 4) for c in fwd)}")
    fsa = doc.getObject('FS_Arm')
    check('RM-X52 홀더 나사 M2.5x6 10개', fsa is not None and len(fsa.Group) == 10 and all(o.Label.startswith('M25x6_SHCS_Arm') for o in fsa.Group),
          str(len(fsa.Group)) if fsa else '그룹 없음')
    # 집게 카메라 (2026-10-21): 브래킷·카메라가 팔과 같은 Placement, 나사·너트 12, 원래 집게 윗면 M2.5x5 2개는 팔에서 빠짐
    fsg_ = doc.getObject('FS_GripperCam')
    gl_ = sorted(o.Label for o in fsg_.Group) if fsg_ else []
    gbr = doc.getObject('GripperCam_Bracket')
    arm_ch = {c.Label for c in arm.LinkedObject.Group}
    check('집게 카메라: 브래킷 = 팔 Placement, 나사 M2.5x8 4 + M2.5x14 4 + 너트 4, 원래 집게 윗면 나사 2개 없음',
          gbr is not None and gbr.Placement.isSame(arm.Placement, 1e-9) and len(gl_) == 12 and
          sum(1 for n in gl_ if n.startswith('M25x8_SHCS_GripCam')) == 4 and sum(1 for n in gl_ if n.startswith('M25x14_SHCS_GripCam')) == 4
          and sum(1 for n in gl_ if n.startswith('M25_Nut_GripCam')) == 4 and not ({'WBH_M2_5X007', 'WBH_M2_5X008'} & arm_ch),
          f'{len(gl_)}개, 팔 하위 부품 {len(arm_ch)}개')
    fwr = doc.getObject('FS_WristRoll')
    wl_ = sorted(o.Label for o in fwr.Group) if fwr else []
    rwb, rwm = doc.getObject('RW01_Roll_Bracket'), doc.getObject('Wrist_Roll_Motor')
    rmb = Part.getShape(rwm, '', needSubElement=False, transform=True).BoundBox if rwm else None
    check('손목 롤: RW-01 = 팔 Placement, 롤 모터 링크가 FR12_H104 와 RW-01 사이 (Y 271.6 ~ 312), 나사 M2x3 8 + M2.5x5 8 + M2.5x16 4, 집게 끝이 41 mm 앞 (Y 435.6)',
          rwb is not None and rwm is not None and rwb.Placement.isSame(arm.Placement, 1e-9) and rwm.TypeId == 'App::Link'
          and abs(rmb.YMin - 271.6) < 0.05 and abs(rmb.YMax - 312.0) < 0.05 and abs(rmb.XMax - 14.25) < 0.05
          and len(wl_) == 20 and sum(1 for n in wl_ if n.startswith('M2x3_SHCS_Roll')) == 8 and sum(1 for n in wl_ if n.startswith('M25x5_SHCS_Roll')) == 8
          and sum(1 for n in wl_ if n.startswith('M25x16_SHCS_Roll')) == 4 and abs(ab.YMax - 435.6) < 0.05 and len(rwb.Shape.Solids) == 1 and rwb.Shape.isValid(),
          f'나사 {len(wl_)}, 팔 {fbb(ab)}')
    gcb = gbr.Shape.BoundBox if gbr else None
    check('집게 카메라 브래킷 단일 유효 솔리드, 집게 위 (팔 홈 자세)', gbr is not None and len(gbr.Shape.Solids) == 1 and gbr.Shape.isValid()
          and gcb.ZMin > ab.ZMax - 110 and gcb.YMin > 250, fbb(gcb) if gcb else '없음')
    xb = doc.getObject('Profile_Cross').Shape.BoundBox
    check('가로 프로파일 200 x 20 x 20, 세로 프로파일 사이, 윗면 Z 450', abs(xb.XLength - 200) < 1e-6 and abs(xb.ZMax - 450) < 1e-6
          and abs(xb.Center.y + 120.75) < 1e-6, fbb(xb))
    mb = doc.getObject('Mounting_Brackets')
    fs = doc.getObject('Fasteners')
    L(f"  Mounting_Brackets 하위 {len(mb.Group)}개, Fasteners 하위 그룹 {len(fs.Group)}개 "
      f"(나사류 {sum(len(g.Group) for g in fs.Group)}개)")
    for n in ('Motor_L1', 'Motor_R1'):
        o = doc.getObject(n)
        d = o.Placement.Rotation.multVec(App.Vector(0, 0, 1))
        check(f'{n} 출력축 방향 (하판과 평행, 바깥)', abs(d.z) < 1e-9 and d.x * (1 if n.endswith('R1') else -1) > 0.999,
              f"{tuple(round(c, 4) for c in d)}")

    # 바퀴·OpenCR 실제 메쉬 (사용자 STL): 다시 열어도 삼각형 수 그대로, 검사용 솔리드와 같은 Placement
    wts = [f'{t}{k}' for t in 'LR' for k in ('1', '2', '3')]
    wm = {t: doc.getObject(f'Wheel_{t}_Mesh') for t in wts}
    ws = {t: doc.getObject(f'Wheel_{t}') for t in wts}
    wsc = [o.Name for o in doc.Objects if o.Name.startswith('M2x3_SHCS_Wheel_')]
    check('바퀴 6: 메쉬 (삼각형 21672) 와 검사용 솔리드가 같은 Placement, 솔리드 단일·유효, 바퀴 나사 M2x3 24',
          all(wm[t] is not None and ws[t] is not None and wm[t].Mesh.CountFacets == 21672 and
              wm[t].Placement.isSame(ws[t].Placement, 1e-9) and len(ws[t].Shape.Solids) == 1 and ws[t].Shape.isValid() for t in wts)
          and len(wsc) == 24, f'나사 {len(wsc)}')
    om = {n: doc.getObject(n + '_Mesh') for n in ('OpenCR_Bottom', 'OpenCR_Top')}
    check('OpenCR 2: 실제 메쉬 (삼각형 82842) 가 포락 형상과 같은 Placement',
          all(o is not None and o.Mesh.CountFacets == 82842 and o.Placement.isSame(doc.getObject(n).Placement, 1e-9) for n, o in om.items()))

    # RealSense 팀원 브래킷 (STL -> 솔리드) + D435 2: 받침판 35° 위, 렌즈 앞·뒤
    rsb = doc.getObject('RealSense_Bracket')
    rcs = {n_: doc.getObject(n_) for n_ in ('D435_Front', 'D435_Rear')}
    fw = {n_: o_.Placement.Rotation.multVec(App.Vector(0, 1, 0)) for n_, o_ in rcs.items()}
    tl_ = {n_: round(math.degrees(math.asin(-f_.z)), 4) for n_, f_ in fw.items()}
    check('RealSense 브래킷 단일 유효 솔리드 (팀원 STL 부피 50033.5) + D435 2 (광축 수평 아래 35°, 앞 +Y / 뒤 -Y)',
          len(rsb.Shape.Solids) == 1 and rsb.Shape.isValid() and abs(rsb.Shape.Volume - 50033.5) < 1.0 and
          all(abs(t_ - 35) < 0.01 for t_ in tl_.values()) and fw['D435_Front'].y > 0 and fw['D435_Rear'].y < 0, f'{rsb.Shape.Volume:.1f}, {tl_}')

    # LDS-03 x2 (윗판 아래 뒤집음) + 볼트 고정 브래킷 2 (단일 유효 솔리드) + 기존 윗판 나사 6 -> M3x18
    lds = {n_: doc.getObject(n_) for n_ in ('LDS03_Front', 'LDS03_Rear', 'LidarMount_F', 'LidarMount_R')}
    up_ = {n_: lds[n_].Placement.Rotation.multVec(App.Vector(0, 0, 1)).z for n_ in ('LDS03_Front', 'LDS03_Rear')}
    old12 = [o_.Name for o_ in doc.Objects if o_.Name.startswith('M3x12_SHCS_Top_') and o_.Name[15:] in ('FootL1_1', 'FootL1_2', 'FootR1_1', 'FootR1_2', 'LEnd', 'REnd')]
    check('LDS-03 2 (뒤집음, 장치 위 = 아래) + 브래킷 2 단일 유효 솔리드, 바꾼 윗판 나사 6 = M3x18 (M3x12 남지 않음)',
          all(v_ < -0.999 for v_ in up_.values()) and all(len(lds[n_].Shape.Solids) == 1 and lds[n_].Shape.isValid() for n_ in ('LidarMount_F', 'LidarMount_R'))
          and not old12, f'{up_}, 남은 M3x12 {old12}')

    L('\n[2] 파라메트릭 갱신 (스프레드시트 값 변경 -> 재계산)')
    sp = doc.getObject('Params')
    cP, cW = sp.getCellFromAlias('MotorPitch'), sp.getCellFromAlias('PlateW')
    p0, w0 = float(sp.get(cP)), float(sp.get(cW))
    mx0 = doc.getObject('Motor_R2').Placement.Base.x
    th0 = holes(plate.Shape, 3.4)
    mh0 = holes(plate.Shape, 2.9)
    m1y0 = doc.getObject('Motor_L1').Placement.Base.y
    a1y0 = doc.getObject('M25x8_SHCS_L1_1').Placement.Base.y
    ry0 = {n: doc.getObject(n).Placement.Base.y for n in BUTS}
    wy0 = (ws['L1'].Placement.Base.y, wm['L1'].Placement.Base.y, doc.getObject('M2x3_SHCS_Wheel_L1_45').Placement.Base.y)
    wx0 = (ws['R2'].Placement.Base.x, wm['R2'].Placement.Base.x)
    sp.set(cP, str(p0 - 10))
    doc.recompute()
    m1y = doc.getObject('Motor_L1').Placement.Base.y
    a1y = doc.getObject('M25x8_SHCS_L1_1').Placement.Base.y
    m3y = doc.getObject('Motor_L3').Placement.Base.y
    th1 = holes(plate.Shape, 3.4)
    moved = [h for h in th1 if h not in th0]
    mmoved = [h for h in holes(plate.Shape, 2.9) if h not in mh0]
    wt = [c for n in ('SideWall_L', 'SideWall_R') for c in holes(doc.getObject(n).Shape, 4.0)]
    tth = holes(doc.getObject('TopPlate').Shape, 3.4)
    check('MotorPitch 100->90: 앞 모터 Y 90', abs(m1y - (m1y0 - 10)) < 1e-9, f'{m1y0} -> {m1y}')
    check('MotorPitch 100->90: 뒤 모터 Y -90', abs(m3y + (p0 - 10)) < 1e-9, f'{m3y}')
    check('MotorPitch 100->90: 모터 고정 나사 함께 이동', abs(a1y - (a1y0 - 10)) < 1e-9, f'{a1y0} -> {a1y}')
    check('MotorPitch 100->90: 하판 모터 M2.5 구멍 16개 이동 (앞·뒤 모터)', len(mmoved) == 16, f'이동 {len(mmoved)}개')
    check('MotorPitch 100->90: 벽 고정 M3 구멍 14개 (버팀벽 발 12 + 벽 뒤 끝 2) 가 이동하고 벽 인서트 구멍과 일치',
          len(moved) == 14 and sorted(wt) == sorted(th1), f'이동 {len(moved)}개, 벽 인서트 구멍 {len(wt)}개')
    check('MotorPitch 100->90: 윗판 벽 고정 구멍 8개도 같은 위치로 이동', sorted(tth) == sorted(th1), f'윗판 {len(tth)}개')
    dy = {n: round(doc.getObject(n).Placement.Base.y - ry0[n], 6) for n in BUTS}
    exp = {'1': -5.0, '2': -5.0, '3': 5.0}       # 앞 끝 (P+1+L/2)/2, 앞-가운데 (P-32)/2, 가운데-뒤 -P/2
    check('MotorPitch 100->90: 버팀벽 6개가 모터 사이 빈 구간 가운데로 이동', all(abs(dy[n] - exp[n[-1]]) < 1e-9 for n in BUTS), str(dy))
    w1 = doc.getObject('SideWall_R').Shape
    check('MotorPitch 100->90: 버팀벽 이동 후에도 벽이 한 몸', len(w1.Solids) == 1 and w1.isValid())
    wy1 = (ws['L1'].Placement.Base.y, wm['L1'].Placement.Base.y, doc.getObject('M2x3_SHCS_Wheel_L1_45').Placement.Base.y)
    check('MotorPitch 100->90: 앞 바퀴 (솔리드·메쉬·나사) 함께 이동', all(abs(b_ - (a_ - 10)) < 1e-9 for a_, b_ in zip(wy0, wy1)), f'{wy0} -> {wy1}')
    bad = [o.Name for o in doc.Objects if 'Invalid' in o.State or 'Error' in o.State]
    check('변경 후 오류 없음', not bad, str(bad))
    sp.set(cW, str(w0 + 10))
    doc.recompute()
    b2 = plate.Shape.BoundBox
    mx = doc.getObject('Motor_R2').Placement.Base.x
    check('PlateW 250->260: 하판 X 260', abs(b2.XLength - 260) < 1e-6, fbb(b2))
    check('PlateW 250->260: 오른쪽 모터 X +5 이동', abs(mx - (mx0 + 5)) < 1e-6, f'{mx}')
    wx1 = (ws['R2'].Placement.Base.x, wm['R2'].Placement.Base.x)
    check('PlateW 250->260: 오른쪽 바퀴 (솔리드·메쉬) X +5 이동', all(abs(b_ - (a_ + 5)) < 1e-6 for a_, b_ in zip(wx0, wx1)), f'{wx0} -> {wx1}')
    sp.set(cP, str(p0)); sp.set(cW, str(w0))
    doc.recompute()
    cR = sp.getCellFromAlias('RsBracketX')
    r0 = float(sp.get(cR))
    rs_n = ('RealSense_Bracket', 'D435_Front', 'D435_Rear', 'UNC14x38_SHCS_D435_Front', 'M3x10_BHCS_RealSense', 'Zone_D435_Rear_FOV')
    rx0 = [doc.getObject(n_).Placement.Base.x for n_ in rs_n]
    sp.set(cR, str(r0 + 10))
    doc.recompute()
    rx1 = [doc.getObject(n_).Placement.Base.x for n_ in rs_n]
    check('RsBracketX +10: RealSense 브래킷·D435·나사·시야 함께 X +10', all(abs(b_ - a_ - 10) < 1e-9 for a_, b_ in zip(rx0, rx1)), f'{rx0} -> {rx1}')
    sp.set(cR, str(r0))
    doc.recompute()
    cX = sp.getCellFromAlias('ProfileX')
    x0 = float(sp.get(cX))
    m5_0 = holes(plate.Shape, 5.5, 9.0)
    sp.set(cX, str(x0 - 2))
    doc.recompute()
    m5_1 = holes(plate.Shape, 5.5, 9.0)
    pr = doc.getObject('Profile_R').Placement.Base
    cr = doc.getObject('Profile_Collar_R').Placement.Base
    s3r = doc.getObject('M5x20_SHCS_Profile_R').Placement.Base    # 원통 BoundBox 는 OCC 공차만큼 커서 Placement 로 비교
    check('ProfileX 110->108: 프로파일·칼라·M5 나사·하판 M5 구멍 함께 이동',
          abs(pr.x - 108) < 1e-9 and abs(cr.x - 108) < 1e-9 and abs(s3r.x - 108) < 1e-9 and
          m5_1 == sorted([(-108.0, -120.75), (108.0, -120.75)]), f'M5 구멍 {m5_0} -> {m5_1}')
    sp.set(cX, str(x0))
    doc.recompute()
    cS = sp.getCellFromAlias('SplitY')
    s0 = float(sp.get(cS))
    f0 = doc.getObject('BasePlate_Front').Shape.BoundBox.YMin
    r0 = doc.getObject('BasePlate_Rear').Shape.BoundBox.YMax
    sp.set(cS, str(s0 + 1.5))
    doc.recompute()
    pf_, pr_ = doc.getObject('BasePlate_Front').Shape, doc.getObject('BasePlate_Rear').Shape
    check('SplitY 12.5->14: 하판 이음선 이동, 두 조각 모두 단일 솔리드',
          abs(pf_.BoundBox.YMin - (f0 + 1.5)) < 1e-6 and abs(pr_.BoundBox.YMax - (r0 + 1.5)) < 1e-6 and
          len(pf_.Solids) == 1 and len(pr_.Solids) == 1, f'앞 YMin {f0:.2f} -> {pf_.BoundBox.YMin:.2f}, 뒤 YMax {r0:.2f} -> {pr_.BoundBox.YMax:.2f}')
    sp.set(cS, str(s0))
    doc.recompute()
    cA = sp.getCellFromAlias('ArmY')
    a0 = float(sp.get(cA))
    cy0 = doc.getObject('GripperCam_UC684').Placement.Base.y
    ry0 = doc.getObject('Wrist_Roll_Motor').Placement.Base.y
    tbody = doc.getObject('TopPlate')
    sl0 = [h for h in holes(tbody.Shape, 10.0) if abs(h[0]) < 40]      # RM-X52 장공만 (컵 사이 윗판 장공 X ±70 제외)
    sp.set(cA, str(a0 - 5))
    doc.recompute()
    sl1 = [h for h in holes(tbody.Shape, 10.0) if abs(h[0]) < 40]
    ay = doc.getObject('Arm_RMX52').Placement.Base.y
    hy = doc.getObject('Arm_Holder').Placement.Base.y
    sy = [doc.getObject(f'M25x6_SHCS_Arm{t}').Placement.Base.y for t in ('L_1', 'R_4', 'B_1')]
    gy = [doc.getObject(n).Placement.Base.y for n in ('GripperCam_Bracket', 'M25x8_SHCS_GripCam_Top_1', 'M25_Nut_GripCam_1',
                                                       'RW01_Roll_Bracket', 'M2x3_SHCS_Roll_Horn_1')]
    ry_ = doc.getObject('Wrist_Roll_Motor').Placement.Base.y
    cy_ = doc.getObject('GripperCam_UC684').Placement.Base.y
    tf1 = doc.getObject('TopPlate_Front').Shape
    check('ArmY 100->95: 팔·홀더·나사·윗판 케이블 장공·집게 카메라·손목 롤 함께 이동, 윗판 앞 조각 단일 솔리드',
          abs(ay - (a0 - 5)) < 1e-9 and abs(hy - (a0 - 5)) < 1e-9 and all(abs(v - (a0 - 5)) < 1e-9 for v in sy) and
          all(abs(v - (a0 - 5)) < 1e-9 for v in gy) and abs(cy_ - cy0 + 5) < 1e-9 and abs(ry_ - ry0 + 5) < 1e-9 and
          len(sl0) == 4 and sorted((x, round(y - 5, 3)) for x, y in sl0) == sl1 and len(tf1.Solids) == 1,
          f'팔 Y {ay}, 장공 {sl0} -> {sl1}')
    sp.set(cA, str(a0))
    doc.recompute()
    b3 = plate.Shape.BoundBox
    check('원래 값 복원', abs(b3.XLength - 250) < 1e-6 and holes(plate.Shape, 3.4) == th0 and holes(plate.Shape, 2.9) == mh0
          and holes(plate.Shape, 5.5, 9.0) == m5_0)
    App.closeDocument(doc.Name)    # 저장하지 않음

    L(f"\n[3] STEP 재가져오기: {ST} ({os.path.getsize(ST)} bytes) -> build_report.json 의 모델 값과 비교")
    import json
    import ImportGui
    rep = json.load(open(os.path.join(HERE, 'build_report.json'), encoding='utf-8'))['step_export']
    App.ParamGet('User parameter:BaseApp/Preferences/Mod/Import/hSTEP').SetBool('ReadShowDialogImport', False)
    pi = App.ParamGet('User parameter:BaseApp/Preferences/Mod/Import')
    pi.SetInt('ImportMode', 0)
    pi.SetBool('UseLinkGroup', False)
    d2 = App.newDocument('StepReimport')
    t = time.time()
    ImportGui.insert(ST, d2.Name)
    L(f"  ImportGui.insert {time.time() - t:.1f}s, 객체 {len(d2.Objects)}개")
    roots = [o for o in d2.Objects if o.TypeId in ('App::Part', 'Part::Feature') and not o.InList]
    # 여러 객체를 내보내면 STEP 최상위에 파일 이름의 조립품 하나가 생기고 그 아래에 부품이 들어간다
    cand = roots[0].Group if len(roots) == 1 and roots[0].TypeId == 'App::Part' else roots
    L(f"  STEP 최상위 {[r.Label for r in roots]} -> 하위 부품 {len(cand)}개")
    tops = {o.Label: o for o in cand if o.TypeId in ('App::Part', 'Part::Feature')}

    def gsh(o):
        sh = Part.getShape(o, '', needSubElement=False, transform=False).copy()
        sh.Placement = o.getGlobalPlacement()
        return sh

    per = rep['per_object']
    missing = [k for k in per if k not in tops]
    check('최상위 부품 이름 모두 존재 (BasePlate, Motor_L1.., Jetson_Top, 나사류 등)', not missing and len(tops) == len(per),
          f"STEP 최상위 {len(tops)}개 / 모델 {len(per)}개, 누락 {missing[:8]}")
    diffs = []
    allsh = []
    for k, m in per.items():
        if k not in tops:
            continue
        sh = gsh(tops[k])
        allsh.append(sh)
        n, v = len(sh.Solids), sum(abs(x.Volume) for x in sh.Solids)
        if n != m['solids'] or abs(v - m['volume']) > max(1e-4 * m['volume'], 1e-3):
            diffs.append((k, m['solids'], n, m['volume'], round(v, 4)))
    check('부품별 솔리드 수·부피 일치 (상대 오차 1e-4)', not diffs, str(diffs[:5]))
    for d_ in diffs:
        L(f"    차이: {d_[0]} 솔리드 {d_[1]}->{d_[2]}, 부피 {d_[3]}->{d_[4]} ({(d_[4] - d_[3]) / d_[3] * 100:.3f}%)")
    allc = Part.makeCompound(allsh)
    bb = allc.BoundBox
    mbb = rep['bbox_model']
    bbdiff = max(abs(a - b) for a, b in zip(mbb, [bb.XMin, bb.XMax, bb.YMin, bb.YMax, bb.ZMin, bb.ZMax]))
    check('전체 솔리드 수 일치', len(allc.Solids) == rep['solids_model'], f"{len(allc.Solids)} / {rep['solids_model']}")
    check('전체 bbox 일치 (0.01 mm)', bbdiff < 0.01, f"차이 {bbdiff:.5f}, {fbb(bb)}")
    m1 = tops.get('Motor_L1')
    if m1 is not None:
        mb = gsh(m1).BoundBox
        check('STEP 안 Motor_L1 위치 = 모델', max(abs(a - b) for a, b in zip(per['Motor_L1']['bbox'],
              [mb.XMin, mb.XMax, mb.YMin, mb.YMax, mb.ZMin, mb.ZMax])) < 0.01, fbb(mb))
    App.closeDocument(d2.Name)
    L(f"\n종합: {sum(ok for _, ok in RESULT)}/{len(RESULT)} 통과")


try:
    main()
except Exception:
    L(traceback.format_exc())
finally:
    logf.close()
    os._exit(0)
