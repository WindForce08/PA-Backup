#!/usr/bin/env python3
"""Team_3D_parts/*.stl (팀원 출력 부품 모음) -> Bambu Studio 프로젝트 3MF 하나

../Team_3D_parts 의 STL 을 모두 읽어 ../Team_3D_parts/Team_3D_parts_all.3mf (판 여러 개) 를 만든다.
  - 수량: 파일 이름 끝 _<n>EA 만큼 인스턴스 (없으면 1개). Bambu Studio 에서 객체 하나에 인스턴스 n개로 보인다
  - 자세: 이미 베드에 평평하게 놓인 파일은 그대로 두고 Z 0 으로 내린다. 조립 좌표로 내보낸 파일(공중에 뜨거나 바닥 접촉이 거의 없음)은
          DOWN 표의 면을 아래로 돌린다 (축 방향 6면 중 베드 접촉 면적이 가장 큰 면, 팀원 3MF 가 있으면 그 자세)
  - 판: 묶음(GROUPS) 별로 MaxRects 배치 (90° 회전 허용). 판보다 긴 부품(레일 279)은 45° 대각선으로 놓는다
  - 출력 설정: print_profile_A1_028_PLA_Basic.json
    (사용자가 Bambu Studio 에서 고친 6WD_Chassis/3MF/TeamRobot_6WD_all_plates.3mf 의 project_settings:
     Bambu Lab A1 0.4, 0.28mm Extra Draft, Bambu PLA Basic, 외벽 5, 채움 40%, 서포트 끔). SUPPORT 의 부품만 객체별 서포트

사용: python3 -I make_team_parts_3mf.py            3MF 만들기 (표준 라이브러리만 사용)
      python3 -I make_team_parts_3mf.py --check    + Bambu Studio CLI 로 모든 판 슬라이스 -> team_parts_slice_report.txt
                                                    (AppImage 경로는 환경 변수 BAMBU, 없으면 ~/Application/BambuStudio*.AppImage)
"""
import glob, json, math, os, re, struct, subprocess, sys, tempfile, time, uuid, zipfile

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(os.path.dirname(HERE), 'Team_3D_parts')
OUT = os.path.join(SRC, 'Team_3D_parts_all.3mf')
REPORT = os.path.join(HERE, 'team_parts_slice_report.txt')
PROFILE = os.path.join(HERE, 'print_profile_A1_028_PLA_Basic.json')
APP = 'BambuStudio-02.08.02.61'          # 이 PC 에 설치된 버전
BED = 256.0
MARGIN = 3.0                             # 판 가장자리 여유 (폭 250 인 하판·윗판이 들어가야 함)
GAP = 8.0                                # 부품 사이 간격
SUPPORT_PAD = 6.0                        # 서포트를 켠 부품은 둘레에 더 띄움 (트리 서포트가 옆 부품과 부딪쳐 G-code 충돌)
PLATE_STRIDE = BED * 1.2                 # Bambu 판 배치 (판 크기 x (1 + 1/5))

# 아래로 둘 면. 표에 없는 파일은 그대로 (-Z) 두고 Z 0 으로만 내린다
DOWN = {
    '1. (LCY) cameraBracket': '+X',          # 팀원 3MF (Assembly/RealSense_braket.3mf) 와 같은 자세: 높이 60, 서포트
    '2.(LHJ)RW-01_roll_cup_bracket': '+X',   # 원점 가운데 좌표 -> 접촉 1455 mm2
    'cap_back_3EA': '-X', 'cap_front_3EA': '+X', 'latch_slider_3EA': '+X',      # 조립 좌표 (Z 50 ~ 87 에 떠 있음)
    'u_carrier_3EA': '-X', 'u_pad_TPU_3EA': '-X', 'u_plug_top_3EA': '-X',
    'pawl_post_back_3EA': '-X', 'pawl_tail_front_3EA': '-X',                # 3 x 7.2 기둥을 눕힘 (서 있으면 접촉 7 mm2)
    'dock_3EA': '-X',                                                       # 244 높이로 서 있음 (접촉 172) -> 눕혀 높이 51 (872)
    'rail_hi_1EA': '-X', 'rail_lo_1EA': '-X',                               # 넓은 옆면 7619 mm2, 길이 279 라 45° 배치
    'motor_sled_A_2EA': '+X', 'motor_sled_B_2EA': '+X',                     # 바닥 접촉 11 mm2 -> 옆면 1630
    'wheel_pulley_5EA': '+Z',                                               # 바닥 접촉 25 mm2 -> 뒤집어 217
}
# 면 -> 그 면이 아래(-Z)를 보게 하는 회전 (모두 det +1, 거울상 없음)
ROT = {'-Z': lambda x, y, z: (x, y, z), '+Z': lambda x, y, z: (x, -y, -z),
       '-X': lambda x, y, z: (-z, y, x), '+X': lambda x, y, z: (z, y, -x),
       '-Y': lambda x, y, z: (x, -z, y), '+Y': lambda x, y, z: (x, z, -y)}
# 객체별 서포트 켬. 앞의 둘은 6WD make_print_3mf.py 와 같음. 나머지는 서포트 없이 슬라이스하면 Bambu 가 떠 있는 부분을 경고하는 부품
# (2026-10-22 면 6개씩 시험: bearing_block 은 옆(±X)으로 눕히면 경고가 없지만 팀원이 놓은 자세를 유지, 나머지는 어느 면이든 경고)
SUPPORT = ('Jetson_Clamp', 'GripperCam_Bracket', 'cameraBracket',
           'bearing_block', 'body_lower', 'dock', 'foot', 'guard_A', 'guard_B', 'housing', 'puck_pallet')

# 묶음: 판은 묶음끼리만 섞는다
GROUPS = [('HSJ', 'HSJ 6WD 차체'),
          ('HSJ_V2', 'HSJ TopPlate_Rear_V2 (퍽 컵 없는 10-19 판)'),
          ('TEAM', 'LCY·LHJ·OCB 브래킷'),
          ('PUCK', '퍽 장치'),
          ('B', '퍽 장치 _B_'), ('G', '퍽 장치 _G_'), ('R', '퍽 장치 _R_'),
          ('TPU', 'TPU 패드 (필라멘트를 TPU 로 바꿔서)')]


def supported(name):
    return any(s in name for s in SUPPORT)


def group_of(stem, stems):
    if 'TPU' in stem:
        return 'TPU'
    m = re.search(r'_([BGR])_\d+EA$', stem)        # _B_ / _G_ / _R_ 세 개가 다 있을 때만 색 구분 (guard_B 같은 A/B 변형은 제외)
    if m and all(re.sub(r'_[BGR]_(\d+EA)$', rf'_{c}_\1', stem) in stems for c in 'BGR'):
        return m.group(1)
    if stem.endswith('TopPlate_Rear_V2'):
        return 'HSJ_V2'
    m = re.match(r'\d+\.\s*\((\w+)\)', stem)
    if m:
        return 'HSJ' if m.group(1) == 'HSJ' else 'TEAM'
    return 'PUCK'


def qty_of(stem):
    m = re.search(r'_(\d+)EA$', stem)
    return int(m.group(1)) if m else 1


def read_stl(path):
    """이진 / ASCII STL -> (꼭짓점 목록, 삼각형 목록). 같은 좌표의 꼭짓점은 하나로 합친다"""
    d = open(path, 'rb').read()
    n = struct.unpack('<I', d[80:84])[0] if len(d) >= 84 else -1
    if len(d) == 84 + 50 * n:
        keys = [d[84 + 50 * i + 12 + 12 * k:84 + 50 * i + 24 + 12 * k] for i in range(n) for k in range(3)]
        conv = lambda key: struct.unpack('<3f', key)
    else:
        keys = re.findall(r'vertex\s+(\S+)\s+(\S+)\s+(\S+)', d.decode('latin-1'))
        conv = lambda key: tuple(float(c) for c in key)
        assert keys and len(keys) % 3 == 0, f'{path}: STL 을 읽지 못함'
    idx, verts, tris = {}, [], []
    for i in range(0, len(keys), 3):
        t = []
        for key in keys[i:i + 3]:
            if key not in idx:
                idx[key] = len(verts)
                verts.append(conv(key))
            t.append(idx[key])
        if len(set(t)) == 3:
            tris.append(t)
    return verts, tris


def open_edges(tris):
    """짝이 맞지 않는 모서리 수 (0 이면 닫힌 메쉬)"""
    e = {}
    for a, b, c in tris:
        for p, q in ((a, b), (b, c), (c, a)):
            e[(p, q)] = e.get((p, q), 0) + 1
    return sum(1 for (p, q), m in e.items() if m != 1 or e.get((q, p), 0) != 1)


def contact_area(verts, tris, z0):
    a = 0.0
    for t in tris:
        p = [verts[i] for i in t]
        if all(abs(v[2] - z0) < 0.05 for v in p):
            a += abs((p[1][0] - p[0][0]) * (p[2][1] - p[0][1]) - (p[1][1] - p[0][1]) * (p[2][0] - p[0][0])) / 2
    return a


class Bin:
    """MaxRects (best short side fit). 크기는 간격 GAP 을 더한 값"""
    def __init__(self, w, h):
        self.free = [(0.0, 0.0, w, h)]

    def find(self, w, h):
        best = None
        for fx, fy, fw, fh in self.free:
            for rw, rh, rot in ((w, h, 0), (h, w, 1)):
                if rw <= fw + 1e-6 and rh <= fh + 1e-6:
                    key = (min(fw - rw, fh - rh), max(fw - rw, fh - rh), fy, fx)
                    if best is None or key < best[0]:
                        best = (key, fx, fy, rw, rh, rot)
        return best

    def place(self, x, y, w, h):
        new = set()
        for f in self.free:
            fx, fy, fw, fh = f
            if x >= fx + fw or x + w <= fx or y >= fy + fh or y + h <= fy:
                new.add(f)
                continue
            if x > fx:
                new.add((fx, fy, x - fx, fh))
            if x + w < fx + fw:
                new.add((x + w, fy, fx + fw - x - w, fh))
            if y > fy:
                new.add((fx, fy, fw, y - fy))
            if y + h < fy + fh:
                new.add((fx, y + h, fw, fy + fh - y - h))
        inside = lambda a, b: a != b and b[0] <= a[0] and b[1] <= a[1] and a[0] + a[2] <= b[0] + b[2] and a[1] + a[3] <= b[1] + b[3]
        self.free = [a for a in new if not any(inside(a, b) for b in new)]


# 배치 순서 후보: 판 수가 가장 적은 것을 쓴다 (같으면 앞의 것)
ORDERS = [lambda it: (-it[2] * it[3], it[0], it[1]),                  # 넓이
          lambda it: (-max(it[2], it[3]), -min(it[2], it[3]), it[0], it[1]),   # 긴 변
          lambda it: (-(it[2] + it[3]), it[0], it[1]),                # 둘레
          lambda it: (-min(it[2], it[3]), -max(it[2], it[3]), it[0], it[1])]   # 짧은 변


def pack(items):
    """items: [(이름, 인스턴스 번호, 폭, 깊이)] -> 판 목록 [[(이름, 번호, 중심 x, 중심 y, 회전°)]]"""
    U = BED - 2 * MARGIN
    flat = [it for it in items if min(it[2], it[3]) <= U and max(it[2], it[3]) <= U]
    diag = [it for it in items if it not in flat]
    plates = min((pack_flat(sorted(flat, key=o), U) for o in ORDERS), key=len) if flat else []
    out = [[tuple(p[:5]) for p in pl] for pl in plates]
    # 판보다 긴 부품: 45° 로 돌린 띠를 나란히. 띠 묶음(길이 L, 두께 T)의 외접 사각형 (L + T) / sqrt2 가 U 안
    while diag:
        L = max(max(it[2], it[3]) for it in diag)
        pl, T = [], 0.0
        for it in list(diag):
            t = min(it[2], it[3])
            if (L + T + t) / math.sqrt(2) <= U:
                pl.append((it, T + t / 2))
                T += t + GAP
                diag.remove(it)
        assert pl, f'{diag[0][0]}: 45° 로도 판에 들어가지 않음'
        T -= GAP
        n = (-math.sqrt(0.5), math.sqrt(0.5))          # 띠에 수직인 방향
        out.append([(it[0], it[1], BED / 2 + n[0] * (s - T / 2), BED / 2 + n[1] * (s - T / 2), 45 if it[2] >= it[3] else -45)
                    for it, s in pl])
    return out


def pack_flat(items, U):
    """MaxRects 로 판을 차례로 채움 (앞 판부터 들어가는 곳에) -> [[이름, 번호, x, y, 회전, 폭, 깊이]]. 판마다 덩어리를 가운데로"""
    plates, bins = [], []
    for name, k, w, d in items:
        for b, pl in zip(bins, plates):
            f = b.find(w + GAP, d + GAP)
            if f:
                break
        else:
            b, pl = Bin(U + GAP, U + GAP), []
            bins.append(b)
            plates.append(pl)
            f = b.find(w + GAP, d + GAP)
            assert f, f'{name}: 판에 들어가지 않음'
        _, x, y, rw, rh, rot = f
        b.place(x, y, rw, rh)
        pl.append([name, k, MARGIN + x + (rw - GAP) / 2, MARGIN + y + (rh - GAP) / 2, 90 * rot, rw - GAP, rh - GAP])
    for pl in plates:                       # 판마다 부품 덩어리를 판 가운데로
        lo = [min(p[2 + j] - p[5 + j] / 2 for p in pl) for j in range(2)]
        hi = [max(p[2 + j] + p[5 + j] / 2 for p in pl) for j in range(2)]
        for p in pl:
            for j in range(2):
                p[2 + j] += BED / 2 - (lo[j] + hi[j]) / 2
    return plates


def cols_for(count):
    """Bambu 판 배치 열 수 (PartPlateList::compute_colum_count)"""
    v = count ** 0.5
    r = round(v)
    return r + 1 if v > r else r


def xform(rot_deg, tx, ty, tz):
    """3MF 변환 (행 벡터 x 행렬): Z축 회전 + 이동"""
    c, s = math.cos(math.radians(rot_deg)), math.sin(math.radians(rot_deg))
    f = lambda v: f'{0.0 if abs(v) < 1e-12 else v:.9g}'
    return ' '.join(f(v) for v in (c, s, 0, -s, c, 0, 0, 0, 1, tx, ty, tz))


def write_3mf(path, plates, parts, profile):
    """plates: [(판 이름, [(부품, 인스턴스, x, y, 회전)])]. Bambu Studio 구조 (3dmodel + Objects/object_N.model + Metadata)"""
    today = time.strftime('%Y-%m-%d')
    cols = cols_for(len(plates))
    files, res, rels, objs = {}, [], [], []
    ids = {}
    for i, (name, p) in enumerate(sorted(parts.items())):
        mesh_id, obj_id = 2 * i + 1, 2 * i + 2
        ids[name] = obj_id
        vx = ''.join(f'     <vertex x="{v[0]:.6g}" y="{v[1]:.6g}" z="{v[2]:.6g}"/>\n' for v in p['verts'])
        tx = ''.join(f'     <triangle v1="{a}" v2="{b}" v3="{d}"/>\n' for a, b, d in p['tris'])
        sub = f'3D/Objects/object_{mesh_id}.model'
        files[sub] = (f'<?xml version="1.0" encoding="UTF-8"?>\n<model unit="millimeter" xml:lang="en-US" '
                      f'xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02" xmlns:BambuStudio="http://schemas.bambulab.com/package/2021" '
                      f'xmlns:p="http://schemas.microsoft.com/3dmanufacturing/production/2015/06" requiredextensions="p">\n'
                      f' <metadata name="BambuStudio:3mfVersion">1</metadata>\n <resources>\n'
                      f'  <object id="{mesh_id}" p:UUID="{uuid.uuid4()}" type="model">\n   <mesh>\n    <vertices>\n{vx}    </vertices>\n'
                      f'    <triangles>\n{tx}    </triangles>\n   </mesh>\n  </object>\n </resources>\n <build/>\n</model>\n')
        rels.append(f' <Relationship Target="/{sub}" Id="rel-{mesh_id}" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/>')
        res.append(f'  <object id="{obj_id}" p:UUID="{uuid.uuid4()}" type="model">\n   <components>\n'
                   f'    <component p:path="/{sub}" objectid="{mesh_id}" p:UUID="{uuid.uuid4()}" transform="1 0 0 0 1 0 0 0 1 0 0 0"/>\n'
                   f'   </components>\n  </object>')
        xml = name.replace('&', '&amp;').replace('"', '&quot;').replace('<', '&lt;')
        extra = '    <metadata key="enable_support" value="1"/>\n' if supported(name) else ''
        objs.append(f'  <object id="{obj_id}">\n    <metadata key="name" value="{xml}"/>\n    <metadata key="extruder" value="1"/>\n{extra}'
                    f'    <metadata face_count="{len(p["tris"])}"/>\n'
                    f'    <part id="1" subtype="normal_part">\n      <metadata key="name" value="{xml}"/>\n'
                    f'      <metadata key="matrix" value="1 0 0 0 0 1 0 0 0 0 1 0 0 0 0 1"/>\n'
                    f'      <mesh_stat face_count="{len(p["tris"])}" edges_fixed="0" degenerate_facets="0" facets_removed="0" facets_reversed="0" backwards_edges="0"/>\n'
                    f'    </part>\n  </object>')
    # 인스턴스: 3dmodel 의 build item 순서가 객체별 instance_id 순서
    tr = {}
    for pi, (_, insts) in enumerate(plates):
        ox, oy = (pi % cols) * PLATE_STRIDE, -(pi // cols) * PLATE_STRIDE
        for name, k, x, y, rot in insts:
            tr[(name, k)] = (pi, xform(rot, ox + x, oy + y, parts[name]['h'] / 2))
    build, asm, plate_inst = [], [], [[] for _ in plates]
    for name in sorted(parts):
        for k in range(parts[name]['qty']):
            pi, t = tr[(name, k)]
            oid = ids[name]
            build.append(f'  <item objectid="{oid}" p:UUID="{uuid.uuid4()}" transform="{t}" printable="1"/>')
            asm.append(f'   <assemble_item object_id="{oid}" instance_id="{k}" transform="{t}" offset="0 0 0" />')
            plate_inst[pi].append(f'    <model_instance>\n      <metadata key="object_id" value="{oid}"/>\n      <metadata key="instance_id" value="{k}"/>\n'
                                  f'      <metadata key="identify_id" value="{oid * 100 + k}"/>\n    </model_instance>')
    plate_xml = [f'  <plate>\n    <metadata key="plater_id" value="{pi + 1}"/>\n    <metadata key="plater_name" value="{pname}"/>\n'
                 f'    <metadata key="locked" value="false"/>\n    <metadata key="filament_map_mode" value="Auto For Flush"/>\n'
                 f'    <metadata key="filament_maps" value="1"/>\n    <metadata key="filament_volume_maps" value="0"/>\n' + '\n'.join(plate_inst[pi]) + '\n  </plate>'
                 for pi, (pname, _) in enumerate(plates)]
    ns = ('xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02" xmlns:BambuStudio="http://schemas.bambulab.com/package/2021" '
          'xmlns:p="http://schemas.microsoft.com/3dmanufacturing/production/2015/06" requiredextensions="p"')
    meta = ''.join(f' <metadata name="{k}">{v}</metadata>\n' for k, v in
                   [('Application', APP), ('BambuStudio:3mfVersion', '1'), ('CreationDate', today), ('ModificationDate', today),
                    ('Title', 'Team_3D_parts 전체'), ('Designer', ''), ('Description', 'Team_3D_parts STL 전체 (TeamRobot/make_team_parts_3mf.py)')])
    files['3D/3dmodel.model'] = (f'<?xml version="1.0" encoding="UTF-8"?>\n<model unit="millimeter" xml:lang="en-US" {ns}>\n{meta}'
                                 f' <resources>\n' + '\n'.join(res) + f'\n </resources>\n <build p:UUID="{uuid.uuid4()}">\n' + '\n'.join(build) +
                                 '\n </build>\n</model>\n')
    files['3D/_rels/3dmodel.model.rels'] = ('<?xml version="1.0" encoding="UTF-8"?>\n<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">\n'
                                            + '\n'.join(rels) + '\n</Relationships>\n')
    files['_rels/.rels'] = ('<?xml version="1.0" encoding="UTF-8"?>\n<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">\n'
                            ' <Relationship Target="/3D/3dmodel.model" Id="rel-1" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/>\n</Relationships>\n')
    files['[Content_Types].xml'] = ('<?xml version="1.0" encoding="UTF-8"?>\n<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">\n'
                                    ' <Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>\n'
                                    ' <Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/>\n'
                                    ' <Default Extension="png" ContentType="image/png"/>\n <Default Extension="gcode" ContentType="text/x.gcode"/>\n</Types>\n')
    files['Metadata/model_settings.config'] = ('<?xml version="1.0" encoding="UTF-8"?>\n<config>\n' + '\n'.join(objs) + '\n' + '\n'.join(plate_xml) +
                                               '\n  <assemble>\n' + '\n'.join(asm) + '\n  </assemble>\n</config>\n')
    files['Metadata/project_settings.config'] = profile
    files['Metadata/slice_info.config'] = ('<?xml version="1.0" encoding="UTF-8"?>\n<config>\n  <header>\n'
                                           '    <header_item key="X-BBL-Client-Type" value="slicer"/>\n'
                                           f'    <header_item key="X-BBL-Client-Version" value="{APP.split("-")[1]}"/>\n  </header>\n</config>\n')
    files['Metadata/filament_sequence.json'] = json.dumps({f'plate_{i + 1}': {'nozzle_sequence': [], 'optimal_assignment': [], 'sequence': []}
                                                           for i in range(len(plates))})
    tmp = path + '.tmp'
    with zipfile.ZipFile(tmp, 'w', zipfile.ZIP_DEFLATED) as z:
        for k in ['[Content_Types].xml', '_rels/.rels', '3D/3dmodel.model', '3D/_rels/3dmodel.model.rels'] + \
                 sorted(k for k in files if k.startswith('3D/Objects/')) + sorted(k for k in files if k.startswith('Metadata/')):
            z.writestr(k, files[k])
    os.replace(tmp, path)


def check_layout(plates, parts):
    """모든 인스턴스의 실제 꼭짓점이 판 안에 있고, 같은 판의 부품끼리 겹치지 않는지 (45° 판은 띠 방향 좌표로)"""
    for pname, insts in plates:
        boxes = []
        for name, k, x, y, rot in insts:
            c, s = math.cos(math.radians(rot)), math.sin(math.radians(rot))
            xs = [x + v[0] * c - v[1] * s for v in parts[name]['verts']]
            ys = [y + v[0] * s + v[1] * c for v in parts[name]['verts']]
            assert min(xs) >= MARGIN - 0.01 and max(xs) <= BED - MARGIN + 0.01 and min(ys) >= MARGIN - 0.01 and max(ys) <= BED - MARGIN + 0.01, \
                f'{pname}: {name} #{k} 판 밖 ({min(xs):.1f}..{max(xs):.1f}, {min(ys):.1f}..{max(ys):.1f})'
            a = math.radians(rot % 90 if rot % 90 else 0)          # 45° 판은 띠 방향 좌표계에서 비교
            ca, sa = math.cos(a), math.sin(a)
            u = [px * ca + py * sa for px, py in zip(xs, ys)]
            w = [-px * sa + py * ca for px, py in zip(xs, ys)]
            boxes.append((f'{name} #{k}', min(u), max(u), min(w), max(w), SUPPORT_PAD if supported(name) else 0))
        for i in range(len(boxes)):
            for j in range(i):
                A, B = boxes[i], boxes[j]
                sep = max(B[1] - A[2], A[1] - B[2], B[3] - A[4], A[3] - B[4])
                assert sep >= GAP + max(A[5], B[5]) - 0.01, f'{pname}: {A[0]} 와 {B[0]} 간격 {sep:.1f} mm'


def check(path):
    """Bambu Studio CLI 로 모든 판을 슬라이스 -> 판마다 시간·무게, 경고"""
    app = os.environ.get('BAMBU') or (sorted(glob.glob(os.path.expanduser('~/Application/BambuStudio*.AppImage'))) or [None])[-1]
    assert app and os.path.exists(app), 'Bambu Studio AppImage 를 찾지 못함 (환경 변수 BAMBU)'
    with tempfile.TemporaryDirectory() as td:
        r = subprocess.run([app, '--slice', '0', '--outputdir', td, path], capture_output=True, text=True, timeout=3600)
        rj = os.path.join(td, 'result.json')
        res = json.load(open(rj)) if os.path.exists(rj) else {}
    code = res.get('return_code', r.returncode)
    lines = [f'Bambu Studio CLI 슬라이스 검사 ({os.path.basename(app)}, {time.strftime("%Y-%m-%d %H:%M:%S")})',
             f'파일: {path}', '설정: print_profile_A1_028_PLA_Basic.json (A1 0.4, 0.28mm Extra Draft, PLA Basic, 외벽 5, 채움 40%)',
             f'결과: {res.get("error_string", "result.json 없음")} (코드 {code})', '']
    tt = tg = warn = 0
    for pl in res.get('sliced_plates', []):
        g = sum(f['total_used_g'] for f in pl.get('filaments', []))
        t = pl.get('total_predication', 0)
        tt, tg, warn = tt + t, tg + g, warn + bool(pl.get('warning_message'))
        lines.append(f'판 {pl["id"]:2d}: {int(t // 3600)}h {int(t % 3600 // 60):02d}m, {g:6.1f} g, 객체 {len(pl.get("objects", []))}개'
                     + (f'  경고: {pl["warning_message"]}' if pl.get('warning_message') else ''))
    lines += ['', f'합계: 판 {len(res.get("sliced_plates", []))}개, {tt / 3600:.1f} 시간, 필라멘트 {tg:.0f} g, 경고 {warn}건']
    open(REPORT, 'w', encoding='utf-8').write('\n'.join(lines) + '\n')
    print('\n'.join(lines))
    return code == 0 and warn == 0


def main():
    profile = open(PROFILE, 'rb').read()
    cfg = json.loads(profile)
    assert [float(v) for v in cfg['printable_area'][2].split('x')] == [BED, BED], '설정의 베드 크기가 256 x 256 이 아님'
    stems = sorted(os.path.splitext(f)[0] for f in os.listdir(SRC) if f.lower().endswith('.stl'))
    unknown = sorted(set(DOWN) - set(stems))
    assert not unknown, f'DOWN 표의 파일이 없음: {unknown}'
    parts, rows = {}, []
    for stem in stems:
        v, t = read_stl(os.path.join(SRC, stem + '.stl'))
        z0 = min(p[2] for p in v)
        face = DOWN.get(stem, '-Z')
        v = [ROT[face](*p) for p in v]
        lo = [min(p[k] for p in v) for k in range(3)]
        hi = [max(p[k] for p in v) for k in range(3)]
        c = [(lo[k] + hi[k]) / 2 for k in range(3)]
        v = [(p[0] - c[0], p[1] - c[1], p[2] - c[2]) for p in v]            # bbox 가운데가 원점
        size = [hi[k] - lo[k] for k in range(3)]
        assert size[2] <= float(cfg['printable_height']), f'{stem}: 높이 {size[2]:.1f} 초과'
        area = contact_area(v, t, -size[2] / 2)
        parts[stem] = dict(verts=v, tris=t, h=size[2], w=size[0], d=size[1], qty=qty_of(stem), group=group_of(stem, stems))
        note = f'{face} 면을 아래로' if face != '-Z' else ('그대로' if abs(z0) < 0.01 else f'그대로, Z {z0:+.2f} -> 0')
        oe = open_edges(t)
        rows.append(f'  {stem:46s} x{qty_of(stem)}  {size[0]:6.1f} x {size[1]:6.1f} x {size[2]:6.1f}  접촉 {area:7.0f} mm2  {note}'
                    + (f'  (열린 모서리 {oe})' if oe else ''))
    plates = []
    for g, label in GROUPS:
        U = BED - 2 * MARGIN                # 여유는 판에 들어가는 만큼만 (dock 244 는 긴 쪽 끝 3 mm 씩)
        pad = lambda n, x: max(0.0, min(2 * SUPPORT_PAD, U - x)) if supported(n) else 0.0
        items = [(n, k, p['w'] + pad(n, p['w']), p['d'] + pad(n, p['d'])) for n, p in parts.items() if p['group'] == g for k in range(p['qty'])]
        if not items:
            continue
        pls = pack(items)
        plates += [(label if len(pls) == 1 else f'{label} {i + 1}/{len(pls)}', pl) for i, pl in enumerate(pls)]
    assert sum(len(pl) for _, pl in plates) == sum(p['qty'] for p in parts.values())
    check_layout(plates, parts)
    write_3mf(OUT, plates, parts, profile)
    print(f'STL {len(parts)}개, 인스턴스 {sum(p["qty"] for p in parts.values())}개 -> {OUT} ({os.path.getsize(OUT) / 1e6:.1f} MB)')
    print('\n'.join(rows))
    for i, (pname, pl) in enumerate(plates):
        cnt = {}
        for n, *_ in pl:
            cnt[n] = cnt.get(n, 0) + 1
        print(f'판 {i + 1:2d} {pname}: ' + ', '.join(f'{n} x{m}' if m > 1 else n for n, m in cnt.items()))
    if '--check' in sys.argv:
        sys.exit(0 if check(OUT) else 1)


if __name__ == '__main__':
    main()
