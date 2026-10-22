#!/usr/bin/env python3
"""TeamRobot 6WD 출력 부품 STL -> Bambu Studio 프로젝트 3MF

STL/*.stl (build_rover.py 가 권장 출력 자세로 돌려 둔 파일)을 판(plate)별로 놓아
  3MF/01_BasePlate_Front.3mf ... 09_RW01_Roll_Bracket.3mf   (판 하나씩)
  3MF/TeamRobot_6WD_all_plates.3mf                          (판 전체를 한 프로젝트에)
을 만든다. 단 USER_KEEP 의 파일(사용자가 Bambu Studio 에서 고친 05·06·전체 판)은 다시 만들지 않는다.
출력 설정은 print_profile_X2D_PLA_Matte.json
(사용자 브라켓 3MF 의 project_settings 그대로: Bambu Lab X2D 0.4 노즐, 0.20mm Standard, Bambu PLA Matte,
외벽 5, 채움 40% grid, 서포트 끔, Textured PEI). Jetson 클램프(립 아래)와 집게 카메라 브래킷(위쪽 귀판 아래)만 객체별로 서포트를 켠다.
STL/ 에 판 목록에 없는 파일(사용자가 자른 벽 등)이 있어도 그대로 두고 판에는 넣지 않는다.

사용: python3 make_print_3mf.py            3MF 만들기 (표준 라이브러리만 사용)
      python3 make_print_3mf.py --check    + Bambu Studio CLI 로 모든 판을 슬라이스해서 3MF/slice_report.txt
                                            (AppImage 경로는 환경 변수 BAMBU, 없으면 ~/Application/BambuStudio*.AppImage)
"""
import glob, json, os, struct, subprocess, sys, tempfile, time, uuid, zipfile

HERE = os.path.dirname(os.path.abspath(__file__))
STL_DIR = os.path.join(HERE, 'STL')
OUT = os.path.join(HERE, '3MF')
PROFILE = os.path.join(HERE, 'print_profile_X2D_PLA_Matte.json')
APP = 'BambuStudio-02.08.02.61'          # 사용자 브라켓 3MF 를 만든 버전 (이 PC 에 설치된 버전과 같음)
BED = 256.0
GAP = 12.0                               # 작은 부품 사이 간격
PLATE_STRIDE = BED * 1.2                 # Bambu 판 배치 (판 크기 x (1 + 1/5))
SUPPORT = {'Jetson_Clamp', 'GripperCam_Bracket'}   # 객체별 서포트 켬 (이름 앞부분). 집게 카메라 브래킷은 위쪽 귀판 아래

# 판: (파일 이름, 판 이름, [줄마다 부품 이름 목록]). 큰 부품은 판 가운데, 작은 부품은 줄로 놓아 판 가운데에 모음
PLATES = [('01_BasePlate_Front', '하판 앞 조각', [['BasePlate_Front']]),
          ('02_BasePlate_Rear', '하판 뒤 조각', [['BasePlate_Rear']]),
          ('03_TopPlate_Front', '윗판 앞 조각 (RM-X52 홀더)', [['TopPlate_Front']]),
          ('04_TopPlate_Rear', '윗판 뒤 조각 (칼라·퍽 컵)', [['TopPlate_Rear']]),
          ('05_SideWall_L', '왼쪽 벽 (45°)', [['SideWall_L']]),
          ('06_SideWall_R', '오른쪽 벽 (45°)', [['SideWall_R']]),
          ('07_Small_Parts', '작은 부품 7개', [['Corner_Bracket_L', 'Corner_Bracket_R', 'Lidar_Bracket'],
                                             ['Jetson_Clamp_FL', 'Jetson_Clamp_FR', 'Jetson_Clamp_RL', 'Jetson_Clamp_RR']]),
          ('08_GripperCam_Bracket', '집게 카메라 브래킷 (2026-10-21)', [['GripperCam_Bracket']]),
          ('09_RW01_Roll_Bracket', '손목 롤 RW-01 브래킷 (2026-10-21)', [['RW01_Roll_Bracket']]),
          ('10_LDS03_Mounts', 'LDS-03 브래킷 앞·뒤 (2026-10-22)', [['LidarMount_F'], ['LidarMount_R']])]
ALL = 'TeamRobot_6WD_all_plates'
# 사용자가 Bambu Studio 에서 직접 고친 3MF (2026-10-20 저녁): 06 은 벽을 잘라 A1 로 바꿈, 05 는 3MF/ 에서 지움 (자른 파일은 STL/SideWall_L.3mf),
# 전체 판 파일도 고침 -> 다시 만들지 않는다 (덮어쓰면 사용자 작업이 사라짐). 다시 만들려면 이 목록에서 빼고 실행
USER_KEEP = {'05_SideWall_L', '06_SideWall_R', ALL}


def read_stl(path):
    """이진 STL -> (꼭짓점 목록, 삼각형 목록). 같은 좌표의 꼭짓점은 하나로 합친다."""
    d = open(path, 'rb').read()
    n = struct.unpack('<I', d[80:84])[0]
    assert len(d) == 84 + 50 * n, f'{path}: 이진 STL 이 아님'
    idx, verts, tris = {}, [], []
    for i in range(n):
        o = 84 + 50 * i + 12
        t = []
        for k in range(3):
            key = d[o + 12 * k:o + 12 * k + 12]
            if key not in idx:
                idx[key] = len(verts)
                verts.append(struct.unpack('<3f', key))
            t.append(idx[key])
        if len(set(t)) == 3:
            tris.append(t)
    return verts, tris


def bbox(verts):
    return [min(v[k] for v in verts) for k in range(3)], [max(v[k] for v in verts) for k in range(3)]


def check_closed(name, tris):
    """모든 모서리가 정확히 2개 삼각형에 쓰이고 방향이 반대인지 (닫힌 메쉬)"""
    e = {}
    for a, b, c in tris:
        for p, q in ((a, b), (b, c), (c, a)):
            e[(p, q)] = e.get((p, q), 0) + 1
    bad = sum(1 for (p, q), m in e.items() if m != 1 or e.get((q, p), 0) != 1)
    assert bad == 0, f'{name}: 닫히지 않은 모서리 {bad}개'


def layout(rows, parts):
    """줄 배치 -> {이름: (판 위 중심 x, y)}. 전체를 판 가운데에 모은다"""
    sizes = {n: [parts[n]['hi'][k] - parts[n]['lo'][k] for k in range(2)] for r in rows for n in r}
    widths = [sum(sizes[n][0] for n in r) + GAP * (len(r) - 1) for r in rows]
    depths = [max(sizes[n][1] for n in r) for r in rows]
    total_d = sum(depths) + GAP * (len(rows) - 1)
    pos, y = {}, BED / 2 + total_d / 2
    for r, w, dp in zip(rows, widths, depths):
        x = BED / 2 - w / 2
        for n in r:
            pos[n] = (x + sizes[n][0] / 2, y - dp / 2)
            x += sizes[n][0] + GAP
        y -= dp + GAP
    for n, (cx, cy) in pos.items():
        sx, sy = sizes[n]
        assert 0 <= cx - sx / 2 and cx + sx / 2 <= BED and 0 <= cy - sy / 2 and cy + sy / 2 <= BED, f'{n}: 판 밖'
    return pos


def cols_for(count):
    """Bambu 판 배치 열 수 (PartPlateList::compute_colum_count)"""
    v = count ** 0.5
    r = round(v)
    return r + 1 if v > r else r


def write_3mf(path, title, plates, parts, profile):
    """plates: [(판 이름, {부품 이름: (x, y)})]. Bambu Studio 가 쓰는 구조 (3dmodel + Objects/object_N.model + Metadata)"""
    today = time.strftime('%Y-%m-%d')
    cols = cols_for(len(plates))
    res, build, rels, objs, plate_xml, asm = [], [], [], [], [], []
    files = {}
    oid = 0
    for pi, (pname, pos) in enumerate(plates):
        ox, oy = (pi % cols) * PLATE_STRIDE, -(pi // cols) * PLATE_STRIDE
        inst = []
        for name, (cx, cy) in pos.items():
            p = parts[name]
            mesh_id, obj_id = oid + 1, oid + 2
            oid += 2
            c = [(p['lo'][k] + p['hi'][k]) / 2 for k in range(3)]
            vx = ''.join(f'     <vertex x="{v[0] - c[0]:.6g}" y="{v[1] - c[1]:.6g}" z="{v[2] - c[2]:.6g}"/>\n' for v in p['verts'])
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
            tr = f'1 0 0 0 1 0 0 0 1 {ox + cx:.6g} {oy + cy:.6g} {c[2] - p["lo"][2]:.6g}'
            build.append(f'  <item objectid="{obj_id}" p:UUID="{uuid.uuid4()}" transform="{tr}" printable="1"/>')
            extra = '    <metadata key="enable_support" value="1"/>\n' if any(name.startswith(s) for s in SUPPORT) else ''
            objs.append(f'  <object id="{obj_id}">\n    <metadata key="name" value="{name}"/>\n    <metadata key="extruder" value="1"/>\n{extra}'
                        f'    <metadata face_count="{len(p["tris"])}"/>\n'
                        f'    <part id="1" subtype="normal_part">\n      <metadata key="name" value="{name}"/>\n'
                        f'      <metadata key="matrix" value="1 0 0 0 0 1 0 0 0 0 1 0 0 0 0 1"/>\n'
                        f'      <metadata key="source_file" value="STL/{name}.stl"/>\n'
                        f'      <mesh_stat face_count="{len(p["tris"])}" edges_fixed="0" degenerate_facets="0" facets_removed="0" facets_reversed="0" backwards_edges="0"/>\n'
                        f'    </part>\n  </object>')
            inst.append(f'    <model_instance>\n      <metadata key="object_id" value="{obj_id}"/>\n      <metadata key="instance_id" value="0"/>\n'
                        f'      <metadata key="identify_id" value="{obj_id * 10}"/>\n    </model_instance>')
            asm.append(f'   <assemble_item object_id="{obj_id}" instance_id="0" transform="{tr}" offset="0 0 0" />')
        plate_xml.append(f'  <plate>\n    <metadata key="plater_id" value="{pi + 1}"/>\n    <metadata key="plater_name" value="{pname}"/>\n'
                         f'    <metadata key="locked" value="false"/>\n    <metadata key="filament_map_mode" value="Auto For Flush"/>\n'
                         f'    <metadata key="filament_maps" value="1"/>\n    <metadata key="filament_volume_maps" value="0"/>\n' + '\n'.join(inst) + '\n  </plate>')
    ns = ('xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02" xmlns:BambuStudio="http://schemas.bambulab.com/package/2021" '
          'xmlns:p="http://schemas.microsoft.com/3dmanufacturing/production/2015/06" requiredextensions="p"')
    meta = ''.join(f' <metadata name="{k}">{v}</metadata>\n' for k, v in
                   [('Application', APP), ('BambuStudio:3mfVersion', '1'), ('CreationDate', today), ('ModificationDate', today),
                    ('Title', title), ('Designer', ''), ('Description', 'TeamRobot 6WD 출력 부품 (make_print_3mf.py)')])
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


def check(paths):
    """Bambu Studio CLI 로 모든 판을 슬라이스 -> 판마다 시간·무게, 경고"""
    app = os.environ.get('BAMBU') or (sorted(glob.glob(os.path.expanduser('~/Application/BambuStudio*.AppImage'))) or [None])[-1]
    assert app and os.path.exists(app), 'Bambu Studio AppImage 를 찾지 못함 (환경 변수 BAMBU)'
    lines, ok = [f'Bambu Studio CLI 슬라이스 검사 ({os.path.basename(app)}, {time.strftime("%Y-%m-%d %H:%M:%S")})',
                 '설정: print_profile_X2D_PLA_Matte.json (X2D 0.4, 0.20mm Standard, PLA Matte, 외벽 5, 채움 40%)', ''], True
    rep = dict(app=os.path.basename(app), time=time.strftime('%Y-%m-%d %H:%M:%S'), files={})
    for p in paths:
        with tempfile.TemporaryDirectory() as td:
            r = subprocess.run([app, '--slice', '0', '--outputdir', td, p], capture_output=True, text=True, timeout=1800)
            rj = os.path.join(td, 'result.json')
            res = json.load(open(rj)) if os.path.exists(rj) else {}
        code = res.get('return_code', r.returncode)
        lines.append(f'{os.path.basename(p)}: {res.get("error_string", "result.json 없음")} (코드 {code})')
        ok &= code == 0
        rep['files'][os.path.basename(p)] = dict(code=code, plates=[])
        for pl in res.get('sliced_plates', []):
            g = sum(f['total_used_g'] for f in pl.get('filaments', []))
            t = pl.get('total_predication', 0)
            names = ', '.join(o['name'] for o in pl.get('objects', []))
            rep['files'][os.path.basename(p)]['plates'].append(dict(id=pl['id'], time_s=round(t), grams=round(g, 1), warning=pl.get('warning_message', ''),
                                                                    objects=[o['name'] for o in pl.get('objects', [])]))
            lines.append(f'  판 {pl["id"]}: {t / 3600:.1f} 시간 ({int(t // 3600)}h {int(t % 3600 // 60)}m), 필라멘트 {g:.1f} g, 객체 {len(pl.get("objects", []))}개 ({names})'
                         + (f'  경고: {pl["warning_message"]}' if pl.get('warning_message') else ''))
    tot = rep['files'].get(ALL + '.3mf', {}).get('plates', []) or [x for f in rep['files'].values() for x in f['plates']]
    rep.update(total_time_s=sum(x['time_s'] for x in tot), total_grams=round(sum(x['grams'] for x in tot), 1),
               warnings=sum(1 for f in rep['files'].values() for x in f['plates'] if x['warning']))
    lines += ['', f'이번에 만든 판 합계 (판 {len(tot)}개, 사용자 수정 파일 {sorted(USER_KEEP)} 제외): {rep["total_time_s"] / 3600:.1f} 시간, '
                  f'필라멘트 {rep["total_grams"]:.0f} g, 경고 {rep["warnings"]}건']
    json.dump(rep, open(os.path.join(OUT, 'slice_report.json'), 'w', encoding='utf-8'), ensure_ascii=False, indent=1)
    open(os.path.join(OUT, 'slice_report.txt'), 'w', encoding='utf-8').write('\n'.join(lines) + '\n')
    print('\n'.join(lines))
    return ok and rep['warnings'] == 0          # 슬라이서 경고(떠 있는 돌출부 등)도 실패로 본다


def main():
    os.makedirs(OUT, exist_ok=True)
    profile = open(PROFILE, 'rb').read()
    cfg = json.loads(profile)
    assert [float(v) for v in cfg['printable_area'][2].split('x')] == [BED, BED], '설정의 베드 크기가 256 x 256 이 아님'
    names = [n for _, _, rows in PLATES for r in rows for n in r]
    stls = sorted(os.path.splitext(f)[0] for f in os.listdir(STL_DIR) if f.endswith('.stl'))
    missing = sorted(set(names) - set(stls))
    assert not missing, f'STL/ 에 판 목록 부품이 없음: {missing}'
    extra = sorted(set(stls) - set(names))
    if extra:
        print(f'STL/ 의 사용자 파일 (판에 넣지 않음): {extra}')
    parts = {}
    for n in names:
        v, t = read_stl(os.path.join(STL_DIR, n + '.stl'))
        check_closed(n, t)
        lo, hi = bbox(v)
        assert hi[2] - lo[2] <= float(cfg['printable_height']), f'{n}: 높이 초과'
        parts[n] = dict(verts=v, tris=t, lo=lo, hi=hi)
    plates = [(f'{fn[:2]} {pn}', layout(rows, parts)) for fn, pn, rows in PLATES]
    out = []
    for (fn, pn, rows), pl in zip(PLATES, plates):
        p = os.path.join(OUT, fn + '.3mf')
        if fn in USER_KEEP:
            print(f'{fn}.3mf: 사용자가 고친 파일 - 다시 만들지 않음 ({"있음" if os.path.exists(p) else "사용자가 지움"})')
            continue
        write_3mf(p, f'TeamRobot 6WD {fn}', [pl], parts, profile)
        out.append(p)
        print(f'{fn}.3mf: {", ".join(pl[1])} ({os.path.getsize(p) / 1e6:.2f} MB)')
    p = os.path.join(OUT, ALL + '.3mf')
    if ALL in USER_KEEP:
        print(f'{ALL}.3mf: 사용자가 고친 파일 - 다시 만들지 않음 (새 판은 들어 있지 않음)')
    else:
        write_3mf(p, 'TeamRobot 6WD 출력 부품 전체', plates, parts, profile)
        print(f'{ALL}.3mf: 판 {len(plates)}개 ({os.path.getsize(p) / 1e6:.2f} MB)')
        out.append(p)
    if '--check' in sys.argv:
        sys.exit(0 if check(out) else 1)


if __name__ == '__main__':
    main()
