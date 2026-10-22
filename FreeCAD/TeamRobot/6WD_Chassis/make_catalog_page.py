# -*- coding: utf-8 -*-
"""부품 도감 페이지 만들기: BOM_purchased_parts.csv + catalog/data_model.json + build_report.json -> catalog/index.html

먼저 make_catalog_assets.py (FreeCAD) 로 그림·메쉬를 만든 뒤 실행한다:  python3 make_catalog_page.py
"""
import base64, csv, json, math, os, struct
from array import array

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, 'catalog')
dm = json.load(open(os.path.join(OUT, 'data_model.json'), encoding='utf-8'))
rep = json.load(open(os.path.join(HERE, 'build_report.json'), encoding='utf-8'))
bom = list(csv.DictReader(open(os.path.join(HERE, 'BOM_purchased_parts.csv'), encoding='utf-8-sig')))
V = rep['verify']
M = dm['items']



def stl_to_mesh_json(src, dst):
    """STL (바이너리/ASCII) -> 3D 보기용 JSON: 꼭짓점 좌표를 int16 으로 양자화 (축마다 범위/65534, 0.01 mm 이하) 해서 base64"""
    raw = open(src, 'rb').read()
    n = struct.unpack('<I', raw[80:84])[0] if len(raw) >= 84 else 0
    vs = []
    if len(raw) == 84 + 50 * n:
        for i in range(n):
            f = struct.unpack_from('<12f', raw, 84 + 50 * i)
            vs.extend(f[3:12])
    else:
        for line in raw.decode('ascii', 'ignore').splitlines():
            t = line.split()
            if len(t) == 4 and t[0] == 'vertex':
                vs.extend(float(x) for x in t[1:])
    mn = [min(vs[k::3]) for k in range(3)]
    mx = [max(vs[k::3]) for k in range(3)]
    sc = [max((mx[k] - mn[k]) / 65534.0, 1e-9) for k in range(3)]
    of = [(mx[k] + mn[k]) / 2 for k in range(3)]
    q = array('h', [max(-32767, min(32767, round((v - of[i % 3]) / sc[i % 3]))) for i, v in enumerate(vs)])
    if struct.pack('=h', 1) != struct.pack('<h', 1):
        q.byteswap()
    json.dump(dict(n=len(vs) // 9, s=[round(x, 9) for x in sc], o=[round(x, 4) for x in of],
                   pos=base64.b64encode(q.tobytes()).decode('ascii')), open(dst, 'w'))
    return len(vs) // 9


MESH = os.path.join(OUT, 'mesh')
os.makedirs(MESH, exist_ok=True)
for f_ in os.listdir(MESH):
    os.remove(os.path.join(MESH, f_))
for k_, m_ in dm['items'].items():
    if m_.get('stl'):
        stl_to_mesh_json(os.path.join(OUT, m_['stl']), os.path.join(MESH, k_ + '.json'))
        m_['mesh'] = f'mesh/{k_}.json'

DENS = dict(steel=7.85, brass=8.50, al=2.70, nylon=1.15)
CATALOG = {'E01': (82, 'ROBOTIS e-Manual'), 'E02': (60, 'ROBOTIS e-Manual'), 'E03': (176, 'NVIDIA SP-11324 0.175 kg, 실측 176 g'),
           'E04': (12, 'Benewake 데이터시트'), 'E05': (106, 'ROBOTIS 판매 페이지'), 'E06': (72, '사용자 값 (2026-10-22), 데이터시트 337029-017 은 75 g'),
           'E07': (700, 'ROBOTIS e-Manual 0.70 kg'), 'S01': (225, '0.5 kg/m x 0.45 m'), 'S02': (100, '0.5 kg/m x 0.2 m'),
           'T01': (36, '사용자 지정 (타이어 + 휠)'), 'E10': (42, 'ROBOTIS e-Manual LDS-03')}
MAT = {'F09': 'brass', 'N01': 'brass', 'S04': 'nylon'}
LINKS = {'E01': 'https://emanual.robotis.com/docs/en/dxl/x/xm430-w210/',
         'E02': 'https://emanual.robotis.com/docs/en/parts/controller/opencr10/',
         'E06': 'https://www.intelrealsense.com/depth-camera-d435/',
         'E07': 'https://emanual.robotis.com/docs/en/platform/openmanipulator_x/specification/',
         'E10': 'https://emanual.robotis.com/docs/en/platform/turtlebot3/appendix_lds_03/'}
UNIT = {'S01': '개', 'S02': '개', 'C01': '-', 'C02': '롤', 'L05': '식', 'L06': '식'}


def spare(no, q):
    if q is None:
        return None
    r = 0.2 if no == 'N01' else (0.1 if no[0] in 'FW' or no == 'N02' else 0.0)
    return 0 if r == 0 else max(2, math.ceil(q * r))


def status_kind(s):
    if '확인' in s:
        return 'check'
    if '미정' in s:
        return 'tbd'
    if '권장' in s:
        return 'rec'
    if '선택' in s:
        return 'opt'
    return 'ok'


items = []
for r in bom:
    no = r['No']
    m = M.get(no, {})
    q = int(r['수량']) if r['수량'].strip().isdigit() else None
    it = dict(id=no, cat=r['구분'], name=r['품목'], spec=r['규격'], dims=r['주요 치수 (mm)'], mat=r['재질'], qty=q,
              unit=UNIT.get(no, '개'), spare=spare(no, q), use=r['사용 위치 (수량 내역)'], mate=r['체결 상대 / 물림'],
              status=r['상태'], sk=status_kind(r['상태']), note=r['비고'], proxy=bool(m.get('proxy')), ref=bool(m.get('ref')),
              part_img=m.get('part_img'), loc_img=m.get('loc_img'), stl=m.get('mesh'), bbox=m.get('bbox'),
              inst=m.get('instances', []), view=m.get('view'), link=LINKS.get(no))
    if no in CATALOG:
        it['mass'] = dict(each=CATALOG[no][0], src=CATALOG[no][1])
    elif m.get('volume_mm3') and not m.get('proxy') and not m.get('ref'):
        dmat = MAT.get(no, 'steel')
        it['mass'] = dict(each=round(m['volume_mm3'] / 1000 * DENS[dmat], 2), src=f'모델 부피 x {dmat} {DENS[dmat]} g/cm³ (단순화 형상)')
    items.append(it)

fit = {r['name']: r for r in V['print_fit']}
pg = V['mass']['printed_parts_g']
SET = 'Bambu Lab X2D 0.4 노즐, 0.20mm Standard, Bambu PLA Matte, 외벽 5, 채움 40% grid (3MF에 들어 있음). 무게 추정은 외벽 1.2 mm + 채움 25%'
import sys
sys.path.insert(0, HERE)
sys.dont_write_bytecode = True
from make_print_3mf import PLATES, USER_KEEP     # 판 구성 (3MF 파일 이름 ↔ 부품), 사용자가 고친 3MF
SLR = os.path.join(HERE, '3MF', 'slice_report.json')
SL = json.load(open(SLR, encoding='utf-8'))['files'] if os.path.exists(SLR) else {}


def slice_info(objs):
    """부품 -> '3MF 파일 - 판 이름 · 슬라이스 시간·무게' (make_print_3mf.py --check 결과). 판이 여럿이면 ' / ' 로 잇는다"""
    out = []
    for fn, pn, rows in PLATES:
        if not any(o in r for o in objs for r in rows):
            continue
        n = sum(len(r) for r in rows)
        pl = (SL.get(fn + '.3mf') or {}).get('plates') or [{}]
        t, g = pl[0].get('time_s'), pl[0].get('grams')
        s = f'3MF/{fn}.3mf - {pn}'
        if fn in USER_KEEP:
            out.append(s + (' (사용자가 Bambu Studio 에서 고친 파일)' if os.path.exists(os.path.join(HERE, '3MF', fn + '.3mf'))
                            else ' → 사용자가 직접 나눈 파일 (STL/ 폴더)'))
            continue
        if t is not None:
            hm = f'{int(t // 3600)}시간 {int(t % 3600 // 60)}분' if t >= 3600 else f'{int(t // 60)}분'
            s += f' · Bambu Studio 슬라이스 {hm}, {g:.0f} g' + (f' (판 전체, 부품 {n}개)' if n > 1 else '')
        out.append(s)
    return ' / '.join(out)
PRN = [
    ('P01', 'BasePlate_Front', '하판 앞 조각', '배터리 크래들 2·상단 OpenCR 기둥 4와 한 몸', ['BasePlate_Front'], 1,
     '앞 조각의 주먹장 3개 (X 0, ±65) 가 뒤 조각 소켓에 위에서 끼워집니다. 모터 M2.5 구멍·카운터보어, 벽 고정 M3 통과, 인서트 구멍 (Ø4.0 x 7).'),
    ('P02', 'BasePlate_Rear', '하판 뒤 조각', '프로파일 칼라 2·배터리 크래들 1과 한 몸', ['BasePlate_Rear'], 1,
     '칼라는 높이 25, 벽 3.5, T홈 키 4개 (틈 0.15). 가운데 주먹장 자리는 배터리 크래들 앞 벽을 폭 17.3 끊었습니다. 프로파일 M5 통과 2.'),
    ('P03', 'TopPlate_Front', '윗판 앞 조각', 'RM-X52 홀더와 한 몸', ['TopPlate_Front'], 1,
     'RM-X52 홀더: 귀판 2 + 뒤 벽 (U자), 높이 31, 패드 Ø6.4 (조립 틈 0.1), 커넥터 창, M2.5x6 10개. 바로 옆에 케이블 장공 14 x 10 두 개.'),
    ('P04', 'TopPlate_Rear', '윗판 뒤 조각', '위 프로파일 칼라 2 + 퍽 보관 컵 12 (2단)와 한 몸', ['TopPlate_Rear'], 1,
     '퍽 컵: 사용자 컵 형상 (40 x 40 x 40, 안쪽 위 38 → 바닥 32) 6개씩 2줄. 앞 줄은 윗판 위, 뒤 줄은 받침 40 위 (맨 위 Z 169). '
     '두 줄 사이에 벽 고정 나사와 케이블 장공 14 x 10 두 개. 지름 32 이하 퍽이 바닥까지 들어갑니다. '
     '세로 프로파일 위에서 내려 끼우므로 가로 프로파일보다 먼저 올립니다. 벽 고정 M3x12는 위에서 (카운터보어 Ø6.5 x 3.4).'),
    ('P05', 'SideWall_L / SideWall_R', '좌우 벽', '벽 판 7 x 270 x 80 + 버팀벽 3개씩 (한 몸, 좌우 거울상)', ['SideWall_L', 'SideWall_R'], 2,
     '버팀벽: 웹 5 x 24 x 80, 위·아래 발 24 x 24 x 8, 모깎기 R3. 발마다 M3 인서트 2개. 안쪽 면을 베드에 눕혀 45°로 출력.'),
    ('P06', 'Lidar_Bracket', 'TFmini Plus 브래킷', 'Γ형, 두께 3', ['Lidar_Bracket'], 1,
     '하판 아랫면 인서트에 PH M3x8 2개, 센서 뒷면 M2 탭에 PH M2x6 2개.'),
    ('P07', 'Jetson_Clamp_RL / RR / FL / FR', 'Jetson 코너 클램프', '벽 + 립 (테두리를 0.2 틈으로 누름) + 나사 탭', ['Jetson_Clamp_FL', 'Jetson_Clamp_FR', 'Jetson_Clamp_RL', 'Jetson_Clamp_RR'], 4,
     '뒤쪽 두 개는 I/O 커넥터를 피해 팔 길이가 짧습니다. 하판 윗면 인서트에 PH M3x8.'),
    ('P08', 'Corner_Bracket_L / Corner_Bracket_R', '2020 코너 브래킷', '두께 5, 다리 30, 옆 보강 2 (두께 3), 홈 키 6 x 1.2',
     ['Corner_Bracket_L', 'Corner_Bracket_R'], 2,
     '가로 프로파일 양 끝 아래, 세로 프로파일 안쪽 면과 가로 프로파일 아랫면을 잇습니다. 다리마다 M5x10 버튼머리 + T너트. '
     '키가 프로파일 홈에 들어가 위치를 맞추고 돌지 않게 합니다. 보강은 가장자리에만 있어 가운데로 나사 머리와 렌치가 들어갑니다. 흔들리면 앞·뒤 면에 하나씩 더 달 수 있습니다.'),
    ('P09', 'GripperCam_Bracket', '집게 카메라 브래킷', 'RM-X52 집게 위, 카메라 E08 광축 15° 아래', ['GripperCam_Bracket'], 1,
     '바닥은 집게 윗판(IRB)에 얹어 원래 M2.5x5 자리에 M2.5x8 2개, 옆 귀판은 IRB 옆벽 빈 구멍에 M2.5x8 2개 (모두 F01). 세로판 4, 받침 기둥 Ø5 x 4, '
     '카메라는 M2.5x14 + 너트 (F11, N03). 뒷면 커넥터는 세로판 창으로 들어가고 USB 플러그는 나사를 다 조인 뒤 꽂습니다. 설계·검사는 ../Gripper_Camera.'),
    ('P10', 'RW01_Roll_Bracket', '손목 롤 RW-01 브래킷', '사용자 설계 RW-01 롤 컵 브래킷 + 롤 모터 TTL 커넥터 창 2', ['RW01_Roll_Bracket'], 1,
     '날개 2장이 손목 롤 모터 (E09) 몸통 양옆을 M2.5x5 8개로 잡고, 앞판에 집게 서보 뒷면을 M2.5x16 4개로 답니다 (앞판 안쪽 카운터보어, 롤 모터를 넣기 전에 조임). '
     '롤 모터 혼은 FR12_H104 에 M2x3 8개. 날개 창으로 롤 모터 TTL 플러그를 꽂습니다. 설계·검사는 ../Wrist_Roll.'),
    ('P11', 'RealSense_Bracket', 'RealSense D435 브래킷 (팀원)', '가로 2020 위 끼워맞춤 클램프 + 35° 받침판 2 (D435 앞·뒤)', ['RealSense_Bracket'], 1,
     '팀원 설계. 선반 2장이 가로 프로파일 앞·뒤 면을 조이며 (끝에서 한쪽 0.79 좁고 걸림 턱) 위에서 눌러 끼우고, 등판 가운데 Ø4.0 에 M3x10 버튼머리 + M3 T너트 (F16, N04). '
     '양 끝 받침판 (두께 5, 수평 아래 35°) 의 Ø6.5 구멍으로 1/4-20 UNC x 3/8" (F15) 를 아래에서 넣어 D435 아랫면 삼각대 구멍에 조입니다. 받침판 턱 사이 25.7 에 카메라 (깊이 25.05) 가 들어가 '
     '렌즈가 바깥 (앞·뒤) 을 봅니다. 받침판이 클램프보다 2.52 옆이라 카메라가 차체 가운데 오도록 클램프를 X −2.52 에 둡니다 (Params.RsBracketX).'),
    ('P12', 'LidarMount_F / LidarMount_R', 'LDS-03 볼트 고정 브래킷 (앞·뒤)', '윗판 위 막대 + 윗판 끝 앞 턱 + 앞면 벽 + 아래 판 (라이다 거꾸로)',
     ['LidarMount_F', 'LidarMount_R'], 2,
     '윗판의 기존 나사 자리를 그대로 씁니다: 앞은 버팀벽 L1/R1 위 발 4개, 뒤는 벽 뒤 끝 2개. 막대 아래 위치핀 Ø6.3 x 3.3 이 윗판 카운터보어 (Ø6.5 x 3.4) 에 들어가고, '
     '기존 M3x12 대신 M3x18 (F17) 로 같은 황동 인서트에 조입니다 (물림 4). 가운데에서 윗판 끝을 감아 내려와 아래 판에 LDS-03 (E10) 를 거꾸로 '
     'M2.5x8 (F01) + 너트 (N03) 4개로 답니다. 앞 막대는 RM-X52 맨 아래 서보 앞 (틈 2.25), 뒤 막대는 위 칼라 사이·퍽 컵 받침 앞 1 mm. 턱 바깥면을 베드에 놓고 서포트 없이 출력.'),
]
# 다른 사람이 출력 파일을 가진 부품: STL/3MF 대신 그 파일과 설정·슬라이스 값
EXT_PRINT = {'P11': dict(use='팀원 출력 파일: ../RealSense_bracket.stl, ../Assembly/RealSense_braket.3mf (이 폴더 STL/·3MF/ 에는 없음)',
                         setting='팀원 3MF: Bambu Lab A1 0.4 노즐, 0.28mm Extra Draft, 벽 2, 채움 15%',
                         slice='팀원 3MF Bambu Studio 슬라이스 1시간 26분, 37.9 g (2026-10-22)')}
for pid, files, name, spec, objs, q, note in PRN:
    m = M[pid]
    f0 = fit[objs[0]]
    fl = fit.get('Jetson_Clamp_FL') if pid == 'P07' else f0
    ms = [pg[o] for o in objs if o in pg]
    items.append(dict(id=pid, cat='출력', name=name, spec=spec, dims=f"모델 {m['bbox'][0]:g} x {m['bbox'][1]:g} x {m['bbox'][2]:g}",
                      mat='PLA', qty=q, unit='개', spare=0, use=EXT_PRINT[pid]['use'] if pid in EXT_PRINT else f'STL: {", ".join(o + ".stl" for o in objs)}',
                      mate='', status='출력',
                      sk='print', note=note, proxy=False, ref=False, part_img=m.get('part_img'), loc_img=m.get('loc_img'), stl=m.get('mesh'),
                      bbox=m.get('bbox'), inst=m.get('instances', []), view=m.get('view'), link=None,
                      print=dict(how=fl['how'], bed=f"{fl['ex']:.1f} x {fl['ey']:.1f}", height=fl['height'], theta=fl['theta'], margin=fl['margin'],
                                 setting=EXT_PRINT[pid]['setting'] if pid in EXT_PRINT else SET,
                                 slice=EXT_PRINT[pid]['slice'] if pid in EXT_PRINT else slice_info(objs)),
                      mass=dict(each_full=round(sum(x['full'] for x in ms) / len(ms), 1), each_est=round(sum(x['est'] for x in ms) / len(ms), 1),
                                src='PLA 1.24 g/cm³, 채움 100% / 추정')))
ms = V['mass']['est']
summary = dict(
    buy=len(bom), printed=len(PRN), fasteners=sum(int(r['수량']) for r in bom if r['No'][0] in 'FNW'),
    fasteners_buy=sum(int(r['수량']) + spare(r['No'], int(r['수량'])) for r in bom if r['No'][0] in 'FNW'),
    parts=sum(V['counts'].values()), mass_est=round(ms['total_g']), mass_full=round(V['mass']['full']['total_g']),
    print_est=round(sum(ms['groups_g'][k] for k in ('하판·윗판 4조각 (PLA)', '좌우 벽 x2 (PLA)', '프린팅 브래킷·클립 (PLA)')) / 1000, 2),
    tbd=sum(1 for it in items if it['sk'] in ('tbd', 'check')), generated=dm['generated'])

CATS = ['체결', '구조', '전자', '배선', '미정', '소모품', '출력']
html = open(os.path.join(HERE, 'catalog_template.html'), encoding='utf-8').read()
html = html.replace('__DATA__', json.dumps(dict(items=items, cats=CATS, summary=summary), ensure_ascii=False).replace('</', '<\\/'))
for k, v in summary.items():
    html = html.replace('__' + k.upper() + '__', str(v))
import struct
with open(os.path.join(OUT, 'img', 'robot.png'), 'rb') as f:
    w_, h_ = struct.unpack('>II', f.read(24)[16:24])
html = html.replace('width="710" height="948"', f'width="{w_}" height="{h_}"')
open(os.path.join(OUT, 'index.html'), 'w', encoding='utf-8').write(html)
print('items', len(items), 'html', len(html), 'bytes')
