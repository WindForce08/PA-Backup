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
           'E04': (12, 'Benewake 데이터시트'), 'E05': (106, 'ROBOTIS 판매 페이지'), 'E06': (75, 'D400 데이터시트 337029-017'),
           'E07': (700, 'ROBOTIS e-Manual 0.70 kg'), 'S01': (225, '0.5 kg/m x 0.45 m'), 'S02': (100, '0.5 kg/m x 0.2 m')}
MAT = {'F09': 'brass', 'N01': 'brass', 'S04': 'nylon'}
LINKS = {'E01': 'https://emanual.robotis.com/docs/en/dxl/x/xm430-w210/',
         'E02': 'https://emanual.robotis.com/docs/en/parts/controller/opencr10/',
         'E06': 'https://www.intelrealsense.com/depth-camera-d435/',
         'E07': 'https://emanual.robotis.com/docs/en/platform/openmanipulator_x/specification/'}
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
SET = '외벽 4겹 이상, 채움 25–40% 권장 (무게 추정은 외벽 1.2 mm + 채움 25%)'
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
]
for pid, files, name, spec, objs, q, note in PRN:
    m = M[pid]
    f0 = fit[objs[0]]
    fl = fit.get('Jetson_Clamp_FL') if pid == 'P07' else f0
    ms = [pg[o] for o in objs if o in pg]
    items.append(dict(id=pid, cat='출력', name=name, spec=spec, dims=f"모델 {m['bbox'][0]:g} x {m['bbox'][1]:g} x {m['bbox'][2]:g}",
                      mat='PLA', qty=q, unit='개', spare=0, use=f'STL: {", ".join(o + ".stl" for o in objs)}', mate='', status='출력',
                      sk='print', note=note, proxy=False, ref=False, part_img=m.get('part_img'), loc_img=m.get('loc_img'), stl=m.get('mesh'),
                      bbox=m.get('bbox'), inst=m.get('instances', []), view=m.get('view'), link=None,
                      print=dict(how=fl['how'], bed=f"{fl['ex']:.1f} x {fl['ey']:.1f}", height=fl['height'], theta=fl['theta'], margin=fl['margin'],
                                 setting=SET),
                      mass=dict(each_full=round(sum(x['full'] for x in ms) / len(ms), 1), each_est=round(sum(x['est'] for x in ms) / len(ms), 1),
                                src='PLA 1.24 g/cm³, 채움 100% / 추정')))
CP = [('P09', 'Coupon_Collar', '공차 시험편: 칼라', '칼라 4개, 틈 0.05 / 0.10 / 0.15 / 0.20', '2020 프로파일 끝을 끼워 보고, 손으로 밀어 들어가며 흔들리지 않는 것을 고릅니다 → CLIP fit / key_w.'),
      ('P10', 'Coupon_Dovetail', '공차 시험편: 주먹장', '주먹장 4쌍, 틈 0.05 ~ 0.20', '같은 돌기 수의 소켓·탭 블록끼리 위에서 눌러 끼워 봅니다 → SPLIT c.'),
      ('P11', 'Coupon_Holes', '공차 시험편: 구멍판', '인서트 Ø3.8~4.2, M3 Ø3.2~3.6, M2.5 Ø2.7~3.1, M5 Ø5.3/5.5/5.7',
       '인서트를 박고 나사를 통과시켜 봅니다 → INS hole_d, M3·M2.5·M5 통과 구멍.')]
for pid, fn, name, spec, note in CP:
    m = M[pid]
    items.append(dict(id=pid, cat='출력', name=name, spec=spec, dims=f"{m['bbox'][0]:g} x {m['bbox'][1]:g} x {m['bbox'][2]:g}", mat='PLA',
                      qty=1, unit='개', spare=0, use=f'STL: test_coupons/{fn}.stl (돌기 개수 = 값 순서, 본 부품보다 먼저 출력)', mate='',
                      status='먼저 출력', sk='print', note=note, proxy=False, ref=False, part_img=m.get('part_img'), loc_img=None,
                      stl=m.get('mesh'), bbox=m.get('bbox'), inst=[], view=None, link=None,
                      mass=dict(each_full=round(m['volume_mm3'] / 1000 * 1.24, 1), src='PLA 1.24 g/cm³, 채움 100%')))

ms = V['mass']['est']
summary = dict(
    buy=len(bom), printed=len(PRN) + len(CP), fasteners=sum(int(r['수량']) for r in bom if r['No'][0] in 'FNW'),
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
