# -*- coding: utf-8 -*-
"""구매 부품 BOM 엑셀 만들기: BOM_purchased_parts.csv (원본) + build_report.json -> 바탕화면 TeamRobot_6WD_BOM_<날짜>.xlsx

시트: BOM (여유분·구매 수량 수식), 요약 (구분별, 3D 프린팅 부품 목록), 모델 대조 (모델 부품 수 = BOM 수량).
CSV 의 C02 (PLA 필라멘트) 비고는 build_report.json 의 출력 무게로 다시 씀.
필요: openpyxl (pip). 실행: python3 make_bom_xlsx.py
"""
import csv
import math, json, os, time
from openpyxl import Workbook
from openpyxl.styles import Font, PatternFill, Alignment, Border, Side
from openpyxl.comments import Comment
from openpyxl.utils import get_column_letter

D = os.path.dirname(os.path.abspath(__file__)) + '/'
CSV = D + 'BOM_purchased_parts.csv'
OUT = os.path.expanduser('~/Desktop/TeamRobot_6WD_BOM_' + time.strftime('%Y-%m-%d') + '.xlsx')

rows = list(csv.reader(open(CSV, encoding='utf-8-sig')))
head, body = rows[0], rows[1:]
rep = json.load(open(D + 'build_report.json', encoding='utf-8'))
mass = rep['verify']['mass']
PG = ('하판·윗판 4조각 (PLA)', '좌우 벽 x2 (PLA)', '프린팅 브래킷·클립 (PLA)')
pe = sum(mass['est']['groups_g'][k] for k in PG)
pf = sum(mass['full']['groups_g'][k] for k in PG)
n_print = len(rep['verify']['print_fit'])
SL = D + '3MF/slice_report.json'           # make_print_3mf.py --check 결과 (Bambu Studio 슬라이스, 실제 출력 설정)
sg = json.load(open(SL, encoding='utf-8'))['total_grams'] if os.path.exists(SL) else None
for r in body:
    if r[0] == 'C02':
        r[6] = str(math.ceil((sg or pe) * 1.5 / 1000))     # 슬라이스(없으면 추정) 무게의 1.5배 (다시 출력·실패 여유), 1 kg 롤
        r[7] = f'출력 부품 {n_print}개 (3MF/ 판 7개)'
        r[10] = ((f'Bambu Studio 슬라이스 합계 {sg / 1000:.2f} kg (X2D, PLA Matte, 외벽 5, 채움 40%, 3MF/slice_report.txt). ' if sg else '') +
                 f'모델 추정 {pe / 1000:.2f} kg (외벽 1.2 + 채움 25%), 채움 100%면 {pf / 1000:.2f} kg. '
                 f'수량 = {"슬라이스" if sg else "추정"} 무게의 1.5배를 1 kg 롤로 올림 (다시 출력·실패 여유)')
with open(CSV, 'w', encoding='utf-8-sig', newline='') as f:
    csv.writer(f).writerows([head] + body)
order = {'체결': 0, '구조': 1, '전자': 2, '배선': 3, '미정': 4, '소모품': 5}
items = sorted(body, key=lambda r: (order[r[1]], r[0][0], int(r[0][1:])))

UNIT = {'S01': '개 (450)', 'S02': '개 (200)', 'C01': '-', 'C02': '롤 (1 kg)', 'L05': '식', 'L06': '식', 'T04': '개'}

def rate(no):
    if no == 'N01':
        return 0.2
    if no[0] in 'FW' or no == 'N02':
        return 0.1
    return 0.0

# --- xlsx ---
AR = 'Arial'
f_norm = Font(name=AR, size=10)
f_blue = Font(name=AR, size=10, color='0000FF')
f_head = Font(name=AR, size=10, bold=True, color='FFFFFF')
f_title = Font(name=AR, size=14, bold=True)
f_note = Font(name=AR, size=9, color='555555')
f_bold = Font(name=AR, size=10, bold=True)
fill_head = PatternFill('solid', fgColor='404040')
fill_tbd = PatternFill('solid', fgColor='FFF2CC')
CAT_FILL = {'체결': 'DDEBF7', '구조': 'E2EFDA', '전자': 'FCE4D6', '배선': 'EDE7F6', '미정': 'F2F2F2', '소모품': 'FFF9E6'}
thin = Side(style='thin', color='BFBFBF')
border = Border(left=thin, right=thin, top=thin, bottom=thin)
wrap = Alignment(wrap_text=True, vertical='top')
center = Alignment(horizontal='center', vertical='top', wrap_text=True)

wb = Workbook()
ws = wb.active
ws.title = 'BOM'
ws['A1'] = 'TeamRobot 6WD 로버 구매 부품 BOM (3D 프린팅 부품 제외)'
ws['A1'].font = f_title
ws['A2'] = (f'기준: FreeCAD 모델 TeamRobot_6WD_Chassis ({rep["generated"][:10]} 빌드, 실제 부품 {sum(rep["verify"]["counts"].values())}개) 의 구매품 전부 + 모델에 없는 구매품 '
            '(와셔·T너트·배선·충전기·소모품). 수량은 로봇 1대분입니다. 3D 프린팅 부품은 "요약" 시트에 따로 적었습니다.')
ws['A3'] = ('파란 글씨 = 입력값 (수량, 여유율). 여유분 = 여유율이 0보다 크면 MAX(2, 올림(수량 x 여유율)). 구매 수량 = 수량 + 여유분. '
            '수량 빈칸 = 아직 정하지 않음. 노란 칸 = 미정 또는 확인 필요.')
for c in ('A2', 'A3'):
    ws[c].font = f_note
cols = ['No', '구분', '품목', '규격', '주요 치수 (mm)', '재질', '수량', '단위', '여유율', '여유분', '구매 수량',
        '사용 위치 (수량 내역)', '체결 상대 / 물림', '상태', '비고']
widths = [6, 8, 24, 30, 26, 9, 7, 9, 8, 8, 9, 40, 26, 14, 50]
HR = 5
for j, (h, wdt) in enumerate(zip(cols, widths), 1):
    c = ws.cell(HR, j, h)
    c.font, c.fill, c.alignment, c.border = f_head, fill_head, center, border
    ws.column_dimensions[get_column_letter(j)].width = wdt
r0 = HR + 1
for i, it in enumerate(items):
    rr = r0 + i
    no, cat, name, spec, dim, mat, qty, use, mate, st, note = it
    vals = [no, cat, name, spec, dim, mat, int(qty) if qty.strip().isdigit() else None, UNIT.get(no, '개'), rate(no),
            f'=IF(G{rr}="","",IF(I{rr}>0,MAX(2,ROUNDUP(G{rr}*I{rr},0)),0))', f'=IF(G{rr}="","",G{rr}+J{rr})',
            use, mate, st, note]
    for j, v in enumerate(vals, 1):
        c = ws.cell(rr, j, v)
        c.font, c.border = f_norm, border
        c.alignment = center if j in (1, 2, 7, 8, 9, 10, 11, 14) else wrap
    ws.cell(rr, 2).fill = PatternFill('solid', fgColor=CAT_FILL[cat])
    ws.cell(rr, 7).font = f_blue
    ws.cell(rr, 9).font = f_blue
    ws.cell(rr, 9).number_format = '0%'
    ws.cell(rr, 7).number_format = '0'
    if ('미정' in st) or ('확인' in st) or qty.strip() == '':
        ws.cell(rr, 14).fill = fill_tbd
        if qty.strip() == '':
            ws.cell(rr, 7).fill = fill_tbd
last = r0 + len(items) - 1
ws.freeze_panes = ws.cell(r0, 4)
ws.auto_filter.ref = f'A{HR}:{get_column_letter(len(cols))}{last}'
ws.cell(HR, 9).comment = Comment('여유율 기준: 나사·와셔·T너트 10%, 열압입 인서트 20% (출력물에 박다 실패하는 경우 대비), 나머지 0%. 사용자 판단으로 바꾸세요.', 'BOM')
ws.page_setup.orientation = 'landscape'
ws.page_setup.fitToWidth = 1
ws.page_setup.fitToHeight = 0
ws.sheet_properties.pageSetUpPr.fitToPage = True
ws.print_title_rows = f'{HR}:{HR}'

# --- 요약 ---
s2 = wb.create_sheet('요약')
s2['A1'] = '구분별 요약'
s2['A1'].font = f_title
hdr = ['구분', '품목 수', '수량 합', '구매 수량 합', '수량 미정 품목']
for j, h in enumerate(hdr, 1):
    c = s2.cell(3, j, h)
    c.font, c.fill, c.alignment, c.border = f_head, fill_head, center, border
rngB, rngG, rngK = f'BOM!$B${r0}:$B${last}', f'BOM!$G${r0}:$G${last}', f'BOM!$K${r0}:$K${last}'
cats = list(order)
for i, cat in enumerate(cats):
    rr = 4 + i
    vals = [cat, f'=COUNTIF({rngB},A{rr})', f'=SUMIF({rngB},A{rr},{rngG})', f'=SUMIF({rngB},A{rr},{rngK})',
            f'=COUNTIFS({rngB},A{rr},{rngG},"")']
    for j, v in enumerate(vals, 1):
        c = s2.cell(rr, j, v)
        c.font, c.border, c.alignment = f_norm, border, center
    s2.cell(rr, 1).fill = PatternFill('solid', fgColor=CAT_FILL[cat])
tr = 4 + len(cats)
for j, v in enumerate(['합계', f'=SUM(B4:B{tr - 1})', f'=SUM(C4:C{tr - 1})', f'=SUM(D4:D{tr - 1})', f'=SUM(E4:E{tr - 1})'], 1):
    c = s2.cell(tr, j, v)
    c.font, c.border, c.alignment = f_bold, border, center
s2.cell(tr + 1, 1, '수량 합은 단위가 섞여 있어 참고용입니다 (개, 롤, 식). 체결 부품(나사·인서트·와셔·T너트) 수량은 "체결" 행입니다.').font = f_note
pr = tr + 3
s2.cell(pr, 1, '3D 프린팅 부품 (이 BOM에 넣지 않음, STL/ · Bambu Studio 3MF/ 폴더, PLA)').font = f_bold
printed = [('BasePlate_Front', 1, '하판 앞 조각 (배터리 크래들 2·상단 OpenCR 기둥 포함)'),
           ('BasePlate_Rear', 1, '하판 뒤 조각 (프로파일 칼라 2·배터리 크래들 1 포함)'),
           ('TopPlate_Front', 1, '윗판 앞 조각 (RM-X52 홀더 포함)'),
           ('TopPlate_Rear', 1, '윗판 뒤 조각 (프로파일 칼라 2·퍽 컵 12 포함)'),
           ('SideWall_L / SideWall_R', 2, '좌우 벽 (버팀벽 3개씩 포함)'),
           ('Lidar_Bracket', 1, 'TFmini Plus 브래킷'),
           ('Corner_Bracket_L / R', 2, '2020 코너 브래킷 (두께 5, 다리 30, 홈 키, M5x10 + T너트)'),
           ('Jetson_Clamp_RL / RR / FL / FR', 4, 'Jetson 코너 클램프'),
           ('RealSense_Bracket', 1, '팀원 RealSense D435 브래킷 (팀원 출력 파일 ../Assembly/RealSense_braket.3mf, 37.9 g)'),
           ('LidarMount_F / R', 2, 'LDS-03 볼트 고정 브래킷 (윗판 기존 나사 자리, M3x18)')]
for j, h in enumerate(['부품', '수량', '설명'], 1):
    c = s2.cell(pr + 1, j, h)
    c.font, c.fill, c.alignment, c.border = f_head, fill_head, center, border
for i, (n, q, d) in enumerate(printed):
    rr = pr + 2 + i
    for j, v in enumerate([n, q, d], 1):
        c = s2.cell(rr, j, v)
        c.font, c.border = f_norm, border
        c.alignment = center if j == 2 else wrap
for col, wdt in zip('ABCDE', [30, 10, 50, 14, 16]):
    s2.column_dimensions[col].width = wdt

# --- 모델 대조 ---
s3 = wb.create_sheet('모델 대조')
s3['A1'] = 'FreeCAD 모델 부품 수 ↔ BOM 수량'
s3['A1'].font = f_title
s3['A2'] = f'모델 수량 출처: build_report.json ({rep["generated"][:10]} 빌드) 의 verify.counts / verify.fastener_counts. 모델 수량은 입력값(파란 글씨)입니다.'
s3['A2'].font = f_note
fc, cn = rep['verify']['fastener_counts'], rep['verify']['counts']
pl = [p['name'] for p in rep['placement']]
cmp_rows = [('F01', 'M25x8_SHCS (모터 24 + 집게 카메라 4 + LDS-03 귀 4)', fc['M25x8_SHCS']), ('F02', 'M3x12_SHCS (벽·버팀벽)', fc['M3x12_SHCS']),
            ('F05', 'M5x20_SHCS (프로파일)', fc['M5x20_SHCS']), ('F06', 'M5x10_BHCS (코너 브래킷)', fc['M5x10_BHCS']),
            ('F07', 'PH_M3x8', fc['PH_M3x8']), ('F08', 'PH_M2x6 (TFmini)', fc['PH_M2x6']),
            ('F09', 'Standoff_M3 (하단 OpenCR)', fc['Standoff_M3']), ('F10', 'M25x6_SHCS (RM-X52 홀더)', fc['M25x6_SHCS']),
            ('F11', 'M25x14_SHCS (집게 카메라)', fc['M25x14_SHCS']), ('N03', 'M25_Nut (집게 카메라)', fc['M25_Nut']),
            ('F12', 'M2x3_SHCS (손목 롤 혼)', fc['M2x3_SHCS']), ('F13', 'M25x5_SHCS (RW-01 날개)', fc['M25x5_SHCS']),
            ('F14', 'M25x16_SHCS (RW-01 앞판)', fc['M25x16_SHCS']),
            ('F15', 'UNC14x38_SHCS (D435 1/4-20)', fc['UNC14x38_SHCS']), ('F16', 'M3x10_BHCS (RealSense 클램프)', fc['M3x10_BHCS']),
            ('F17', 'M3x18_SHCS (LDS-03 브래킷, 윗판)', fc['M3x18_SHCS']),
            ('N01', 'Insert_* (M3 열압입)', cn['insert']), ('S01', 'Profile_L / R', sum(n in ('Profile_L', 'Profile_R') for n in pl)),
            ('S02', 'Profile_Cross', int('Profile_Cross' in pl)),
            ('S04', 'Battery_Strap_*', sum(n.startswith('Battery_Strap') for n in pl)), ('E01', 'Motor_L1 ~ R3', cn['motor']),
            ('E02', 'OpenCR_Bottom / Top', cn['board']), ('E03', 'Jetson_Top', cn['jetson']), ('E04', 'TFmini_Front', cn['sensor']),
            ('E05', 'Battery_1 / 2', cn['battery']), ('E06', 'D435_Front / Rear', cn['camera']), ('E07', 'Arm_RMX52', cn['arm']),
            ('E08', 'GripperCam_UC684', cn['gripcam']), ('E09', 'Wrist_Roll_Motor', cn['rollmotor']), ('E10', 'LDS03_Front / Rear', cn['lidar']),
            ('T01', 'Wheel_L1 ~ R3 (사용자 STL)', cn['wheel']), ('T04', 'M2x3_SHCS_Wheel (바퀴 허브)', fc['M2x3_SHCS_Wheel'])]
assert sum(fc.values()) == sum(q for k, _, q in cmp_rows if k[0] == 'F' or k in ('N03', 'T04')), '모델 나사 종류가 대조표에 다 없음'
for j, h in enumerate(['No', '모델 객체', '모델 수량', 'BOM 수량', '일치'], 1):
    c = s3.cell(4, j, h)
    c.font, c.fill, c.alignment, c.border = f_head, fill_head, center, border
rngA = f'BOM!$A${r0}:$A${last}'
for i, (no, nm, q) in enumerate(cmp_rows):
    rr = 5 + i
    vals = [no, nm, q, f'=SUMIF({rngA},A{rr},{rngG})', f'=IF(C{rr}=D{rr},"일치","확인")']
    for j, v in enumerate(vals, 1):
        c = s3.cell(rr, j, v)
        c.font, c.border = f_norm, border
        c.alignment = wrap if j == 2 else center
    s3.cell(rr, 3).font = f_blue
er = 5 + len(cmp_rows)
s3.cell(er, 1, '전체').font = f_bold
s3.cell(er, 5, f'=IF(COUNTIF(E5:E{er - 1},"일치")={len(cmp_rows)},"모두 일치","확인 필요")').font = f_bold
s3.cell(er + 2, 1, '모델에 없는 구매품: N02·N04 T너트, W01·W02 와셔 (모델에서 생략), L01 ~ L08 배선·전원, T05 미정 항목, C01·C02 소모품.').font = f_note
for col, wdt in zip('ABCDE', [8, 30, 11, 11, 12]):
    s3.column_dimensions[col].width = wdt
from openpyxl.workbook.properties import CalcProperties
wb.calculation = CalcProperties(fullCalcOnLoad=True)
wb.save(OUT)
print('saved', OUT, 'rows', len(items), 'last row', last)
