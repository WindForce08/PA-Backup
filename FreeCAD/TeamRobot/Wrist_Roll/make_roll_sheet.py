#!/usr/bin/env python3
"""make_wrist_roll.py 그림 (img/) + build_report.json -> 여백 자르기, 한글 제목·범례 -> preview_wrist_roll.png (PIL)"""
import json
import os
import sys
from PIL import Image, ImageChops, ImageDraw, ImageFont

sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__))
IMG = os.path.join(HERE, 'img')
FB, FR = '/usr/share/fonts/truetype/nanum/NanumSquareB.ttf', '/usr/share/fonts/truetype/nanum/NanumSquareR.ttf'
rep = json.load(open(os.path.join(HERE, 'build_report.json'), encoding='utf-8'))


def font(sz, bold=False):
    return ImageFont.truetype(FB if bold else FR, sz)


def crop(path, margin=20):
    im = Image.open(path).convert('RGB')
    bb = ImageChops.difference(im, Image.new('RGB', im.size, (255, 255, 255))).getbbox()
    return im.crop((max(bb[0] - margin, 0), max(bb[1] - margin, 0), min(bb[2] + margin, im.width), min(bb[3] + margin, im.height))) if bb else im


def panel(name, w, h, title, sub=None):
    top = 70 if sub else 44
    im = crop(os.path.join(IMG, name))
    s = min(w / im.width, (h - top) / im.height)
    im = im.resize((max(1, int(im.width * s)), max(1, int(im.height * s))), Image.LANCZOS)
    c = Image.new('RGB', (w, h), (255, 255, 255))
    d = ImageDraw.Draw(c)
    d.text((14, 8), title, font=font(26, True), fill=(20, 24, 28))
    if sub:
        d.text((14, 40), sub, font=font(19), fill=(90, 98, 108))
    c.paste(im, ((w - im.width) // 2, top + (h - top - im.height) // 2))
    return c


LEG = [((51, 115, 217), 'FR12_H104 (J4 모터 축의 브래킷, 그대로)'), ((31, 31, 36), '추가 롤 모터 XM430-W350-T'),
       ((242, 128, 20), 'RW-01 롤 컵 브래킷 (커넥터 창 추가)'), ((153, 158, 168), '집게 (RM-X52 원래 부품, 앞으로 이동)'),
       ((250, 199, 51), '집게 카메라 브래킷 (같이 이동)'), ((77, 179, 242), '롤 모터 TTL 플러그 공간 / 빨간 선 = 롤 축')]


def legend(w):
    c = Image.new('RGB', (w, 84), (247, 248, 250))
    d = ImageDraw.Draw(c)
    for i, (rgb, txt) in enumerate(LEG):
        x, y = 16 + (i % 3) * (w // 3), 10 + (i // 3) * 34
        d.rectangle((x, y + 4, x + 22, y + 26), fill=rgb, outline=(80, 80, 80))
        d.text((x + 32, y + 3), txt, font=font(19), fill=(30, 34, 38))
    return c


W = 2400
al, j4, yaw, ms, rl, win, tip = rep['align'], rep['j4'], rep['yaw'], rep['mass'], rep['roll'], rep['window'], rep['tip']
eng = rep['engagement']
rows = []
t = Image.new('RGB', (W, 120), (255, 255, 255))
d = ImageDraw.Draw(t)
d.text((20, 14), f'RM-X52 손목 롤 (XM430-W350-T + RW-01 롤 컵 브래킷)  {"검사 통과" if not rep.get("fails") else "확인 필요"}', font=font(40, True),
       fill=(20, 24, 28))
d.text((20, 70), f'J4 → FR12_H104 → [M2x3 x8] 롤 모터 혼 → 몸통을 RW-01 이 감쌈 [M2.5x5 x8] → RW-01 앞판 [M2.5x16 x4] → 집게 (+{tip["new"] - tip["old"]:.0f} mm). '
       f'만든 시각 {rep["generated"]}', font=font(22), fill=(70, 78, 88))
rows += [t, legend(W)]
r = Image.new('RGB', (W, 760), (255, 255, 255))
r.paste(panel('01a_side_before.png', W // 2, 760, '1. 지금 (롤 없음)', '오른쪽에서 본 팔 (홈 자세)'), (0, 0))
r.paste(panel('01b_side_after.png', W // 2, 760, f'2. 롤 추가 (집게 +{tip["new"] - tip["old"]:.0f} mm 앞)', '빨간 선 = 롤 축 (집게 축 Y 210.5, Z 0)'), (W // 2, 0))
rows.append(r)
r = Image.new('RGB', (W, 820), (255, 255, 255))
r.paste(panel('02a_wrist_iso_front.png', W // 2, 820, '3. 손목 (앞 오른쪽 위)', '날개 창으로 롤 모터 커넥터가 보임'), (0, 0))
r.paste(panel('03_exploded_iso.png', W // 2, 820, '4. 분해도', 'FR12_H104 | 롤 모터 | RW-01 | 집게·카메라'), (W // 2, 0))
rows.append(r)
r = Image.new('RGB', (W, 700), (255, 255, 255))
for i, deg in enumerate((0, 90, 180)):
    r.paste(panel(f'04_roll_{deg:03d}.png', W // 3, 700, f'{5 + i}. 롤 {deg}°', '롤 모터 몸통부터 앞이 돎' if i == 0 else None), (i * (W // 3), 0))
rows.append(r)
r = Image.new('RGB', (W, 760), (255, 255, 255))
r.paste(panel('05b_window_iso.png', W // 3, 760, '8. 커넥터 창과 플러그 공간', f'창 X {win["box"][0]:.1f}~{win["box"][1]:.1f}, Y {win["box"][2]:.1f}~{win["box"][3]:.1f}'), (0, 0))
r.paste(panel('06a_rw01_iso_back.png', W // 3, 760, '9. RW-01 (창 추가)', '뒤 왼쪽 위에서'), (W // 3, 0))
tx = Image.new('RGB', (W - 2 * (W // 3), 760), (247, 248, 250))
d = ImageDraw.Draw(tx)
eg = lambda g: sorted({v['sampled'] for k, v in eng.items() if g in k})
lines = [('검사 결과', True),
         (f'· RW-01 재구성: STL 꼭짓점 거리 최대 {rep["rw01_rebuild"]["max_vertex_dist"]:.3f} mm', False),
         (f'· 구멍 정렬 차이: 날개 {al["rw_side_vs_roll_taps"]:.3f}, 혼 {al["roll_horn_vs_fr_pcd"]:.3f}, 앞판 {al["rw_back_vs_grip_rear"]:.3f} mm', False),
         (f'· 나사 물림: 혼 M2 {eg("Horn")}, 날개 M2.5 {eg("Roll_R") + eg("Roll_L")}, 앞판 M2.5 {eg("Back")} mm', False),
         (f'· 간섭 0, 플러그 공간 비어 있음, 롤 360° {"자유" if not rl["hits"] else "닿음"}', False),
         (f'· J4 위/아래 첫 접촉: 지금 {j4["지금 (롤 없음)"]["up"]}/{j4["지금 (롤 없음)"]["down"]}°, '
          f'롤 0° {j4["롤 0°"]["up"]}/{j4["롤 0°"]["down"]}°, 90° {j4["롤 90°"]["up"]}/{j4["롤 90°"]["down"]}°', False),
         (f'  180° {j4["롤 180°"]["up"]}/{j4["롤 180°"]["down"]}° (270° 는 90° 와 대칭)', False),
         (f'· 차체 요 회전 ±{yaw["old"]:g}° → ±{yaw["roll0"]:g}° (롤 90°: ±{yaw["roll90"]:g}°)', False),
         (f'· J4 앞 질량 {ms["before"]:.0f} → {ms["after"]:.0f} g, J4 정적 부하 {ms["M_before"]:.2f} → {ms["M_after"]:.2f} N·m', False),
         ('주의', True),
         ('· 롤 모터 몸통이 돌아 케이블이 꼬임 → 롤 범위를 소프트웨어로 제한', False),
         ('· 혼 M2 는 x3 (x4 면 끝이 도는 케이스에 닿음)', False)]
y = 18
for s_, b in lines:
    d.text((18, y), s_, font=font(24 if b else 20, b), fill=(20, 24, 28) if b else (40, 46, 54))
    y += 46 if b else 38
r.paste(tx, (2 * (W // 3), 0))
rows.append(r)
sheet = Image.new('RGB', (W, sum(x.height for x in rows)), (255, 255, 255))
y = 0
for x in rows:
    sheet.paste(x, (0, y))
    y += x.height
out = os.path.join(HERE, 'preview_wrist_roll.png')
sheet.save(out)
print('saved', out, sheet.size)
