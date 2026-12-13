#!/usr/bin/env python3
"""저장된 지도(pgm+yaml)를 미터 눈금 PNG로 그린다 — 2026-12-10. ROS 불필요.
  python3 map_static_png.py MAP.yaml OUT.png [--mark '이름:x,y,yaw' ...]"""
import argparse, math, os
import matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt, numpy as np, yaml
from PIL import Image
plt.rcParams['font.family'] = ['NanumGothic', 'Noto Sans CJK KR', 'DejaVu Sans']
ap = argparse.ArgumentParser(); ap.add_argument('map'); ap.add_argument('out'); ap.add_argument('--mark', nargs='*', default=[])
a = ap.parse_args()
m = yaml.safe_load(open(a.map)); img = np.array(Image.open(os.path.join(os.path.dirname(a.map), m['image'])))
res = m['resolution']; ox, oy = m['origin'][:2]; h, w = img.shape
ext = [ox, ox + w * res, oy, oy + h * res]
fig, ax = plt.subplots(figsize=(9, 9 * h / w + 0.5))
ax.imshow(img, cmap='gray', extent=ext, vmin=0, vmax=255)
ax.plot(0, 0, 'g+', ms=16, mew=2); ax.annotate('원점(0,0)', (0, 0), xytext=(4, 4), textcoords='offset points', color='g')
colors = {'V': 'tab:blue', 'B': 'tab:orange', 'S': 'tab:red', 'O': 'tab:purple'}
for s in a.mark:
    name, xyz = s.split(':'); v = [float(t) for t in xyz.split(',')]
    c = colors.get(name[0], 'k'); ax.plot(v[0], v[1], 'o', color=c, ms=7)
    if len(v) > 2:
        r = math.radians(v[2]); ax.arrow(v[0], v[1], 0.15 * math.cos(r), 0.15 * math.sin(r), width=0.012, color=c, length_includes_head=True)
    ax.annotate(name, (v[0], v[1]), xytext=(6, -12), textcoords='offset points', color=c, fontsize=10, weight='bold')
ax.set_xticks(np.arange(math.floor(ext[0] * 2) / 2, ext[1] + 0.01, 0.5)); ax.set_yticks(np.arange(math.floor(ext[2] * 2) / 2, ext[3] + 0.01, 0.5))
ax.grid(alpha=0.3); ax.set_xlabel('x [m] (map)'); ax.set_ylabel('y [m]')
ax.set_title(f"{os.path.basename(a.map)}  해상도 {res} m, 크기 {w*res:.2f} x {h*res:.2f} m")
fig.tight_layout(); fig.savefig(a.out, dpi=110); print('저장', a.out)
