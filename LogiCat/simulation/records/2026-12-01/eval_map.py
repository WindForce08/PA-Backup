"""Compare a saved map (pgm/yaml) with the isaac_room boxes, using the map->world transform from drive_route.py."""
import json, math, sys
import numpy as np, yaml
BOXES = [((-2, 0), (.1, 4)), ((2, 0), (.1, 4)), ((0, 2), (4, .1)), ((0, -2), (4, .1)), ((1, .4), (.4, .3))]
meta = yaml.safe_load(open(sys.argv[1])); T = json.load(open(sys.argv[2]))
raw = open(sys.argv[1].replace('.yaml', '.pgm'), 'rb').read()
parts = raw.split(maxsplit=4); w, h = int(parts[1]), int(parts[2])
img = np.frombuffer(parts[4][-w*h:], np.uint8).reshape(h, w)
res, (ox, oy, _) = meta['resolution'], meta['origin']
rows, cols = np.nonzero(img == 0)  # trinary: 0 occupied, 254 free, 205 unknown
mx = ox + (cols + 0.5) * res; my = oy + (h - 1 - rows + 0.5) * res
c, s = math.cos(T['yaw']), math.sin(T['yaw'])
wx = T['tx'] + c*mx - s*my; wy = T['ty'] + s*mx + c*my
def dist(px, py):
    best = np.full(px.shape, np.inf)
    for (cx, cy), (sx, sy) in BOXES:
        dx = np.maximum(np.abs(px-cx)-sx/2, 0); dy = np.maximum(np.abs(py-cy)-sy/2, 0)
        best = np.minimum(best, np.hypot(dx, dy))
    return best
d = dist(wx, wy)
print(f'occupied cells {len(d)}, distance to true surfaces: median {np.median(d)*100:.1f} cm, 95% {np.percentile(d,95)*100:.1f} cm, '
      f'max {d.max()*100:.1f} cm, within 5 cm {np.mean(d<.05)*100:.1f}%')
# coverage: sample the visible faces every 2.5 cm
faces = []
for v in np.arange(-1.95, 1.95, .025):
    faces += [(1.95, v), (-1.95, v), (v, 1.95), (v, -1.95)]
for v in np.arange(.8, 1.2, .025): faces += [(v, .25), (v, .55)]
for v in np.arange(.25, .55, .025): faces += [(.8, v), (1.2, v)]
faces = np.array(faces)
from math import inf
occ = np.stack([wx, wy], 1)
near = [np.min(np.hypot(occ[:,0]-fx, occ[:,1]-fy)) <= .075 for fx, fy in faces]
print(f'true wall/block faces covered by an occupied cell within 7.5 cm: {np.mean(near)*100:.1f}% of {len(faces)} samples')
free = np.sum(img == 254) * res * res
print(f'free area {free:.2f} m2 (room interior {3.9*3.9 - .4*.3:.2f} m2 minus robot-unreachable nothing)')
