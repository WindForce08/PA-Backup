"""Minimum clearance between robot parts (URDF collision geometry, surface-sampled) for poses and joint-space paths."""
import sys, os, json, numpy as np, xml.etree.ElementTree as ET
from scipy.spatial import cKDTree
URDF, PFX = sys.argv[1], sys.argv[2]
r = ET.parse(URDF).getroot()
def rpy(rr, p, y):
    cr, sr, cp, sp, cy, sy = np.cos(rr), np.sin(rr), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array([[cy*cp, cy*sp*sr - sy*cr, cy*sp*cr + sy*sr], [sy*cp, sy*sp*sr + cy*cr, sy*sp*cr - cy*sr], [-sp, cp*sr, cp*cr]])
def org(e):
    T = np.eye(4)
    if e is not None:
        T[:3, 3] = [float(v) for v in e.get('xyz', '0 0 0').split()]; T[:3, :3] = rpy(*[float(v) for v in e.get('rpy', '0 0 0').split()])
    return T
joints = {}
for j in r.findall('joint'):
    ax = j.find('axis'); mm = j.find('mimic')
    joints[j.find('child').get('link')] = dict(name=j.get('name'), type=j.get('type'), parent=j.find('parent').get('link'), T=org(j.find('origin')),
        axis=np.array([float(v) for v in (ax.get('xyz') if ax is not None else '1 0 0').split()]),
        mimic=None if mm is None else (mm.get('joint'), float(mm.get('multiplier', 1)), float(mm.get('offset', 0))))
def fk_all(q):
    cache = {'base_link': np.eye(4)}
    def fk(link):
        if link in cache: return cache[link]
        if link not in joints: cache[link] = np.linalg.inv(joints['base_link']['T']); return cache[link]
        j = joints[link]; T = fk(j['parent']) @ j['T']
        v = (q.get(j['mimic'][0], 0.0) * j['mimic'][1] + j['mimic'][2]) if j['mimic'] else q.get(j['name'], 0.0)
        M = np.eye(4)
        if j['type'] in ('revolute', 'continuous'):
            a = j['axis'] / np.linalg.norm(j['axis']); K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
            M[:3, :3] = np.eye(3) + np.sin(v) * K + (1 - np.cos(v)) * K @ K
        elif j['type'] == 'prismatic': M[:3, 3] = j['axis'] * v
        cache[link] = T @ M; return cache[link]
    return {L.get('name'): fk(L.get('name')) for L in r.findall('link')}
def resolve(fn):
    if fn.startswith('package://'):
        pkg, rest = fn[10:].split('/', 1); return os.path.join(PFX, 'share', pkg, rest)
    return fn[7:] if fn.startswith('file://') else fn
def tris(path):
    if path.lower().endswith('.obj'):
        V, F = [], []
        for l in open(path, errors='ignore'):
            if l.startswith('v '): V.append([float(t) for t in l.split()[1:4]])
            elif l.startswith('f '):
                idx = [int(t.split('/')[0]) for t in l.split()[1:]]; idx = [i - 1 if i > 0 else len(V) + i for i in idx]
                F += [[idx[0], idx[k], idx[k + 1]] for k in range(1, len(idx) - 1)]
        V = np.array(V); return V[np.array(F)]
    b = open(path, 'rb').read()
    if b[:5] == b'solid' and b'facet' in b[:400]:
        P = np.array([[float(t) for t in l.split()[1:4]] for l in b.decode(errors='ignore').splitlines() if l.strip().startswith('vertex')]); return P.reshape(-1, 3, 3)
    n = int.from_bytes(b[80:84], 'little'); a = np.frombuffer(b[84:84 + n * 50], dtype=np.dtype([('n', '<3f4'), ('v', '<9f4'), ('a', '<u2')]))
    return a['v'].reshape(-1, 3, 3).astype(float)
rng = np.random.default_rng(0)
def sample(T3, step=0.003):
    a, b, c = T3[:, 0], T3[:, 1], T3[:, 2]; area = 0.5 * np.linalg.norm(np.cross(b - a, c - a), axis=1)
    n = np.maximum(1, np.ceil(area / step**2)).astype(int); n = np.minimum(n, 400)
    idx = np.repeat(np.arange(len(T3)), n); u, v = rng.random((2, len(idx)))
    m = u + v > 1; u[m], v[m] = 1 - u[m], 1 - v[m]
    P = a[idx] + u[:, None] * (b[idx] - a[idx]) + v[:, None] * (c[idx] - a[idx])
    return np.concatenate([P, T3.reshape(-1, 3)])
def prim(g):
    b_, c_ = g.find('box'), g.find('cylinder')
    if b_ is not None:
        h = np.array([float(v) for v in b_.get('size').split()]) / 2
        P = (rng.random((4000, 3)) * 2 - 1) * h; k = rng.integers(0, 3, 4000); P[np.arange(4000), k] = np.sign(P[np.arange(4000), k]) * h[k]; return P
    if c_ is not None:
        rr, ll = float(c_.get('radius')), float(c_.get('length')); t = rng.random(3000) * 2 * np.pi; z = (rng.random(3000) - 0.5) * ll
        side = np.stack([rr * np.cos(t), rr * np.sin(t), z], 1); rad = np.sqrt(rng.random(1000)) * rr; t2 = rng.random(1000) * 2 * np.pi
        cap = np.stack([rad * np.cos(t2), rad * np.sin(t2), np.where(rng.random(1000) > 0.5, ll / 2, -ll / 2)], 1); return np.concatenate([side, cap])
    s_ = g.find('sphere')
    if s_ is not None:
        v = rng.normal(size=(2000, 3)); return v / np.linalg.norm(v, axis=1)[:, None] * float(s_.get('radius'))
    return None
geo = {}   # link -> points in link frame (collision elements)
for L in r.findall('link'):
    pts = []
    for e in L.findall('collision'):
        g = e.find('geometry'); To = org(e.find('origin')); m = g.find('mesh')
        if m is not None:
            sc = np.array([float(v) for v in m.get('scale', '1 1 1').split()]); P = sample(tris(resolve(m.get('filename'))) * sc)
        else: P = prim(g)
        if P is None: continue
        pts.append(P @ To[:3, :3].T + To[:3, 3])
    if pts: geo[L.get('name')] = np.concatenate(pts)
STATIC = ['base_link', 'base_scan', 'wheel_left_link', 'wheel_right_link', 'caster_back_left_link', 'caster_back_right_link', 'link1']
MOVING = [l for l in ['link2', 'link3', 'link4', 'link5', 'wrist_bracket', 'camera_link', 'camera_bottom_screw_frame', 'gripper_left_link', 'gripper_right_link',
                      'gripper_crank_link', 'gripper_left_rod_link', 'gripper_right_rod_link'] if l in geo]
ADJ = {frozenset(p) for p in [('link1', 'link2'), ('link2', 'link3'), ('link3', 'link4'), ('link4', 'link5')]}
for l in MOVING:   # anything rigidly on link5 is adjacent to link5 and link4 joint
    if l not in ('link2', 'link3', 'link4', 'link5'): ADJ |= {frozenset((l, 'link5')), frozenset((l, 'link4'))}
for a in ('wrist_bracket', 'camera_link', 'camera_bottom_screw_frame', 'gripper_left_link', 'gripper_right_link', 'gripper_crank_link', 'gripper_left_rod_link', 'gripper_right_rod_link'):
    for b in ('wrist_bracket', 'camera_link', 'camera_bottom_screw_frame', 'gripper_left_link', 'gripper_right_link', 'gripper_crank_link', 'gripper_left_rod_link', 'gripper_right_rod_link'):
        if a != b: ADJ.add(frozenset((a, b)))
PAIRS = sorted({tuple(sorted((a, b))) for a in MOVING for b in MOVING + STATIC if a != b and frozenset((a, b)) not in ADJ})
FLOOR_Z = fk_all({})['base_footprint'][2, 3]
NAMES = ['joint1', 'joint2', 'joint3', 'joint4']
def check(qv, grip=-0.003):
    q = dict(zip(NAMES, qv)); q['gripper_left_joint'] = grip; T = fk_all(q)
    W = {l: geo[l] @ T[l][:3, :3].T + T[l][:3, 3] for l in geo}
    trees = {}
    res = {}
    for a, b in PAIRS:
        if b not in trees: trees[b] = cKDTree(W[b])
        d, _ = trees[b].query(W[a], k=1); res[(a, b)] = float(d.min())
    floor = min(float(W[l][:, 2].min()) for l in MOVING) - FLOOR_Z
    return res, floor
def report(tag, path):
    worst = {}; fl = 9
    for qv in path:
        res, floor = check(qv); fl = min(fl, floor)
        for k, v in res.items(): worst[k] = min(worst.get(k, 9), v)
    s = sorted(worst.items(), key=lambda kv: kv[1])[:6]
    print('%-34s floor %.3f | ' % (tag, fl) + ' | '.join('%s-%s %.3f' % (a, b, v) for (a, b), v in s))
REST = [0.0, -2.05, 1.50, 0.62]; OLD = [0.0, -1.0, 0.7, 0.3]; NEW = [0.0, -0.446, -1.072, 1.985]; OBS_OLD = [0.0, -0.446, -1.072, 1.252]
line = lambda a, b, n=60: [np.array(a) + (np.array(b) - np.array(a)) * s for s in np.linspace(0, 1, n)]
print('pairs checked:', len(PAIRS), ' floor z in base_link %.3f' % FLOOR_Z, ' (min distance in m; < 0.005 treat as contact)')
report('pose OLD ready', [OLD]); report('pose NEW ready', [NEW]); report('pose REST', [REST]); report('pose observe j4=1.252', [OBS_OLD])
report('path OLD ready <-> REST (real, ok)', line(OLD, REST)); report('path NEW ready <-> REST', line(NEW, REST)); report('path OLD ready <-> NEW ready', line(OLD, NEW))
# fold path the driver uses at deactivate if far from both: current -> ready -> rest (ready = NEW)
