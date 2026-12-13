"""Floor coverage of the wrist D435 in the drive pose: URDF pose vs the floor plane measured from depth, with the gripper mask."""
import json, numpy as np, cv2
meta = json.load(open('meta.json')); k = meta['info']['k']; fx, fy, cx, cy = k[0], k[4], k[2], k[5]
dep = np.load('depth.npy').astype(float) / 1000.0; H, W = dep.shape
mask = np.load('finger_mask.npy')
T = np.load('cam_T_measured.npy'); Rm, c = T[:3, :3], T[:3, 3]
vv, uu = np.mgrid[0:H, 0:W]
rays = np.stack([(uu - cx) / fx, (vv - cy) / fy, np.ones((H, W))], -1)
# measured plane (same RANSAC + SVD as check.py)
P = rays * dep[..., None]; valid = dep > 0
up_u = Rm.T @ [0, 0, 1.0]
pts = P[valid & (dep < 3.0) & ~mask][::7]; rng = np.random.default_rng(0); best = None
for _ in range(3000):
    a, b, e = pts[rng.choice(len(pts), 3, replace=False)]
    n = np.cross(b - a, e - a); nn = np.linalg.norm(n)
    if nn < 1e-9: continue
    n /= nn; n = n if n @ up_u > 0 else -n
    if np.degrees(np.arccos(np.clip(n @ up_u, -1, 1))) > 15: continue
    inl = np.abs((pts - a) @ n) < 0.01
    if best is None or inl.sum() > best[0]: best = (inl.sum(), n, a)
_, n, a = best; q = pts[np.abs((pts - a) @ n) < 0.01]; m = q.mean(0)
n = np.linalg.svd(q - m)[2][2]; n = n if n @ up_u > 0 else -n; h = abs(n @ m)
# corrected pose: rotate the optical frame so its floor normal is n, keep URDF x, y, yaw; height from the plane
v = np.cross(n, up_u); s = np.linalg.norm(v); cth = n @ up_u
K = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
A = np.eye(3) + K + K @ K * ((1 - cth) / s**2)          # A @ n = up_u
poses = {'URDF': (Rm, c), 'depth plane': (Rm @ A, np.array([c[0], c[1], h]))}
out = {}; pts_all = {}
for name, (R, cc) in poses.items():
    D = rays @ R.T; ok = D[..., 2] < 0
    t = np.where(ok, -cc[2] / np.where(ok, D[..., 2], -1), np.nan)
    G = cc + t[..., None] * D                              # floor hit per pixel
    rng_ = t * np.linalg.norm(D, axis=-1)                  # slant range
    axis = R @ [0, 0, 1.0]
    r = dict(cam_height=round(float(cc[2]), 3), pitch_down_deg=round(float(np.degrees(np.arcsin(-axis[2]))), 1),
             near_x_centre=round(float(G[H - 1, int(cx), 0]), 3), centre_hit_x=round(float(G[int(cy), int(cx), 0]), 3),
             far_x_top_row=round(float(G[0, int(cx), 0]), 3))
    for lo, hi in ((0.35, 0.6), (0.6, 1.0), (0.35, 1.0)):
        for tag, sel in (('', ok), ('_free', ok & ~mask)):
            b = sel & (rng_ >= lo) & (rng_ <= hi)
            g = np.unique(np.round(G[b, :2] / 0.01).astype(int), axis=0)
            r[f'band{lo}-{hi}{tag}_m2'] = round(len(g) * 1e-4, 3)
        b = ok & (rng_ >= lo) & (rng_ <= hi); r[f'band{lo}-{hi}_x'] = [round(float(G[b, 0].min()), 3), round(float(G[b, 0].max()), 3)] if b.any() else None
    gm = np.unique(np.round(G[ok & mask, :2] / 0.01).astype(int), axis=0); r['gripper_hides_m2'] = round(len(gm) * 1e-4, 3)
    r['gripper_hides_x'] = [round(float(G[ok & mask, 0].min()), 3), round(float(G[ok & mask, 0].max()), 3)]
    for x0 in (0.1, 0.2, 0.3, 0.4, 0.5, 0.6):
        s_ = ok & (np.abs(G[..., 0] - x0) < 0.004)
        r[f'width_x{x0}'] = round(float(np.ptp(G[s_, 1])), 3) if s_.any() else None
    out[name] = r; pts_all[name] = (G, ok)
out['plane'] = dict(normal_diff_deg=round(float(np.degrees(np.arccos(np.clip(n @ up_u, -1, 1)))), 2))
# predicted depth (optical z) along column 160 for both poses vs measured
col = {}
for vrow in (40, 120, 200, 280, 360):
    w = dep[vrow - 2:vrow + 3, 158:163]; meas = float(np.median(w[w > 0]))
    pr = {nm: float(-cc[2] / (R @ rays[vrow, 160])[2]) for nm, (R, cc) in poses.items()}
    col[vrow] = dict(measured=round(meas, 3), urdf=round(pr['URDF'], 3), plane=round(pr['depth plane'], 3))
out['column_u160_depth'] = col
print(json.dumps(out, indent=1, ensure_ascii=False)); json.dump(out, open('coverage_out.json', 'w'), indent=1, ensure_ascii=False)
# top-down figure: 1 px = 5 mm, x forward up, y left left
S = 300; X0, X1, Y0, Y1 = -0.25, 0.85, -0.55, 0.55
img = np.full((int((X1 - X0) * S), int((Y1 - Y0) * S), 3), 255, np.uint8)
def px(x, y): return int((Y1 - y) * S), int((X1 - x) * S)
G, ok = pts_all['URDF']
for (sel, col_) in ((ok & ~mask, (215, 190, 150)), (ok & mask, (60, 60, 200))):
    for x, y in G[sel][::3, :2]:
        if X0 < x < X1 and Y0 < y < Y1: cv2.circle(img, px(x, y), 1, col_, -1)
G2, ok2 = pts_all['depth plane']
hull = cv2.convexHull(np.array([px(*p) for p in G2[ok2][:, :2] if X0 < p[0] < X1 and Y0 < p[1] < Y1], np.int32))
cv2.polylines(img, [hull], True, (0, 120, 0), 2)
fp = [(-0.210, -0.158), (0.100, -0.158), (0.100, 0.158), (-0.210, 0.158)]
cv2.polylines(img, [np.array([px(*p) for p in fp], np.int32)], True, (0, 0, 0), 2)
for xg in np.arange(0, 0.9, 0.1):
    cv2.line(img, px(xg, Y0), px(xg, Y1), (210, 210, 210), 1); cv2.putText(img, f'{xg:.1f}', (4, px(xg, 0)[1] - 3), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (90, 90, 90), 1)
cv2.putText(img, 'blue=URDF  red=gripper  green=depth plane  black=footprint', (8, img.shape[0] - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 1)
cv2.imwrite('floor_view_measured.png', img)
