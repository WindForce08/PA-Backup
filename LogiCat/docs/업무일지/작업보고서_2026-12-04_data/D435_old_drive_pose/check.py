import json, numpy as np
meta = json.load(open('meta.json')); k = meta['info']['k']; fx, fy, cx, cy = k[0], k[4], k[2], k[5]
dep = np.load('depth.npy').astype(float) / 1000.0; H, W = dep.shape
T = np.load('cam_T_measured.npy'); Rm, c = T[:3, :3], T[:3, 3]
vv, uu = np.mgrid[0:H, 0:W]
X = (uu - cx) / fx * dep; Y = (vv - cy) / fy * dep; P = np.stack([X, Y, dep], -1)
valid = dep > 0
# 1) URDF-predicted floor depth vs measured
d = np.stack([(uu - cx) / fx, (vv - cy) / fy, np.ones_like(uu, float)], -1) @ Rm.T
pred = -c[2] / d[..., 2]
ratio = np.where(valid, dep / pred, np.nan)
floorish = valid & (np.abs(ratio - 1) < 0.05)
print('pixels within 5%% of predicted floor depth: %.1f%% of image' % (100 * floorish.mean()))
# 2) RANSAC plane on the measured cloud, keep the plane closest to the predicted floor normal
up_cam = Rm.T @ np.array([0, 0, 1.0])            # floor normal (up) in the optical frame by URDF
pts = P[valid & (dep < 3.0)][::7]; rng = np.random.default_rng(0); best = None
for _ in range(3000):
    a, b, e = pts[rng.choice(len(pts), 3, replace=False)]
    n = np.cross(b - a, e - a); nn = np.linalg.norm(n)
    if nn < 1e-9: continue
    n /= nn
    if n @ up_cam < 0: n = -n
    if np.degrees(np.arccos(np.clip(n @ up_cam, -1, 1))) > 15: continue
    dist = (pts - a) @ n; inl = np.abs(dist) < 0.01
    if best is None or inl.sum() > best[0]: best = (inl.sum(), n, a)
cnt, n, a = best
inl = np.abs((pts - a) @ n) < 0.01; q = pts[inl]
m = q.mean(0); _, _, vt = np.linalg.svd(q - m); n = vt[2] if vt[2] @ up_cam > 0 else -vt[2]
h = -(n @ (np.zeros(3) - m)) * -1
h = abs(n @ m)
pitch_meas = np.degrees(np.arcsin(np.clip(n @ np.array([0, 0, 1.0]) * -1, -1, 1)))
print('RANSAC floor plane: %d inliers (%.1f%% of sampled), camera height %.3f m, optical axis %.1f deg below the floor plane'
      % (inl.sum(), 100 * inl.mean(), h, np.degrees(np.arcsin(-np.array([0, 0, 1.0]) @ n))))
print('URDF (measured joints): camera height %.3f m, axis %.1f deg below horizontal; normal angle URDF vs depth %.2f deg'
      % (c[2], np.degrees(np.arcsin(-(Rm @ [0, 0, 1.0])[2])), np.degrees(np.arccos(np.clip(n @ up_cam, -1, 1)))))
# 3) robot's own parts in view: valid depth closer than 0.15 m, or invalid in the lower-right block
own = valid & (dep < 0.15)
print('pixels nearer than 0.15 m (gripper etc.): %.1f%% of image; invalid depth: %.1f%%' % (100 * own.mean(), 100 * (~valid).mean()))
cols = np.where(own.any(0))[0]; rows = np.where(own.any(1))[0]
if len(cols): print('  near block columns %d-%d, rows %d-%d' % (cols.min(), cols.max(), rows.min(), rows.max()))
import cv2
img = cv2.imread('color.png'); ov = img.copy()
ov[floorish] = (0.5 * ov[floorish] + [0, 127, 0]).astype(np.uint8); ov[own] = (0.5 * ov[own] + [0, 0, 127]).astype(np.uint8)
cv2.imwrite('check_overlay.png', ov)
