"""Floor area seen by the wrist D435 colour camera in a given arm pose (URDF forward kinematics)."""
import json, sys
import numpy as np
import xml.etree.ElementTree as ET
import xacro
from ament_index_python.packages import get_package_share_directory as share

model = '/home/pa31/GIT/LogiCat/src/turtlebot3_manipulation_description/urdf/turtlebot3_manipulation.urdf.xacro'
root = ET.parse('src.urdf').getroot()
J = {}
for j in root.findall('joint'):
    o = j.find('origin'); a = j.find('axis')
    J[j.find('child').get('link')] = dict(
        name=j.get('name'), type=j.get('type'), parent=j.find('parent').get('link'),
        xyz=np.array([float(v) for v in (o.get('xyz', '0 0 0') if o is not None else '0 0 0').split()]),
        rpy=np.array([float(v) for v in (o.get('rpy', '0 0 0') if o is not None else '0 0 0').split()]),
        axis=np.array([float(v) for v in (a.get('xyz') if a is not None else '1 0 0').split()]))

def rpy_m(r, p, y):
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array([[cy*cp, cy*sp*sr - sy*cr, cy*sp*cr + sy*sr], [sy*cp, sy*sp*sr + cy*cr, sy*sp*cr - cy*sr], [-sp, cp*sr, cp*cr]])

def axis_m(ax, q):
    ax = ax / np.linalg.norm(ax); K = np.array([[0, -ax[2], ax[1]], [ax[2], 0, -ax[0]], [-ax[1], ax[0], 0]])
    return np.eye(3) + np.sin(q) * K + (1 - np.cos(q)) * K @ K

def fk(link, q, base='base_footprint'):
    T = np.eye(4)
    while link != base:
        j = J[link]; A = np.eye(4); A[:3, :3] = rpy_m(*j['rpy']); A[:3, 3] = j['xyz']
        if j['type'] in ('revolute', 'continuous'):
            M = np.eye(4); M[:3, :3] = axis_m(j['axis'], q.get(j['name'], 0.0)); A = A @ M
        elif j['type'] == 'prismatic':
            M = np.eye(4); M[:3, 3] = j['axis'] * q.get(j['name'], 0.0); A = A @ M
        T = A @ T; link = j['parent']
    return T

def quat_m(x, y, z, w):
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)], [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)], [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])
T_OPT = np.eye(4); T_OPT[:3, :3] = quat_m(-0.501, 0.501, -0.496, 0.502); T_OPT[:3, 3] = [0.0, 0.015, 0.0]   # live TF camera_link -> camera_color_optical_frame
T_OPT[:3, :3], _ = np.linalg.qr(T_OPT[:3, :3]) if False else (T_OPT[:3, :3], None)
def cam(q): return fk('camera_link', q) @ T_OPT
meta = json.load(open('meta.json'))
k = meta['info']['k']; fx, fy, cx, cy = k[0], k[4], k[2], k[5]; W, H = meta['info']['w'], meta['info']['h']
poses = {'nominal drive_pose': {'joint1': 0.0, 'joint2': -0.446, 'joint3': -1.072, 'joint4': 1.985},
         'measured now': {n: meta['js'][n] for n in ('joint1', 'joint2', 'joint3', 'joint4')}}
R_MIN, R_MAX = float(sys.argv[1]) if len(sys.argv) > 1 else 0.35, float(sys.argv[2]) if len(sys.argv) > 2 else 1.0
res = {}
for name, q in poses.items():
    T = cam(q); c = T[:3, 3]; Rm = T[:3, :3]
    def ray(u, v):
        d = Rm @ np.array([(u - cx) / fx, (v - cy) / fy, 1.0]); return d / np.linalg.norm(d)
    def hit(u, v):
        d = ray(u, v)
        if d[2] >= -1e-9: return None
        return c + (-c[2] / d[2]) * d
    axis = ray(cx, cy); pitch = np.degrees(np.arcsin(-axis[2]))
    hc = hit(cx, cy); hb = hit(cx, H - 1); hbl, hbr = hit(0, H - 1), hit(W - 1, H - 1)
    # horizon row: where the ray is horizontal (centre column)
    vs = np.arange(H); dz = np.array([ray(cx, v)[2] for v in vs]); horizon = vs[np.argmax(dz < 0)] if (dz < 0).any() else None
    # floor grid of every 4th pixel -> ground points, keep within range band (distance from camera foot on floor)
    uu, vv = np.meshgrid(np.arange(0, W, 4), np.arange(0, H, 4))
    D = (Rm @ np.stack([(uu - cx) / fx, (vv - cy) / fy, np.ones_like(uu, float)]).reshape(3, -1)).T
    ok = D[:, 2] < 0; P = c + (-c[2] / D[ok, 2])[:, None] * D[ok]
    rng = np.linalg.norm(P - c, axis=1)       # slant range = what depth/detection range limits
    band = (rng >= R_MIN) & (rng <= R_MAX)
    res[name] = dict(cam_xyz=c.round(4).tolist(), pitch_down_deg=round(pitch, 1), yaw_deg=round(np.degrees(np.arctan2(axis[1], axis[0])), 1),
                     centre_hit=None if hc is None else hc[:2].round(3).tolist(), bottom_centre_hit=hb[:2].round(3).tolist(),
                     bottom_left=hbl[:2].round(3).tolist(), bottom_right=hbr[:2].round(3).tolist(), horizon_row=None if horizon is None else int(horizon),
                     floor_fraction_of_image=round(ok.mean(), 3),
                     band_x=[round(P[band, 0].min(), 3), round(P[band, 0].max(), 3)] if band.any() else None,
                     band_area_m2=round(band.sum() / ok.size * 0 + 0, 3))
    if band.any():
        # area of the band via a 1 cm occupancy grid
        g = np.unique(np.round(P[band, :2] / 0.01).astype(int), axis=0); res[name]['band_area_m2'] = round(len(g) * 1e-4, 3)
        for x0 in (0.3, 0.5, 0.7, 1.0):
            s = band & (np.abs(P[:, 0] - x0) < 0.01)
            res[name][f'width_at_x{x0}'] = round(P[s, 1].max() - P[s, 1].min(), 3) if s.any() else None
print(json.dumps(res, indent=1))
np.save('cam_T_measured.npy', cam(poses['measured now']))
