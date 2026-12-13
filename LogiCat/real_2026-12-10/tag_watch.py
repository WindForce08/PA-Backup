#!/usr/bin/env python3
"""손으로 보여 주는 AprilTag 36h11 을 계속 읽는다 (로봇 안 움직임) — 2026-12-10.
  PI_IP=<주소> source ~/GIT/LogiCat/real_2026-12-10/env.bash
  python3 ~/GIT/LogiCat/real_2026-12-10/tag_watch.py [--secs 300]
- 모든 id 를 받는다 (30·31·32 가 아니어도 출력). 1 s 마다, 보이는 태그가 바뀌거나 3 s 지나면 한 줄.
- 거리: depth(태그 가운데) 와 solvePnP(tag_size 0.10 가정). 크기 추정 = 0.10 × depth_z / pnp_z (depth 가 있을 때만).
- 태그가 처음 보일 때마다 그 장면을 logs/tag_<id>_<시각>.jpg 로 남긴다 (윤곽·번호 표시).
"""
import argparse, os, sys, time
import cv2, numpy as np, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, CompressedImage
sys.path.insert(0, '/home/pa31/GIT/LogiCat/src/logicat_perception')
from logicat_perception.tags import make_detector, depth_at  # noqa: E402

ASSUMED = 0.10
OUT = '/home/pa31/GIT/LogiCat/real_2026-12-10/logs'
ap = argparse.ArgumentParser(); ap.add_argument('--secs', type=float, default=300); a = ap.parse_args()
rclpy.init(); n = Node('tag_watch'); st = {}
n.create_subscription(CompressedImage, '/camera/color/image_raw/compressed', lambda m: st.__setitem__('c', m), qos_profile_sensor_data)
n.create_subscription(CompressedImage, '/camera/aligned_depth_to_color/image_raw/compressedDepth', lambda m: st.__setitem__('d', m), qos_profile_sensor_data)
n.create_subscription(CameraInfo, '/camera/color/camera_info', lambda m: st.__setitem__('k', m), qos_profile_sensor_data)
detect = make_detector()
s = ASSUMED / 2
obj = np.array([[-s, s, 0], [s, s, 0], [s, -s, 0], [-s, -s, 0]], np.float32)
t0 = time.time(); last_key, last_print, seen = None, 0.0, set(); sizes = {}
print('기다리는 중: 카메라 영상 (color·depth·info)', flush=True)
while rclpy.ok() and time.time() - t0 < a.secs:
    rclpy.spin_once(n, timeout_sec=0.05)
    if not all(k in st for k in 'cdk'):
        continue
    if time.time() - last_print < 1.0 and last_key is not None:
        continue
    color = cv2.imdecode(np.frombuffer(st['c'].data, np.uint8), cv2.IMREAD_COLOR)
    depth = cv2.imdecode(np.frombuffer(st['d'].data[12:], np.uint8), cv2.IMREAD_UNCHANGED)
    K = list(st['k'].k); Km = np.array(K, float).reshape(3, 3)
    corners, ids, _ = detect(cv2.cvtColor(color, cv2.COLOR_BGR2GRAY))
    rows = []
    if ids is not None:
        for c, i in zip(corners, ids.ravel()):
            c = c.reshape(4, 2).astype(np.float32)
            ok, rvec, tvec = cv2.solvePnP(obj, c, Km, None, flags=cv2.SOLVEPNP_IPPE_SQUARE)
            if not ok:
                continue
            u, v = c.mean(0); xyz = depth_at(depth, K, u, v) if depth is not None else None
            pz = float(tvec.ravel()[2]); side_px = float(np.mean([np.linalg.norm(c[k] - c[(k + 1) % 4]) for k in range(4)]))
            est = ASSUMED * xyz[2] / pz if xyz is not None and pz > 0 else None
            if est: sizes.setdefault(int(i), []).append(est)
            rows.append((int(i), xyz, pz, side_px, est, c))
    key = tuple(sorted(r[0] for r in rows))
    if key != last_key or time.time() - last_print > 3.0:
        ts = time.strftime('%H:%M:%S')
        if not rows:
            print(f'{ts}  태그 없음', flush=True)
        for i, xyz, pz, side_px, est, c in rows:
            dz = f'{xyz[2]:.3f} m' if xyz is not None else '없음'
            es = f'{est*100:.1f} cm' if est else '-'
            mark = '' if i in (30, 31, 32) else '  ← 30·31·32 아님'
            print(f'{ts}  태그 {i:3d}  depth 거리 {dz}  PnP(0.10 가정) {pz:.3f} m  한 변 {side_px:.0f} px  크기 추정 {es}{mark}', flush=True)
            if i not in seen:
                seen.add(i); img = color.copy()
                cv2.polylines(img, [c.astype(np.int32)], True, (0, 0, 255), 2)
                cv2.putText(img, str(i), tuple(c[0].astype(int)), cv2.FONT_HERSHEY_SIMPLEX, 1.2, (0, 0, 255), 3)
                cv2.imwrite(f"{OUT}/tag_{i}_{time.strftime('%H%M%S')}.jpg", img)
        last_key, last_print = key, time.time()
print('== 요약 (태그별 크기 추정 중앙값)')
for i, v in sorted(sizes.items()):
    print(f'  태그 {i}: {np.median(v)*100:.1f} cm ({len(v)}번)')
n.destroy_node(); rclpy.shutdown()
