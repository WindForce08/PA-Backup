#!/usr/bin/env python3
"""/detect (detect_bins) 를 계속 불러 함 태그를 읽는다 — 2026-12-10, JPEG 품질 60 확인용.
로봇은 움직이지 않는다. 사람이 태그를 카메라 앞에 대고 거리를 바꿔 가며 본다. Ctrl+C 로 끝.

  PI_IP=<주소> source ~/GIT/LogiCat/real_2026-12-10/env.bash
  python3 ~/GIT/LogiCat/real_2026-12-10/tag_detect_loop.py [--frames 3]
"""
import argparse, math, time
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from logicat_interfaces.action import Detect

ap = argparse.ArgumentParser(); ap.add_argument('--frames', type=int, default=3); a = ap.parse_args()
rclpy.init(); n = Node('tag_detect_loop'); det = ActionClient(n, Detect, 'detect')
if not det.wait_for_server(timeout_sec=10):
    raise SystemExit('/detect 서버 없음')
print('태그를 카메라 앞에 보여 주세요 (Ctrl+C 끝)', flush=True)
seen = {}
try:
    while True:
        g = Detect.Goal(); g.detect_bins = True; g.frames = a.frames
        t0 = time.time(); f = det.send_goal_async(g); rclpy.spin_until_future_complete(n, f, timeout_sec=10)
        h = f.result()
        if h is None or not h.accepted:
            print('거절·응답 없음'); time.sleep(1); continue
        r = h.get_result_async(); rclpy.spin_until_future_complete(n, r, timeout_sec=20)
        if r.result() is None:
            print('20 s 안에 결과 없음 → 취소'); h.cancel_goal_async(); continue
        res = r.result().result
        tags = [d for d in res.detections if d.object_class == 'bin_tag']
        dt = time.time() - t0
        if tags:
            parts = []
            for d in tags:
                p = d.position; dist = math.sqrt(p.x ** 2 + p.y ** 2 + p.z ** 2)
                parts.append(f'tag {d.tag_id} 거리 {dist:.2f} m (x {p.x:+.2f} y {p.y:+.2f} z {p.z:+.2f}) conf {d.confidence:.2f}')
                seen.setdefault(d.tag_id, []).append(dist)
            print(f'{time.strftime("%H:%M:%S")} {dt:.1f} s  ' + ' | '.join(parts), flush=True)
        else:
            print(f'{time.strftime("%H:%M:%S")} {dt:.1f} s  태그 없음' + (f"  fault {res.fault.code}" if res.fault.code and res.fault.code != 'F12' else ''), flush=True)
except KeyboardInterrupt:
    pass
finally:
    print('\n요약: ' + ', '.join(f'tag {k}: {len(v)}번, {min(v):.2f}–{max(v):.2f} m' for k, v in sorted(seen.items())))
    n.destroy_node(); rclpy.shutdown()
