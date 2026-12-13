#!/usr/bin/env python3
"""손목 카메라 fps 를 바꾼 뒤 Wi-Fi 부하 측정 (2026-12-11, camera_fps:=15 시험용).

로봇은 움직이지 않는다. 이 PC 에서 구독·/detect 요청만 하고, Pi 에는 ssh 로 top 만 읽는다 (--no-ssh 면 안 읽음).

단계 (기본 시간, --phases 로 바꿈). 단계 사이 --settle 초는 재지 않는다 (/detect 가 마지막 요청 5 s 뒤 구독을 끊음).
  idle    30 s  카메라 구독 없음 (기준)
  color   30 s  color 압축 영상만 구독, best_effort (VLA pick_server·RViz color 와 같은 부하)
  detect  60 s  /detect 요청을 쉬지 않고 연달아 (SEARCH 와 같은 부하: color+깊이, detect_server 설정대로 reliable)
  both    60 s  color 구독 + /detect 연달아
  search  (--phases 에 넣을 때만) color 구독 + /detect --burst 번 연달아, --pause 초 쉼을 되풀이 (미션 SEARCH 와 같은 모양)

단계마다: ping 평균·최대·손실, PC 수신 Mbit/s, /scan·/joint_states Hz·최대 간격·끊김 수 (--gap 0.5 s 넘음 = 하드웨어
상태기계 H05 기준), color 수신 Hz·지연, /detect 한 번 걸린 시간과 프레임 모으는 시간 (feedback capture → plane),
Pi CPU 상위 프로세스 (단계 중간에 한 번).

사용 (env.bash 를 불러온 터미널. detect 단계를 하려면 먼저 다른 터미널에서 detect_server 를 띄운다):
  ros2 run logicat_perception detect_server --ros-args --params-file ~/GIT/LogiCat/real_2026-12-11/detect_20261211.yaml
  python3 ~/GIT/LogiCat/real_2026-12-11/camera_fps_check.py --pi $PI_IP --label fps15
결과: 화면 + real_2026-12-11/logs/camera_<label>_<시각>.txt/.json
"""
import argparse
import json
import re
import statistics
import subprocess
import threading
import time
from pathlib import Path

import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, JointState, LaserScan

from logicat_interfaces.action import Detect

HERE = Path(__file__).resolve().parent
SSH_OPTS = ['-o', 'BatchMode=yes', '-o', 'ConnectTimeout=5', '-o', 'HostKeyAlias=windforce08-rbp4.local',
            '-o', 'StrictHostKeyChecking=yes']


class Recorder:
    """Everything measured, keyed by phase name."""

    def __init__(self):
        self.lock = threading.Lock()
        self.phase = None          # name while measuring, None between phases
        self.data = {}

    def add(self, key, value):
        with self.lock:
            if self.phase is None:
                return
            self.data.setdefault(self.phase, {}).setdefault(key, []).append(value)

    def add_to(self, phase, key, value):
        with self.lock:
            self.data.setdefault(phase, {}).setdefault(key, []).append(value)

    def start(self, name):
        with self.lock:
            self.phase = name
            self.data.setdefault(name, {})['_t0'] = time.monotonic()

    def stop(self):
        with self.lock:
            if self.phase is not None:
                self.data[self.phase]['_t1'] = time.monotonic()
            self.phase = None


def ping_thread(rec, host, stop):
    p = subprocess.Popen(['ping', '-i', '0.2', '-W', '1', '-O', host], stdout=subprocess.PIPE,
                         stderr=subprocess.DEVNULL, text=True)
    try:
        for line in p.stdout:
            if stop.is_set():
                break
            m = re.search(r'time=([\d.]+) ms', line)
            if m:
                rec.add('ping', float(m.group(1)))
            elif 'no answer' in line:
                rec.add('ping_lost', 1)
    finally:
        p.terminate()


def iface_to(host):
    out = subprocess.run(['ip', 'route', 'get', host], capture_output=True, text=True).stdout
    m = re.search(r'\bdev (\S+)', out)
    return m.group(1) if m else None


def rx_bytes(iface):
    for line in open('/proc/net/dev'):
        if line.strip().startswith(iface + ':'):
            return int(line.split(':', 1)[1].split()[0])
    return None


def rx_thread(rec, iface, stop):
    last, t_last = rx_bytes(iface), time.monotonic()
    while not stop.wait(1.0):
        b, t = rx_bytes(iface), time.monotonic()
        if b is not None and last is not None:
            rec.add('rx_mbit', (b - last) * 8 / 1e6 / (t - t_last))
        last, t_last = b, t


def pi_top(user_host):
    """Load and processes over 3 % CPU on the Pi: top's second frame (the first counts since each process started).
    user_host 'local' runs top on this PC (script test)."""
    top = 'top -b -n 2 -d 1 -w 160'
    cmd = ['bash', '-c', top] if user_host == 'local' else ['ssh', *SSH_OPTS, user_host, top]
    try:
        out = subprocess.run(cmd, capture_output=True, text=True, timeout=20).stdout
    except subprocess.TimeoutExpired:
        return {'error': 'ssh timeout'}
    out = 'top - ' + out.split('top - ')[-1] if 'top - ' in out else out
    out = '\n'.join(out.splitlines()[:20])
    load = next((l.split('load average:')[1].strip() for l in out.splitlines() if 'load average' in l), '')
    procs = []
    head = None
    for l in out.splitlines():
        cols = l.split()
        if 'PID' in cols and '%CPU' in cols:
            head = cols
            continue
        if head and len(cols) >= len(head):
            row = dict(zip(head, cols[:len(head) - 1] + [' '.join(cols[len(head) - 1:])]))
            try:
                cpu = float(row['%CPU'])
            except (KeyError, ValueError):
                continue
            if cpu >= 3.0:
                procs.append((row.get('COMMAND', '?'), cpu))
    return {'load': load, 'procs': procs[:6]} if out else {'error': 'no output'}


class Probe:
    def __init__(self, node, rec, a):
        self.node, self.rec, self.a = node, rec, a
        node.create_subscription(LaserScan, a.scan_topic, lambda m: rec.add('scan', time.monotonic()),
                                 qos_profile_sensor_data)
        node.create_subscription(JointState, a.joint_topic, lambda m: rec.add('joints', time.monotonic()),
                                 qos_profile_sensor_data)
        self.color_sub = None
        self.detect = ActionClient(node, Detect, a.detect_action)

    def color_on(self):
        def cb(m):
            now = time.monotonic()
            stamp = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            self.rec.add('color', now)
            self.rec.add('color_kb', len(m.data) / 1024.0)
            self.rec.add('color_delay', time.time() - stamp)
        self.color_sub = self.node.create_subscription(CompressedImage, self.a.color_topic, cb, qos_profile_sensor_data)

    def color_off(self):
        if self.color_sub is not None:
            self.node.destroy_subscription(self.color_sub)
            self.color_sub = None

    def detect_once(self, timeout):
        """One /detect goal: (total s, capture s or None, fault code) or None if not accepted."""
        t0 = time.monotonic()
        marks = {}

        def fb(msg):
            ph = msg.feedback.phase
            if ph != 'capture' and 'capture_end' not in marks:
                marks['capture_end'] = time.monotonic()
        f = self.detect.send_goal_async(Detect.Goal(detect_bins=False, frames=0), feedback_callback=fb)
        while not f.done():
            if time.monotonic() - t0 > 5.0:
                return None
            time.sleep(0.01)
        gh = f.result()
        if not gh.accepted:
            return None
        r = gh.get_result_async()
        while not r.done():
            if time.monotonic() - t0 > timeout:
                gh.cancel_goal_async()
                return (time.monotonic() - t0, None, 'client timeout')
            time.sleep(0.01)
        res = r.result().result
        cap = marks['capture_end'] - t0 if 'capture_end' in marks else None
        return (time.monotonic() - t0, cap, res.fault.code)


def arrivals(ts, t0, t1):
    """Hz, max gap (also from the phase start and to its end), gaps list."""
    if not ts:
        return 0.0, t1 - t0, [t1 - t0]
    edges = [t0] + sorted(ts) + [t1]
    gaps = [b - a for a, b in zip(edges, edges[1:])]
    return len(ts) / (t1 - t0), max(gaps), gaps


def summarize(rec, a):
    out = {}
    for name, d in rec.data.items():
        t0, t1 = d['_t0'], d.get('_t1', time.monotonic())
        s = {'seconds': round(t1 - t0, 1)}
        for key in ('scan', 'joints', 'color'):
            if key == 'color' and key not in d:
                continue
            hz, mx, gaps = arrivals(d.get(key, []), t0, t1)
            s[key] = {'hz': round(hz, 2), 'max_gap': round(mx, 3), 'gaps_over': sum(g > a.gap for g in gaps)}
        if 'color_kb' in d:
            s['color']['kb'] = round(statistics.mean(d['color_kb']), 1)
            s['color']['delay_med'] = round(statistics.median(d['color_delay']), 3)
            s['color']['delay_max'] = round(max(d['color_delay']), 3)
        pings, lost = d.get('ping', []), len(d.get('ping_lost', []))
        if pings or lost:
            s['ping'] = {'avg': round(statistics.mean(pings), 1) if pings else None,
                         'p95': round(sorted(pings)[int(0.95 * (len(pings) - 1))], 1) if pings else None,
                         'max': round(max(pings), 1) if pings else None, 'lost': lost, 'n': len(pings) + lost}
        if d.get('rx_mbit'):
            r = d['rx_mbit']
            s['rx_mbit'] = {'avg': round(statistics.mean(r), 2), 'max': round(max(r), 2)}
        if d.get('detect'):
            tot = [x[0] for x in d['detect']]
            cap = [x[1] for x in d['detect'] if x[1] is not None]
            faults = [x[2] for x in d['detect'] if x[2]]
            s['detect'] = {'n': len(tot), 'avg': round(statistics.mean(tot), 2), 'max': round(max(tot), 2),
                           'capture_avg': round(statistics.mean(cap), 2) if cap else None,
                           'capture_max': round(max(cap), 2) if cap else None,
                           'faults': {c: faults.count(c) for c in sorted(set(faults))}}
        if d.get('pi_top'):
            s['pi_top'] = d['pi_top'][0]
        out[name] = s
    return out


def report(summary, a, profile):
    lines = [f'카메라 측정 {a.label} ({time.strftime("%Y-%m-%d %H:%M")}), 끊김 기준 {a.gap} s, 카메라 프로파일 {profile}']
    for name, s in summary.items():
        lines.append(f'\n[{name}] {s["seconds"]} s')
        if 'ping' in s:
            p = s['ping']
            lines.append(f'  ping       평균 {p["avg"]} ms, 95% {p["p95"]} ms, 최대 {p["max"]} ms, 손실 {p["lost"]}/{p["n"]}')
        if 'rx_mbit' in s:
            lines.append(f'  PC 수신    평균 {s["rx_mbit"]["avg"]} Mbit/s, 최대 {s["rx_mbit"]["max"]} Mbit/s')
        for key, label in (('scan', '/scan'), ('joints', '/joint_states'), ('color', 'color')):
            if key in s:
                x = s[key]
                extra = (f', {x["kb"]} KB/장, 지연 중앙 {x["delay_med"]} s 최대 {x["delay_max"]} s'
                         if 'kb' in x else '')
                lines.append(f'  {label:<15}{x["hz"]} Hz, 최대 간격 {x["max_gap"]} s, 끊김 {x["gaps_over"]}{extra}')
        if 'detect' in s:
            x = s['detect']
            lines.append(f'  /detect    {x["n"]}번, 한 번 평균 {x["avg"]} s (최대 {x["max"]}), 프레임 모으기 평균 '
                         f'{x["capture_avg"]} s (최대 {x["capture_max"]}), 실패 {x["faults"] or "없음"}')
        if 'pi_top' in s:
            t = s['pi_top']
            if 'error' in t:
                lines.append(f'  Pi CPU     못 읽음 ({t["error"]})')
            else:
                procs = ', '.join(f'{c} {p:.0f}%' for c, p in t['procs'])
                lines.append(f'  Pi CPU     load {t["load"]} | {procs}')
    bad = [(n, k, s[k]['gaps_over']) for n, s in summary.items() for k in ('scan', 'joints')
           if k in s and s[k]['gaps_over']]
    worst_ping = max((s['ping']['max'] or 0) for s in summary.values() if 'ping' in s) if any(
        'ping' in s for s in summary.values()) else None
    lines.append('')
    if bad:
        lines.append('판정: H05 위험 — ' + ', '.join(f'{n} {k} 끊김 {c}' for n, k, c in bad))
    else:
        lines.append(f'판정: /scan·/joint_states 끊김 없음 ({a.gap} s 기준)')
    if worst_ping is not None:
        lines.append(f'      ping 최대 {worst_ping} ms (12-10 기준: 6 fps 약 30 ms 정상, 30 fps 570 ms 에서 H05)')
    return '\n'.join(lines)


def camera_profile(timeout=15):
    vals = []
    for p in ('rgb_camera.color_profile', 'depth_module.depth_profile'):
        try:
            r = subprocess.run(['ros2', 'param', 'get', '/camera', p], capture_output=True, text=True, timeout=timeout)
            vals.append(f'{p.split(".")[0]} {r.stdout.strip().split(":")[-1].strip() or "?"}')
        except subprocess.TimeoutExpired:
            vals.append(f'{p} ?')
    return ', '.join(vals)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--pi', help='Pi 주소 (ping·수신 인터페이스·ssh top). 없으면 ping·Pi CPU 안 함')
    ap.add_argument('--pi-user', default='windforce08', help="'local' = top 을 이 PC 에서 (스크립트 시험)")
    ap.add_argument('--no-ssh', action='store_true', help='Pi top 읽지 않음')
    ap.add_argument('--label', default='fps15')
    ap.add_argument('--phases', default='idle:30,color:30,detect:60,both:60')
    ap.add_argument('--settle', type=float, default=7.0, help='단계 사이 쉬는 초 (detect image_linger 5 s 보다 길게)')
    ap.add_argument('--gap', type=float, default=0.5, help='이보다 긴 간격을 끊김으로 셈 (HW 상태기계 H05)')
    ap.add_argument('--detect-timeout', type=float, default=30.0)
    ap.add_argument('--burst', type=int, default=5, help='search 단계: 연달아 하는 /detect 수')
    ap.add_argument('--pause', type=float, default=8.0, help='search 단계: 한 묶음 뒤 쉬는 초 (주행)')
    ap.add_argument('--scan-topic', default='/scan')
    ap.add_argument('--joint-topic', default='/joint_states')
    ap.add_argument('--color-topic', default='/camera/color/image_raw/compressed')
    ap.add_argument('--detect-action', default='/detect')
    ap.add_argument('--no-profile', action='store_true', help='카메라 프로파일 읽지 않음')
    ap.add_argument('--log-dir', default=str(HERE / 'logs'))
    a = ap.parse_args()
    phases = [(n, float(s)) for n, s in (p.split(':') for p in a.phases.split(','))]

    profile = '읽지 않음' if a.no_profile else camera_profile()
    print(f'카메라 프로파일: {profile}', flush=True)

    rclpy.init()
    node = rclpy.create_node('camera_fps_check')
    rec = Recorder()
    probe = Probe(node, rec, a)
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()

    stop = threading.Event()
    if a.pi:
        threading.Thread(target=ping_thread, args=(rec, a.pi, stop), daemon=True).start()
        iface = iface_to(a.pi)
        if iface:
            threading.Thread(target=rx_thread, args=(rec, iface, stop), daemon=True).start()
            print(f'수신량: {iface}', flush=True)

    want_detect = any(n in ('detect', 'both', 'search') for n, _ in phases)
    have_detect = want_detect and probe.detect.wait_for_server(timeout_sec=5.0)
    if want_detect and not have_detect:
        print('/detect 서버 없음: detect·both 단계는 /detect 요청 없이 잰다 (detect_server 를 먼저 띄울 것)', flush=True)

    try:
        for i, (name, secs) in enumerate(phases):
            if i:
                time.sleep(a.settle)
            print(f'--- {name} {secs:.0f} s 시작 ({time.strftime("%H:%M:%S")})', flush=True)
            if name in ('color', 'both', 'search'):
                probe.color_on()
            rec.start(name)
            t_end = time.monotonic() + secs
            top_at = time.monotonic() + secs / 2
            top_done = not a.pi or a.no_ssh
            last_print = time.monotonic()
            burst = 0
            while time.monotonic() < t_end:
                if not top_done and time.monotonic() >= top_at:
                    top_done = True
                    who = 'local' if a.pi_user == 'local' else f'{a.pi_user}@{a.pi}'
                    threading.Thread(target=lambda ph=name: rec.add_to(ph, 'pi_top', pi_top(who)),
                                     daemon=True).start()
                if have_detect and name in ('detect', 'both', 'search'):
                    r = probe.detect_once(min(a.detect_timeout, max(1.0, t_end - time.monotonic() + 5.0)))
                    if r is not None:
                        rec.add('detect', r)
                        if r[2] and r[2] != 'F12':
                            print(f'  /detect {r[0]:.2f} s, 실패 {r[2]}', flush=True)
                    if name == 'search':
                        burst += 1
                        if burst >= a.burst:
                            burst = 0
                            pause_end = min(t_end, time.monotonic() + a.pause)
                            while time.monotonic() < pause_end:
                                time.sleep(0.1)
                else:
                    time.sleep(0.1)
                if time.monotonic() - last_print >= 5.0:
                    last_print = time.monotonic()
                    with rec.lock:
                        d = rec.data.get(name, {})
                        pings = d.get('ping', [])[-25:]
                        rx = d.get('rx_mbit', [])[-5:]
                        n_scan = len(d.get('scan', []))
                    el = time.monotonic() - d.get('_t0', time.monotonic())
                    print(f'  {el:4.0f} s  ping {max(pings) if pings else "-"} ms(최근 최대)  '
                          f'수신 {statistics.mean(rx) if rx else 0:.1f} Mbit/s  /scan {n_scan / max(el, 1e-3):.1f} Hz',
                          flush=True)
            rec.stop()
            probe.color_off()
    except KeyboardInterrupt:
        rec.stop()
        print('\n중단: 여기까지 결과', flush=True)
    finally:
        time.sleep(0.5 if a.no_ssh or not a.pi else 3.0)   # a late Pi top
        stop.set()

    summary = summarize(rec, a)
    text = report(summary, a, profile)
    print('\n' + text, flush=True)
    log = Path(a.log_dir)
    log.mkdir(parents=True, exist_ok=True)
    stem = log / f'camera_{a.label}_{time.strftime("%Y%m%d_%H%M%S")}'
    stem.with_suffix('.txt').write_text(text + '\n')
    stem.with_suffix('.json').write_text(json.dumps({'label': a.label, 'profile': profile, 'phases': summary},
                                                    ensure_ascii=False, indent=1))
    print(f'\n기록: {stem}.txt / .json', flush=True)
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
