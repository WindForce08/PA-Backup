#!/bin/bash
# Pi에서 실행: (1) 프로브 없이 30 s 동안 wlan0 수신량과 전체 CPU, (2) /tf를 15 s 구독해 map->odom 수신 주기.
# 프로브도 /tf 구독자라 PC가 한 벌 더 보내므로, 수신량은 프로브를 띄우기 전에 잰다.
source /opt/ros/lyrical/setup.bash && source ~/LogiCat/install/setup.bash
export ROS_DOMAIN_ID=31 ROS_STATIC_PEERS=${PC_IP:-10.2.150.180}
LABEL=${1:-run}
cpu() { awk '/^cpu /{print $2+$3+$4+$7+$8, $2+$3+$4+$5+$6+$7+$8}' /proc/stat; }
r0=$(cat /sys/class/net/wlan0/statistics/rx_bytes); read b0 a0 < <(cpu); t0=$(date +%s.%N)
sleep 30
r1=$(cat /sys/class/net/wlan0/statistics/rx_bytes); read b1 a1 < <(cpu); t1=$(date +%s.%N)
echo "[$LABEL] $(date +%T) wlan0 rx $(echo "($r1-$r0)/($t1-$t0)/1024" | bc -l | cut -c1-6) KiB/s, Pi CPU(4코어 합 대비) $(echo "($b1-$b0)/($a1-$a0)*100" | bc -l | cut -c1-5) %"
timeout -s KILL 40 python3 - "$LABEL" <<'PY'
import sys, time, rclpy
from tf2_msgs.msg import TFMessage
rclpy.init(); n = rclpy.create_node('tf_rate_probe')
c = {'mo': 0, 'other': 0, 'gaps': [], 'last': None}
def cb(m):
    for t in m.transforms:
        if t.child_frame_id == 'odom':
            now = time.monotonic()
            if c['last'] is not None: c['gaps'].append(now - c['last'])
            c['last'] = now; c['mo'] += 1
        else:
            c['other'] += 1
n.create_subscription(TFMessage, '/tf', cb, 200)
end = time.monotonic() + 4
while time.monotonic() < end: rclpy.spin_once(n, timeout_sec=0.02)
c.update(mo=0, other=0, gaps=[], last=None); t0 = time.monotonic()
while time.monotonic() - t0 < 15: rclpy.spin_once(n, timeout_sec=0.02)
dt = time.monotonic() - t0; g = sorted(c['gaps']) or [float('nan')]
print(f'[{sys.argv[1]}] map->odom {c["mo"]/dt:.1f} Hz (간격 중앙값 {g[len(g)//2]*1000:.0f} ms, 최대 {g[-1]*1000:.0f} ms), 그 밖의 tf {c["other"]/dt:.1f}/s')
PY
