# 로봇 전용 네트워크 (PC ↔ Pi, ROBOT_LAN)

2026-12-12에 우리 로봇(windforce08-rbp4)과 제어 PC를 인터넷과 분리된 전용 공유기로 묶었다. 이 문서는 그 설정과 시험 기록이다. 다른 로봇도 같은 순서로 만들 수 있다(주소·이름·MAC만 자기 값).

- 목적: 학원 Wi-Fi의 DHCP 주소 변경(Pi 주소가 전원을 켤 때마다 바뀜), 같은 Wi-Fi의 다른 수강생 ROS 트래픽, 멀티캐스트 끊김에서 벗어난다.
- PC 인터넷은 계속 학원 Wi-Fi로 쓴다. 전용망은 게이트웨이가 없고 인터넷도 없다.
- 비밀번호(공유기 관리자, ROBOT_LAN, 학원 Wi-Fi)는 이 문서에 적지 않는다.

## 1. 구성

```
 학원 Wi-Fi (KANT_15F, 인터넷)
        │ 10.2.150.0/23, DHCP
 ┌──────┴──────────────────────────────── 제어 PC (Ubuntu 24.04.5) ─┐
 │ wlp128s20f3  10.2.150.180   기본 경로·DNS → 인터넷은 여기로만      │
 │ enp129s0     192.168.50.10/24  고정, 게이트웨이·DNS 없음          │
 └──────┬────────────────────────────────────────────────────────────┘
        │ LAN 케이블 (LAN 포트, 100 Mb/s)
 ┌──────┴────────────────┐
 │ ipTIME N704-V5         │  192.168.50.1, WAN 포트 비움, DHCP .100–.200
 └──────┬────────────────┘
        │ Wi-Fi  ROBOT_LAN  (2.4 GHz 채널 11, WPA2-PSK/AES)
 ┌──────┴──────────────────────────────── Raspberry Pi 4 (Ubuntu 26.04.1) ─┐
 │ wlan0  192.168.50.100/24  DHCP 고정 할당 (MAC d8:3a:dd:3e:8a:02)          │
 │ eth0   DHCP (평소 비어 있음. 인터넷이 필요할 때 벽 LAN에 꽂음)            │
 └──────────────────────────────────────────────────────────────────────────┘
```

## 2. 장치별 주소·역할

| 장치 | 연결 | 주소 | 역할 |
|---|---|---|---|
| ipTIME N704-V5 | LAN·Wi-Fi | 192.168.50.1/24 | 스위치·AP·DHCP. WAN 안 씀 |
| 제어 PC `enp129s0` | 유선 | 192.168.50.10/24 (고정) | ROS 2 개발·원격 제어, Pi의 시간 서버 |
| 제어 PC `wlp128s20f3` | 학원 Wi-Fi | 10.2.150.180/23 (DHCP) | 인터넷 (기본 경로) |
| Pi `wlan0` (windforce08-rbp4) | ROBOT_LAN | 192.168.50.100/24 (DHCP 예약) | ROS 2 bringup·하드웨어 제어 |

이름: `windforce08-rbp4.local`(mDNS)이 전용망에서도 192.168.50.100으로 풀린다.

## 3. 공유기 (ipTIME N704-V5)

관리 페이지에서 사람이 직접 한다. 공장 초기화 상태는 LAN 192.168.0.1, Wi-Fi `iptime` **암호 없음**이다.

1. PC 유선을 공유기 LAN 포트에 꽂고 http://192.168.0.1 에 들어간다(PC는 처음에 DHCP로 192.168.0.x를 받는다). 첫 로그인에서 관리자 계정을 만든다.
2. 무선(고급 설정 → 무선랜 관리): SSID `ROBOT_LAN`, 인증·암호화 WPA2PSK + AES, 채널 **11 고정**, 대역폭 20 MHz. 2026-12-12 PC 자리에서 잰 2.4 GHz는 채널 1·6·11에 AP가 하나씩 있었고 11이 가장 약했다.
3. 무선 단말 간 통신 차단(AP 격리)이 있으면 끈다.
4. WAN 포트에는 아무것도 꽂지 않고 인터넷 설정은 건드리지 않는다.
5. **마지막에** 내부 네트워크 설정: 내부 IP `192.168.50.1`, 서브넷 `255.255.255.0`, DHCP 서버 사용, 범위 `192.168.50.100`–`192.168.50.200`. 적용하면 공유기가 재시작한다.
   - 이때부터 PC는 옛 임대(192.168.0.x)를 쥔 채라 192.168.50.1로 가는 요청이 Wi-Fi로 나가서 관리 페이지가 안 열린다. 4절의 PC 고정 IP를 올리면 열린다.
   - 여기서 PC가 DHCP를 다시 받게 하지 않는다(랜선 뺐다 꽂기, `nmcli con up wired-lan` 금지). PC가 Pi 몫인 .100을 받아 갈 수 있다.
6. PC 고정 IP를 올린 뒤 http://192.168.50.1 → DHCP 서버 주소 관리에서 **수동(고정) 할당**: MAC `D8-3A-DD-3E-8A-02`(Pi `wlan0`) → `192.168.50.100`. Pi 유선 `eth0`의 MAC은 끝이 `:01`이라 다르다.

## 4. PC 유선 설정 (NetworkManager)

PC는 NetworkManager가 관리한다(netplan은 NM에 넘기기만 함). 유선 프로필을 새로 만들고 기존 프로필은 지우지 않는다.

```bash
# 백업 (우리 PC: ~/Documents/network-backup-20261212/)
B=~/Documents/network-backup-20261212; mkdir -p $B
nmcli -f all connection show wired-lan > $B/wired-lan.txt
ip addr > $B/ip_addr.txt; ip route > $B/ip_route.txt

# 전용망 프로필: 고정 IP, 게이트웨이·DNS 없음, 기본 경로로 쓰지 않음
nmcli connection add type ethernet con-name robot-lan ifname enp129s0 \
  ipv4.method manual ipv4.addresses 192.168.50.10/24 \
  ipv4.never-default yes ipv4.ignore-auto-dns yes ipv4.ignore-auto-routes yes \
  ipv6.method link-local \
  connection.autoconnect yes connection.autoconnect-priority 20
nmcli connection up robot-lan
```

- `wired-lan`(DHCP, 우선순위 10)은 그대로 둔다. 재부팅하면 우선순위 20인 `robot-lan`이 먼저 붙는다. 이 포트를 벽 LAN에 꽂아 쓸 때는 `nmcli con up wired-lan`, 돌아올 때는 `nmcli con up robot-lan`.
- 우리 PC에는 Pi 직결용 `pi-direct`(공유 모드, 자체 DHCP 서버)가 있었다. 전용망에 붙으면 공유기와 DHCP가 겹치므로 `nmcli connection modify pi-direct connection.autoconnect no`로 자동 연결만 껐다.
- 확인: `ip route`에 default가 Wi-Fi 하나뿐이고, `ip route get 8.8.8.8`이 `wlp128s20f3`, `resolvectl status enp129s0`에 DNS가 없다.
- 전용망을 붙이기 전에는 공유기 DHCP가 준 유선 기본 경로가 metric 20100으로 들어와 있었다(NM이 "인터넷 없음"이라 +20000). Wi-Fi(600)보다 뒤라 당장은 무해했지만 Wi-Fi 연결 확인이 잠깐 실패하면 앞설 수 있었다. `never-default`로 없앴다.

## 5. Pi Wi-Fi 설정 (netplan)

Pi(Ubuntu Server 26.04.1)는 systemd-networkd + netplan을 쓴다. 원래 설정은 cloud-init이 만든 `/etc/netplan/50-cloud-init.yaml`(학원 Wi-Fi) 하나였다. **적용하는 순간 Pi는 학원 Wi-Fi에서 빠지므로 그쪽 SSH와 Pi 인터넷이 끊긴다.**

```bash
sudo mv /etc/netplan/50-cloud-init.yaml /etc/netplan/50-cloud-init.yaml.bak   # .yaml 이 아니면 netplan 이 안 읽음
echo 'network: {config: disabled}' | sudo tee /etc/cloud/cloud.cfg.d/99-disable-network-config.cfg
sudo tee /etc/netplan/60-robot-lan.yaml >/dev/null <<'EOF'
network:
  version: 2
  renderer: networkd
  ethernets:
    eth0:
      dhcp4: true
      optional: true
  wifis:
    wlan0:
      dhcp4: true
      optional: true
      regulatory-domain: "KR"
      dhcp4-overrides:
        use-dns: false        # 전용망엔 인터넷이 없어 DNS가 쓸모없고, 있으면 chrony 시작이 2분 반 늦어짐 (7절)
      access-points:
        "ROBOT_LAN":
          password: "PASSWORD_HERE"
EOF
sudo chmod 600 /etc/netplan/60-robot-lan.yaml
sudo nano /etc/netplan/60-robot-lan.yaml     # 암호는 nano 로 넣는다 (명령줄에 쓰면 bash 기록에 남음)
sudo netplan generate                        # 출력이 없으면 문법 OK
```

적용은 모니터·키보드로 하거나, 학원 Wi-Fi SSH로 할 때는 되돌리기 예약을 먼저 건다(2026-12-12에 이렇게 했다).

```bash
# 5분 뒤 자동으로 원래 설정으로 되돌림 (ROBOT_LAN 접속 실패 대비)
sudo systemd-run --on-active=5min --unit=netplan-rollback /bin/sh -c \
  'mv /etc/netplan/60-robot-lan.yaml /etc/netplan/60-robot-lan.yaml.off; mv /etc/netplan/50-cloud-init.yaml.bak /etc/netplan/50-cloud-init.yaml; netplan apply'
# SSH 세션과 분리해 적용 (세션이 끊겨도 끝까지 진행)
sudo systemd-run --unit=netplan-apply-robotlan netplan apply
# → SSH 멈춤 (Enter ~ . 로 닫기). PC 유선으로 다시 접속해 5분 안에 취소:
ssh windforce08@192.168.50.100 'sudo systemctl stop netplan-rollback.timer'
```

- `netplan try`는 쓰지 않았다. 확인 입력을 같은 터미널에서 받아야 해서 SSH가 끊기면 늘 되돌아가고, Wi-Fi(wpa_supplicant) 설정 복구도 믿기 어렵다.
- `wlan0`은 DHCP다. 공유기 예약 때문에 항상 192.168.50.100을 받는다. `eth0` DHCP는 남겨 두었다. 전용망에 있는 Pi는 인터넷이 없으니 apt 등이 필요하면 `eth0`을 벽 LAN에 꽂는다. 유선 경로(metric 100)가 Wi-Fi(600)보다 앞선다.
- 원래 cloud-init 설정은 `eth0`에 `dhcp6: true`가 있었고 Wi-Fi 암호를 `auth: key-management: psk` 형식으로 적었다. 새 파일에서는 둘 다 필요 없어 뺐다.

## 6. SSH

```bash
ssh windforce08@192.168.50.100
ssh windforce08@windforce08-rbp4.local     # mDNS, 같은 주소로 풀림
```

호스트 키는 그대로다. 새 주소로 처음 접속하면 키 확인 질문이 한 번 나온다. 전용망에서는 Pi 주소가 바뀌지 않으므로 옛 DHCP 주소가 남의 기기로 넘어가는 문제가 없다.

## 7. 시간 동기 (chrony)

Pi에는 RTC가 없고 전용망에는 인터넷이 없다. 재부팅한 Pi는 시계가 **2026-09-16**에서 시작했다(PC와 약 87일 차이). 이대로면 Pi가 보내는 `/scan`·`/odom`·TF 시각이 87일 전이 되어 PC의 RViz·TF2·Nav2가 버린다(실물 시험 가이드 기준: 차이 0.1 s 안). 그래서 PC를 전용망의 시간 서버로 쓴다.

PC:
```bash
sudo apt install chrony        # systemd-timesyncd 는 자동으로 빠짐. PC 자체는 인터넷 시간(Ubuntu 풀)에 맞춤
printf 'allow 192.168.50.0/24\nlocal stratum 10\n' | sudo tee /etc/chrony/conf.d/robot-lan.conf
sudo systemctl restart chrony
```
`local stratum 10`은 PC 인터넷이 끊겨도 Pi에 PC 시계를 계속 준다.

Pi:
```bash
echo 'server 192.168.50.10 iburst prefer' | sudo tee /etc/chrony/sources.d/robot-lan.sources
echo 'authselectmode ignore' | sudo tee /etc/chrony/conf.d/robot-lan.conf
sudo systemctl restart chrony
chronyc -n sources        # 192.168.50.10 앞에 ^* 가 붙으면 동기됨
```

- `authselectmode ignore`가 필요한 이유: Ubuntu 26.04의 chrony는 기본으로 NTS(인증) 인터넷 풀을 쓴다. 기본 정책 `mix`에서는 인증 소스에 require·trust가 자동으로 붙는다(`man chrony.conf`). 그래서 인증 소스가 하나도 닿지 않는 전용망에서는 인증이 없는 PC 서버가 응답해도(Reach 377) 동기하지 않는다(로그 `Can't synchronise: no selectable sources`). `ignore`면 인증 여부를 보지 않는다. 대가로 Pi가 낯선 네트워크에 붙었을 때 가짜 시간 서버에 속을 여지가 생긴다. 전용망에서는 PC가 유일한 시간 서버라 무시할 만하다.
- 확인: Pi `chronyc -n tracking`의 Reference ID가 `C0A8320A (192.168.50.10)`이고 System time이 ms 단위면 된다. PC에서 재려면 ssh 연결을 먼저 열어 두고 잰다(새 연결이면 협상 시간 때문에 약 0.4 s 크게 나옴, 실물 시험 가이드의 시계 항목).
  ```bash
  S="ssh -o ControlMaster=auto -o ControlPath=/tmp/ssh-clock-%r@%h -o ControlPersist=30 windforce08@192.168.50.100"
  $S true; t0=$(date +%s.%N); tp=$($S date +%s.%N); t1=$(date +%s.%N)
  echo "Pi - PC = $(echo "$tp - ($t0 + $t1) / 2" | bc -l) s"
  ```
- **시작 지연과 해결:** chrony는 설정된 이름(인터넷 풀 5개)을 다 풀어 본 뒤에야 NTP 요청을 시작한다. 전용망의 Pi는 DHCP로 받은 DNS(164.124.101.2, 168.126.63.2)에 닿지 못해 이름 하나에 40 s씩 걸렸고, chrony를 켠 뒤 첫 동기까지 약 2분 30초가 걸렸다(12-12 재시작 18:50 → 동기 18:52:57, 87일을 한 번에 step). 그래서 `wlan0`이 DNS를 받지 않게 했다(5절 `dhcp4-overrides: use-dns: false`). Pi에는 대체 DNS(FallbackDNS)도 없어 이름 조회가 0.02 s 만에 실패하고, chrony 재시작 → 동기가 4.3 s로 줄었다(19:05). `eth0`을 벽 LAN에 꽂으면 그쪽 DNS는 그대로 받는다.
  ```bash
  # Pi. 이미 만든 60-robot-lan.yaml 에 두 줄 넣기 (되돌리기 예약은 5절처럼)
  sudo cp -p /etc/netplan/60-robot-lan.yaml /etc/netplan/60-robot-lan.yaml.bak-dns
  sudo sed -i '/^      regulatory-domain:/a\      dhcp4-overrides:\n        use-dns: false' /etc/netplan/60-robot-lan.yaml
  sudo netplan get wifis.wlan0.dhcp4-overrides && sudo netplan generate && sudo netplan apply
  ```
- 그래도 bringup 전에는 `chronyc -n tracking`의 Reference ID가 `C0A8320A (192.168.50.10)`인지 본다. PC가 꺼져 있거나 늦게 켜지면 Pi는 틀린 시계로 남는다.

## 8. ROS 2 설정

| 항목 | PC | Pi |
|---|---|---|
| 배포판 | Lyrical | Lyrical |
| RMW | `rmw_fastrtps_cpp` (설치된 것이 이것뿐, `RMW_IMPLEMENTATION` 미지정) | 같음 |
| `ROS_DOMAIN_ID` | 31 (`~/.bashrc` 119행) | 31 (`~/.bashrc` 118행) |
| `ROS_AUTOMATIC_DISCOVERY_RANGE` | `SUBNET` | `SUBNET` |

LogiCat 실물 시험의 터미널 설정(`src/docs/real-robot-test-guide.md` "터미널 설정")에 넣는 우리 로봇 값:

```bash
# PC
export ROS_DOMAIN_ID=31 ROS_STATIC_PEERS=192.168.50.100
export FASTDDS_DEFAULT_PROFILES_FILE=$PWD/src/tools/dev/fastdds_peers.xml
# Pi
export PI_WS=~/LogiCat DOMAIN=31 PC_IP=192.168.50.10
```

- 전용망에서는 멀티캐스트가 양방향으로 통했고(9절), 정적 피어 없이도 탐색이 1 s 안에 됐다. 정적 피어는 Wi-Fi 구간이 있어 그대로 쓴다. 주소는 이제 고정이다.
- PC는 학원 Wi-Fi에도 붙어 있어 DDS가 그쪽으로도 자신을 알린다. 같은 Wi-Fi에서 도메인 31을 쓰는 사람이 있으면 토픽이 섞일 수 있다. 실물 시험 가이드의 도메인 점검은 그대로 한다. PC DDS를 유선으로만 묶는 설정은 하지 않았다.
- `ros2 multicast send/receive`는 PC에서 양방향 모두 실패한다. 이 명령은 인터페이스를 고를 수 없고, PC의 멀티캐스트 기본 경로가 Wi-Fi(`ip route get 225.0.0.1` → `wlp128s20f3`)이기 때문이다. 전용망 점검에는 `tools/dev/net_multicast_test.py`를 쓴다(인터페이스 주소 지정). DDS(Fast DDS)는 인터페이스마다 따로 보내고 받으므로 영향이 없다. PC에 `224.0.0.0/4 dev enp129s0` 경로를 넣으면 이 명령도 통하겠지만, Wi-Fi 쪽 다른 프로그램의 멀티캐스트가 전용망으로 빠지므로 넣지 않았다.

## 9. 시험 결과 (2026-12-12)

통신 (PC 고정 IP 17:53, Pi 전용망 접속 18:09 뒤, 18:10):

| # | 시험 | 결과 |
|---|---|---|
| 1 | PC → 공유기 ping | 손실 0 %, 평균 0.45 ms |
| 2 | PC → Pi ping 20회 | 손실 0 %, 평균 9.7 ms, 최대 102 ms |
| 3 | PC → Pi SSH | 키 로그인 성공, `windforce08-rbp4.local` → 192.168.50.100 |
| 4 | PC 인터넷 | `8.8.8.8` 경로 `wlp128s20f3`, google HTTP 200, NM 연결 상태 full |
| 5 | Pi → PC ping 10회 | 손실 0 %, 평균 4.2 ms |
| 6 | 재부팅 (Pi 18:13, PC 18:14) | PC `robot-lan` 자동 연결·기본 경로 Wi-Fi 하나·인터넷 정상. Pi ROBOT_LAN 자동 접속·192.168.50.100·SSH 정상 |

Pi 신호는 −27 dBm(공유기 가까이)이었다. PC → Pi ping이 가끔 100–240 ms로 튀는데 Pi Wi-Fi 절전 때문으로 보인다(Pi → PC는 4 ms대). 절전을 끄는 `iw`가 Pi에 없어 손대지 않았다.

ROS 2 (도메인 31, 정적 피어·Fast DDS 프로필 없이, 약 18:20):

| 시험 | 결과 |
|---|---|
| 멀티캐스트 225.0.0.1, 인터페이스 지정 (`net_multicast_test.py`) | Pi → PC 5/5, PC → Pi 5/5 |
| `ros2 multicast` (인터페이스 지정 없음) | 양방향 실패 (8절, 정상) |
| `ros2 topic pub` / `echo` | Pi → PC, PC → Pi 모두 수신. PC에서 Pi 노드가 보임 |
| 왕복 64 B, 20 Hz, 200개 (`net_pingpong.py`) | 200/200, 매칭 1.0 s, RTT 최소 2.5 / 중앙 6.5 / 평균 6.8 / p95 8.4 / 최대 43.7 ms |
| 왕복 50 KB, 10 Hz, 100개 | 100/100, RTT 최소 24.2 / 중앙 27.5 / 평균 28.4 / p95 37.3 / 최대 41.5 ms |

시간 동기:

| 시각 | 상태 |
|---|---|
| 18:27–18:44 | PC chrony가 Pi 요청에 응답(Pi에서 Reach 377, PC stratum 3). Pi는 `authselectmode` 기본값(mix)이라 동기하지 않음 (7절) |
| 18:50 | Pi에 `authselectmode ignore`, chrony 재시작 |
| 18:52:57 | Pi `^* 192.168.50.10` 선택, 시계 +7 496 300.5 s(약 87일) step. Pi 시계 2026-12-12, stratum 3 |
| 18:55 | Pi chrony 추정 오차 0.7 ms(RMS 1.2 ms). PC에서 ssh 연결 재사용으로 잰 Pi − PC +0.009 s(왕복 27 ms 측정 편향 포함), 새 연결로 재면 +0.41 s(측정 편향) |
| 19:05 | Pi `wlan0` DNS 끔(7절). 이름 조회 실패 40 s → 0.02 s, chrony 재시작 → 동기 2분 30초 → 4.3 s |
| 19:17 | 로봇 전원을 껐다 켬(Pi 전원을 로봇 전원선 직결로 바꿈). 커널 시작 뒤 14.3 s chrony 시작, 18.2 s ROBOT_LAN 접속·192.168.50.100, **23.0 s PC 시계로 동기**(약 87일 step). 저전압 기록 없음(`rpi_volt` `in0_lcrit_alarm` 0, 커널 경고 없음). OpenCR `/dev/ttyACM0`, LiDAR `/dev/ttyUSB0`, D435 모두 보임 |

처리량 (TCP 6 s, 19:0x, Python 소켓): Pi → PC 49.8 Mbit/s, PC → Pi 53.6 Mbit/s. 학원 Wi-Fi에서는 PC 쪽으로 약 11 Mbit/s였다(`turtlebot3_manipulation_bringup/config/d435.yaml` 주석, 2026-12-10). PC로 가는 15 Hz 카메라 relay(색 JPEG 90 + compressedDepth, 약 11 Mbit/s)가 들어갈 여유가 있다.

**실물 bringup 상태 (19:39–19:42, `robot.launch.py mode:=hardware camera:=true`, 기본 `robot:=team`).** 같은 측정 스크립트를 PC와 Pi에서 따로 돌려 비교했다. 지연은 `수신 시각 − header.stamp`이다(두 시계는 chrony로 맞춤).

| 토픽 | PC 수신 Hz | PC 지연 중앙 / p95 ms | Pi 안 Hz | Pi 안 지연 중앙 / p95 ms |
|---|---|---|---|---|
| `/scan` | 10.0 | 108 / 128 | 10.0 | 101 / 106 |
| `/odom` | 21.0 | 5.3 / 27 | 21.1 | 1.9 / 7.7 |
| `/joint_states`, `/imu` | 21.0 | 5.2 / 27 | 21.1 | 3.0–3.4 / 8–9 |
| `/camera/relay/color/image_raw/compressed` | 10.6 (5.3 Mbit/s) | 252 / 299 | 10.9 | 248 / 257 |
| `/camera/relay/aligned_depth_to_color/image_raw/compressedDepth` | 10.6 (5.4 Mbit/s) | 269 / 315 | 10.9 | 252 / 262 |

- 네트워크가 더하는 지연은 중앙값 4–17 ms다. 카메라의 약 250 ms 지연과 10.9 Hz(설정 15 Hz)는 Pi 안에서 이미 그렇다. realsense 노드가 CPU 한 코어를 다 쓴다(12-11 학원 Wi-Fi 측정과 같은 병목: `docs/WORKING-STATUS.local.md`).
- `/odom`·`/joint_states` 21 Hz는 Pi에서도 같다. controller_manager 50 Hz가 OpenCR 읽기 overrun으로 다 못 돈다(네트워크와 무관).
- 카메라 relay가 도는 상태에서 `net_pingpong.py` 64 B 20 Hz 400개: 400/400, 왕복 중앙 6.1 ms, p95 9.1 ms, 최대 25.0 ms. 12-11 학원 Wi-Fi에서 JPEG 90 relay를 돌릴 때는 왕복 평균 442 ms, 손실 46 %였다.
- Pi 저전압 기록 없음(모터 토크·카메라 켠 상태), CPU 56 °C, `/battery_state` 12.0 V.

**카메라 부하 시험: 학원 Wi-Fi(12-11)와 비교 (19:51–19:55).** 12-11과 같은 스크립트 `real_2026-12-11/camera_fps_check.py`(저장소 밖, 우리 PC)로 쟀다. 같은 bringup 구성(팀 기본: 카메라 30 fps, JPEG 90(`ros2 param get`으로 확인), PC용 relay 15 Hz)에 같은 `/detect` 서버 설정(`detect_20261211.yaml` + relay 토픽, reliable, 요청 때만 구독)을 썼다. 단계도 같다. idle 20 s(카메라 구독 없음) → color 30 s(color만 구독, VLA·RViz와 같은 부하) → search 90 s(color 구독 + `/detect` 5번 연달아·8 s 쉼 반복, 미션 탐색 모양) → both 60 s(color 구독 + `/detect` 쉬지 않고). 로봇은 움직이지 않았다. ping은 PC → Pi 0.2 s 간격이고, 끊김은 `/scan`·`/joint_states` 간격이 0.5 s를 넘은 횟수다(하드웨어 감시 H05 기준).

| 단계 | 항목 | 학원 Wi-Fi (12-11 14:50·15:04, 2번) | 전용망 (12-12 19:51) |
|---|---|---|---|
| idle | ping 평균 / 최대 | 11–12 / 40–55 ms | 2.7 / 8.2 ms |
| color | ping 평균 / 최대 | 31–38 / 70–129 ms | 5.2 / 20.5 ms |
| | PC 수신 | 8.6–10.1 Mbit/s | 5.9 Mbit/s |
| | color 수신 / 지연 중앙 | 10.1–11.2 Hz / 0.31 s | 10.6 Hz / 0.27 s |
| search | ping 평균 / 최대 / 손실 | **438–442 / 625–677 ms / 44–46 %** | 12.1 / 123 ms / 0 % |
| | `/scan` 끊김 | 1–4번 | 0 |
| | PC 수신 | 16.7–17.1 Mbit/s | 13.6 Mbit/s |
| | color 수신 / 지연 중앙 | 7.8–8.6 Hz / 0.76–0.82 s | 10.1 Hz / 0.25 s |
| | `/detect` 한 번 평균 (최대) | 1.27–1.41 s (3.1–4.5 s) | 0.87 s (1.7 s) |
| both | ping 평균 / 최대 / 손실 | **558–566 / 665–669 ms / 51 %** | 18.6 / 99 ms / 0 % |
| | `/scan` 끊김 | 0 | 0 |
| | PC 수신 | 17.1–18.0 Mbit/s | 17.0 Mbit/s |
| | color 수신 / 지연 중앙 | 8.0–8.2 Hz / 0.79–0.83 s | 10.3 Hz / 0.27 s |
| | `/detect` 한 번 평균 (최대) | 1.27–2.18 s (2.1–8.2 s) | 0.81 s (2.2 s) |

- 학원 Wi-Fi는 PC 수신이 약 17 Mbit/s에서 포화됐다. ping이 0.5 s대로 오르고, 손실이 절반이었고, `/scan`이 끊겼다. 전용망은 같은 17 Mbit/s(both)에서 ping 평균 19 ms, 손실 0, 끊김 0이다. 처리량 상한이 약 50 Mbit/s라 여유가 있다(위 TCP 측정).
- 그래서 12-11에 bringup마다 하던 JPEG 품질 60 낮추기(`ros2 param set /camera camera.color.image_raw.compressed.jpeg_quality 60`)는 전용망에서는 하지 않아도 된다. 12-11 Wi-Fi에서 JPEG 60으로 잰 값(search ping 평균 38 ms, 최대 138 ms, `/detect` 0.89 s)보다도 오늘 JPEG 90이 낫다.
- 카메라 relay가 약 10.5 Hz(설정 15 Hz)이고 지연이 약 0.25 s인 것은 그대로다. Pi 안의 realsense 처리 스레드 병목이라(위 "실물 bringup 상태") 네트워크를 바꿔도 나아지지 않는다. `/detect` 0.8 s대도 대부분 이 relay에서 프레임 5장을 모으는 시간이다.
- 한계: 오늘은 로봇이 미로 밖이라 카메라 화면이 달랐다. color 한 장이 61 KB로, 12-11의 96–101 KB보다 작았다. 그래서 같은 단계의 PC 수신량이 다르다. 같은 부하끼리 비교하려면 PC 수신 17 Mbit/s 줄(12-11 search·both, 오늘 both)을 본다. 오늘 both에서 `/detect`가 F12(바닥 평면 못 찾음)로 3번 실패한 것도 화면 때문이다. 통신 문제가 아니다.
- 기록: `real_2026-12-12/logs/camera_lan_relay15_jpeg90_20261212_195457.txt`, 12-11은 `real_2026-12-11/logs/camera_relay15_jpeg90_20261211_145021.txt`·`camera_relay15_jpeg90_b_20261211_150455.txt`(모두 저장소 밖, 우리 PC).

## 10. 시험 도구

`tools/dev/`에 있다. Pi에는 `ssh ... 'python3 - 인자' < 파일`로 보내 실행할 수 있다.

```bash
# 멀티캐스트: PC 수신, Pi 송신 (반대 방향은 역할만 바꿈)
python3 src/tools/dev/net_multicast_test.py recv 192.168.50.10 &
ssh windforce08@192.168.50.100 'python3 - send 192.168.50.100' < src/tools/dev/net_multicast_test.py; wait

# ROS 2 왕복: Pi pong, PC ping
ssh windforce08@192.168.50.100 'source /opt/ros/lyrical/setup.bash; export ROS_DOMAIN_ID=31; timeout 60 python3 - pong' < src/tools/dev/net_pingpong.py &
python3 src/tools/dev/net_pingpong.py ping 20 64 200
```

## 11. 장애·복구

| 증상 | 볼 것 | 조치 |
|---|---|---|
| PC 인터넷이 안 됨 | `ip route`에 enp129s0 default가 있는지 | `robot-lan`의 `ipv4.never-default` 확인. 급하면 `nmcli con down robot-lan` |
| http://192.168.50.1 이 안 열림 | `nmcli device status`에서 enp129s0이 `robot-lan`인지 | 아니면 `nmcli con up robot-lan` |
| Pi가 ROBOT_LAN에 안 붙음 | Pi 모니터에서 `journalctl -u netplan-wpa-wlan0 -n 30` (암호가 틀리면 4-Way Handshake 실패·WRONG_KEY) | 암호 고치고 `sudo netplan apply`, 또는 아래 되돌리기 |
| Pi 주소가 .100이 아님 | 공유기 고정 할당의 MAC이 `wlan0`(…:02)인지 | 고치고 Pi `sudo networkctl renew wlan0` 또는 재부팅 |
| Pi 시계가 틀림 | `chronyc -n sources`, `date` | 7절 설정 확인 후 `sudo chronyc makestep` |
| 공유기 설정이 꼬임·관리자 암호 분실 | — | 리셋 버튼으로 공장 초기화(다시 192.168.0.1) → PC는 잠시 `nmcli con up wired-lan`으로 DHCP를 받아 3절부터 다시 → `nmcli con up robot-lan` |
| DDS 노드가 서로 안 보임 | 양쪽 `ROS_DOMAIN_ID`, 시계, `net_multicast_test.py`, `ROS_STATIC_PEERS` | 정적 피어는 PC=192.168.50.100, Pi=192.168.50.10 |

전부 되돌리기:

```bash
# PC
nmcli connection up wired-lan; nmcli connection delete robot-lan
nmcli connection modify pi-direct connection.autoconnect yes        # 원래 값
sudo apt install systemd-timesyncd                                  # chrony 가 빠지고 원래 시간 동기로
# Pi (모니터에서)
sudo mv /etc/netplan/60-robot-lan.yaml /etc/netplan/60-robot-lan.yaml.off
sudo mv /etc/netplan/50-cloud-init.yaml.bak /etc/netplan/50-cloud-init.yaml
sudo rm /etc/cloud/cloud.cfg.d/99-disable-network-config.cfg
sudo rm /etc/chrony/sources.d/robot-lan.sources /etc/chrony/conf.d/robot-lan.conf
sudo netplan apply && sudo systemctl restart chrony
```

우리 PC의 백업: `~/Documents/network-backup-20261212/`(NM 프로필 `wired-lan`·`pi-direct`·학원 Wi-Fi(암호 제외), `ip addr`·`ip route`, 도메인 31을 넣기 전 `~/.bashrc`). Pi의 원래 netplan은 `/etc/netplan/50-cloud-init.yaml.bak`, DNS를 끄기 전 전용망 설정은 `/etc/netplan/60-robot-lan.yaml.bak-dns`이다.
