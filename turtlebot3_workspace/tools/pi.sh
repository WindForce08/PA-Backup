#!/usr/bin/env bash
# Upload / build / run this workspace on the robot Pi.
#
#   tools/pi.sh find            find the Pi address (read only)
#   tools/pi.sh check           Pi state: ROS, OpenCR port, workspace, tmux (read only)
#   tools/pi.sh preview         what sync would change (read only, rsync dry run)
#   tools/pi.sh sync            copy src/ to the Pi workspace (never deletes Pi files)
#   tools/pi.sh build [PKG..]   colcon build on the Pi (default: bringup)
#   tools/pi.sh start [ARGS..]  start bringup in tmux "tb3_bringup" (hardware:=opencr lidar:=true;
#                               ARGS override them, e.g. lidar:=false)
#   tools/pi.sh log             show the last bringup output (read only)
#   tools/pi.sh stop            Ctrl-C the bringup tmux window (the node stops the wheels)
#
# PI_IP=<addr> overrides the address. The Pi is accepted only when its ssh host
# key matches $PI_NAME in ~/.ssh/known_hosts.
# The Pi's ~/.bashrc loads another workspace (waffle_mpx), so every remote
# command runs in a clean "bash --norc" with only /opt/ros/lyrical.
set -u
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
WS=$(dirname "$HERE")
source "$HERE/pi.conf"

SSH_OPTS=(-o BatchMode=yes -o ConnectTimeout=5 -o HostKeyAlias="$PI_NAME" -o StrictHostKeyChecking=yes)

is_our_pi() { timeout 8 ssh "${SSH_OPTS[@]}" "$PI_USER@$1" hostname 2>/dev/null; }

find_pi() {
  local ip h
  if [ -n "${PI_IP:-}" ]; then
    is_our_pi "$PI_IP" >/dev/null && { echo "$PI_IP"; return 0; }
    echo "PI_IP=$PI_IP is not our Pi (host key mismatch or unreachable)" >&2; return 1
  fi
  ip=$(timeout 3 getent ahostsv4 "$PI_NAME" | awk 'NR==1{print $1}')
  [ -n "$ip" ] && is_our_pi "$ip" >/dev/null && { echo "$ip"; return 0; }
  # Raspberry Pi MAC prefixes in the ARP table, then a ping sweep of our own subnet
  local net
  net=$(ip -4 route get 1.1.1.1 2>/dev/null | awk '{for(i=1;i<=NF;i++) if($i=="src") print $(i+1)}' | cut -d. -f1-3)
  for pass in arp sweep; do
    if [ "$pass" = sweep ] && [ -n "$net" ]; then
      echo "sweeping $net.0/24 ..." >&2
      for i in $(seq 1 254); do ping -c1 -W1 "$net.$i" >/dev/null 2>&1 & done; wait 2>/dev/null
    fi
    while read -r ip _; do
      timeout 2 bash -c "</dev/tcp/$ip/22" 2>/dev/null || continue
      h=$(is_our_pi "$ip") && { echo "$ip"; return 0; }
    done < <(ip neigh | grep -iE 'lladdr (dc:a6:32|e4:5f:01|d8:3a:dd|b8:27:eb|2c:cf:67|28:cd:c1|88:a2:9e)')
  done
  echo "Pi not found: is it on, and on the same Wi-Fi?" >&2
  return 1
}

PI_ADDR=""
need_pi() { [ -n "$PI_ADDR" ] || PI_ADDR=$(find_pi) || exit 1; }
remote() { need_pi; ssh "${SSH_OPTS[@]}" "$PI_USER@$PI_ADDR" "$@"; }
# Run a command on the Pi in a clean ROS shell.
remote_ros() {
  remote "bash --norc --noprofile -c $(printf %q "source /opt/ros/lyrical/setup.bash && cd $PI_WS && $1")"
}
pc_ip() { ip -4 route get "$PI_ADDR" | awk '{for(i=1;i<=NF;i++) if($i=="src") print $(i+1)}'; }

cmd=${1:-check}; shift || true
case "$cmd" in
  find)
    need_pi; echo "Pi: $PI_ADDR"
    ;;
  check)
    need_pi; echo "Pi: $PI_ADDR"
    remote "uptime -p; ls /opt/ros; echo '-- OpenCR'; ls -l $OPENCR_PORT 2>&1;
            echo '-- workspace'; ls $PI_WS/src 2>&1; ls -d $PI_WS/install/*/ 2>/dev/null;
            echo '-- tmux'; tmux ls 2>&1; true"
    ;;
  preview)
    need_pi
    rsync -anic --out-format='%i %n' -e "ssh ${SSH_OPTS[*]}" "$WS/src/" "$PI_USER@$PI_ADDR:$PI_WS/src/"
    ;;
  sync)
    need_pi
    remote "mkdir -p $PI_WS/src"
    rsync -aic --out-format='%i %n' -e "ssh ${SSH_OPTS[*]}" "$WS/src/" "$PI_USER@$PI_ADDR:$PI_WS/src/"
    echo "synced $(git -C "$WS" rev-parse --short HEAD 2>/dev/null) + working tree -> $PI_ADDR:$PI_WS/src"
    ;;
  build)
    pkgs=${*:-bringup}
    # Pi 4: one compile job at a time is the safe choice.
    remote_ros "MAKEFLAGS=-j2 colcon build --packages-select $pkgs --parallel-workers 1 2>&1 | tail -20"
    ;;
  start)
    need_pi
    if remote "tmux has-session -t $TMUX_SESSION 2>/dev/null"; then
      echo "tmux session $TMUX_SESSION is already running (tools/pi.sh stop first)"; exit 1
    fi
    remote "ls $OPENCR_PORT >/dev/null 2>&1" || { echo "OpenCR $OPENCR_PORT not on the Pi"; exit 1; }
    peer=$(pc_ip)
    log="~/tb3_bringup_\$(date +%Y%m%d_%H%M%S).log"
    inner="source /opt/ros/lyrical/setup.bash && source $PI_WS/install/setup.bash && \
export ROS_DOMAIN_ID=$TB3_DOMAIN ROS_STATIC_PEERS=$peer RMW_IMPLEMENTATION=rmw_fastrtps_cpp && \
unset ROS_AUTOMATIC_DISCOVERY_RANGE ROS_LOCALHOST_ONLY && \
ros2 launch bringup bringup.launch.py hardware:=opencr port:=$OPENCR_PORT lidar:=true $* 2>&1 | tee $log"
    remote "tmux new-session -d -s $TMUX_SESSION $(printf %q "bash --norc --noprofile -c $(printf %q "$inner")")"
    echo "started on $PI_ADDR (domain $TB3_DOMAIN, peer $peer). Watch: tools/pi.sh log"
    ;;
  log)
    remote "tmux capture-pane -p -t $TMUX_SESSION 2>/dev/null | grep -v '^\$' | tail -${N:-25} || echo 'no session'"
    ;;
  stop)
    # Only Ctrl-C into our own session: never kill-server (other sessions may run).
    remote "tmux send-keys -t $TMUX_SESSION C-c 2>/dev/null && echo 'sent Ctrl-C' || echo 'no session'"
    ;;
  *)
    sed -n '2,15p' "${BASH_SOURCE[0]}"; exit 2
    ;;
esac
