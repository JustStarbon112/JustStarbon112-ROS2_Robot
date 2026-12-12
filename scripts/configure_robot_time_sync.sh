#!/usr/bin/env bash
set -euo pipefail

# Keep the Pi's ROS wall clock aligned with the laptop over the existing
# point-to-point TUN. chronyd serves laptop time to the Pi; systemd-timesyncd
# remains the Pi's sole clock client. WSL may not run systemd, so start
# chronyd directly when its service manager is unavailable.

PI_HOST="${MECANUM_PI_HOST:-quan@10.200.0.2}"
LOCAL_CONF="/tmp/mecanum-laptop-ntp.conf"
REMOTE_CONF="/tmp/mecanum-pi-timesyncd.conf"
CHRONY_BACKUP="/etc/chrony/chrony.conf.mecanum-backup"

# Chu kỳ hỏi giờ ngắn: mặc định timesyncd giãn tới 2048 s (34 phút) ⇒ đo 2026-11-18 Pi lệch +137 ms dù báo "synced".
PI_TIMESYNCD_CONF='[Time]
NTP=10.200.0.1
FallbackNTP=
PollIntervalMinSec=16
PollIntervalMaxSec=64'

# --fix-laptop-chrony: chronyd -x vẫn cộng tần số trong driftfile vào giờ nó PHÁT cho Pi ⇒ đo 2026-11-18 giờ phát lệch
# đồng hồ hệ thống WSL ~100 ms (Pi tin là đã đồng bộ, NTP chỉ báo -3 ms). Bỏ driftfile ⇒ chronyd phát đúng đồng hồ WSL.
# Không đụng đồng hồ laptop; an toàn khi app đang chạy (Pi tự slew lại trong vài phút).
if [[ "${1:-}" == "--fix-laptop-chrony" ]]; then
    sudo sed -i '/^driftfile/d' /etc/chrony/chrony.conf
    sudo rm -f /var/lib/chrony/chrony.drift
    if ! sudo systemctl restart chrony 2>/dev/null; then
        sudo pkill -x chronyd || true
        sleep 1
        sudo chronyd -F 1 -x -f /etc/chrony/chrony.conf
    fi
    printf '%s\n' "$PI_TIMESYNCD_CONF" | ssh "$PI_HOST" 'cat > /tmp/mecanum-pi-timesyncd.conf && sudo install -D -m 0644 /tmp/mecanum-pi-timesyncd.conf /etc/systemd/timesyncd.conf.d/99-mecanum.conf && sudo systemctl restart systemd-timesyncd'
    echo "Đã sửa chronyd laptop + chu kỳ hỏi giờ Pi. Đo lại sau ~3 phút: scripts/measure_pi_clock_offset.py"
    exit 0
fi

# --pi-poll-only: chỉ đổi cấu hình timesyncd trên Pi (chronyd laptop đã chạy). An toàn khi app đang chạy:
# lệch < 0.4 s thì timesyncd chỉnh từ từ (slew), không nhảy giờ.
if [[ "${1:-}" == "--pi-poll-only" ]]; then
    printf '%s\n' "$PI_TIMESYNCD_CONF" | ssh "$PI_HOST" 'cat > /tmp/mecanum-pi-timesyncd.conf && sudo install -D -m 0644 /tmp/mecanum-pi-timesyncd.conf /etc/systemd/timesyncd.conf.d/99-mecanum.conf && sudo systemctl restart systemd-timesyncd && sleep 3 && timedatectl timesync-status | grep -E "Server|Offset|Poll"'
    exit $?
fi

ros_running=0
for proc in /proc/[0-9]*; do
    pid=${proc##*/}
    [[ "$pid" == "$$" ]] && continue
    args=$(tr '\0' ' ' <"$proc/cmdline" 2>/dev/null || true)
    case "$args" in
        *"python3 app.py"*|*"robot_controller"*|*"state_estimation.launch.py"*)
            ros_running=1
            break
            ;;
    esac
done
if [[ "$ros_running" == "1" ]]; then
    echo "Dừng app.py/ROS trước khi đồng bộ giờ Pi; bước đầu có thể chỉnh clock vài giờ." >&2
    exit 2
fi

if ! ip -4 route get 10.200.0.2 | grep -q 'dev tun0'; then
    echo "Không thấy route tunnel tun0 tới Pi (10.200.0.2). Hãy khởi động tunnel trước." >&2
    exit 1
fi

sudo -v
if ! command -v chronyd >/dev/null 2>&1 || ! command -v chronyc >/dev/null 2>&1; then
    sudo apt-get install -y chrony
fi

cat >"$LOCAL_CONF" <<'EOF'
# Serve the laptop's own wall clock to Pi over the point-to-point TUN.
# Do not load Ubuntu's public NTP pools here: ROS on WSL uses the local
# system clock, and the Pi must use that exact same clock domain.
logdir /var/log/chrony
pidfile /run/chrony/chronyd.pid
local stratum 10
allow 10.200.0.2/32
bindaddress 10.200.0.1
cmdport 0
EOF
sudo test -e "$CHRONY_BACKUP" || sudo cp -a /etc/chrony/chrony.conf "$CHRONY_BACKUP"
sudo install -m 0644 "$LOCAL_CONF" /etc/chrony/chrony.conf
if sudo systemctl enable --now chrony >/dev/null 2>&1 \
    && sudo systemctl restart chrony >/dev/null 2>&1; then
    :
else
    sudo pkill -x chronyd >/dev/null 2>&1 || true
    sudo chronyd -f /etc/chrony/chrony.conf
fi
if ! sudo chronyc tracking >/dev/null 2>&1; then
    echo "chronyd không chạy hoặc không phản hồi; chưa thể cấp NTP cho Pi." >&2
    exit 1
fi
tracking=$(sudo chronyc tracking)
if ! grep -q 'Reference ID.*7F7F0101' <<<"$tracking" \
    || ! grep -q 'Stratum *: 10' <<<"$tracking"; then
    echo "chronyd không dùng đồng hồ cục bộ của laptop; từ chối đồng bộ Pi theo nguồn giờ khác." >&2
    exit 1
fi

printf '%s\n' "$PI_TIMESYNCD_CONF" >"$REMOTE_CONF"
scp -q "$REMOTE_CONF" "$PI_HOST:/tmp/mecanum-pi-timesyncd.conf"
ssh -t "$PI_HOST" 'sudo install -D -m 0644 /tmp/mecanum-pi-timesyncd.conf /etc/systemd/timesyncd.conf.d/99-mecanum.conf && sudo timedatectl set-ntp true && sudo systemctl restart systemd-timesyncd'

echo "Đang chờ Pi đồng bộ qua NTP tunnel..."
for _ in $(seq 1 90); do
    status=$(ssh -o BatchMode=yes "$PI_HOST" 'timedatectl show -p NTPSynchronized --value; timedatectl timesync-status' 2>/dev/null || true)
    state=$(head -n 1 <<<"$status")
    packets=$(awk '$1 == "Packet" && $2 == "count:" {print $3}' <<<"$status")
    offset_ms=$(awk '
        $1 == "Offset:" {
            value = $2
            if (value ~ /ms$/) { sub(/ms$/, "", value); print value }
            else if (value ~ /us$/) { sub(/us$/, "", value); print value / 1000 }
            else if (value ~ /s$/) { sub(/s$/, "", value); print value * 1000 }
        }
    ' <<<"$status")
    if [[ "$state" == "yes" && "$packets" =~ ^[0-9]+$ && "$packets" -ge 2 ]] \
        && [[ "$offset_ms" =~ ^[-+]?[0-9]*\.?[0-9]+$ ]] \
        && awk -v offset="$offset_ms" 'BEGIN { exit (offset > -50 && offset < 50) ? 0 : 1 }'; then
        ssh -o BatchMode=yes "$PI_HOST" 'date +"Pi time: %F %T %Z"; timedatectl timesync-status'
        echo "Pi đã đồng bộ thời gian qua 10.200.0.1. Có thể chạy lại python3 app.py."
        exit 0
    fi
    sleep 2
done

echo "Pi chưa xác nhận đồng bộ; xem timedatectl timesync-status và chrony trên WSL." >&2
exit 1
