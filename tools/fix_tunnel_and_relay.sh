#!/usr/bin/env bash
# ============================================================================
# fix_tunnel_and_relay.sh — Chẩn đoán + phục hồi tunnel Pi / relay / DDS trên WSL.
#
#   bash tools/fix_tunnel_and_relay.sh          # chẩn đoán + sửa những chỗ có thể
#   bash tools/fix_tunnel_and_relay.sh --check  # chỉ kiểm tra, không đổi gì
#
# KHÔNG cần sudo cho hầu hết các bước (sudoers đã cho NOPASSWD riêng lệnh
# systemctl {start,stop,restart,status} pi-tunnel.service + ip link delete tun0).
# Chỉ relay.service và timer cần mật khẩu sudo nếu muốn dừng thủ công — thường
# không cần vì relay đã tự xử lý khi port 2222 bận (xem bên dưới).
#
# --- Nguyên nhân lỗi đã gặp 2026-11-21 -------------------------------------
# 1. WSL localhostForwarding (hoặc netsh portproxy) đã phục vụ 127.0.0.1:2222
#    → pi_portproxy_relay.py cũ bind() → "Address already in use" → crashloop
#    (Restart=always, mỗi ~3 s một lần, restart counter tăng đều).
# 2. pi-tunnel.service có `Requires=pi-portproxy-relay.service`. Mỗi lần relay
#    restart, systemd kéo tunnel xuống theo → tun0 bị xóa → mất đường 10.200.0.2
#    → SSH timeout / "Không khởi động lại được gateway Pi".
# 3. DDS participant trên Pi được tạo lúc tunnel đang DOWN nên không đăng ký
#    với discovery server 10.200.0.1:11812 → "Publisher count: 0" dù topic có tên.
#
# --- Cách sửa ---------------------------------------------------------------
# * ~/.local/bin/pi_portproxy_relay.py: nếu port 2222 bận thì KHÔNG exit (exit
#   làm service bị coi là stopped → kéo tunnel xuống), mà giữ tiến trình sleep
#   để service ở trạng thái active, thỏa mãn `Requires=`. Khi port trống (WSL
#   NAT thật, không có portproxy) thì relay bind và chạy bình thường.
# * Restart pi-tunnel.service (NOPASSWD) để tun0 lên lại.
# * Restart container mecanum_hardware_gateway trên Pi (sudo -n) để tạo DDS
#   participant mới đăng ký lại discovery server.
# ============================================================================
set -uo pipefail

WORKSPACE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
RELAY_SCRIPT="$HOME/.local/bin/pi_portproxy_relay.py"
PI_TUNNEL_REMOTE="10.200.0.2"
PI_WLAN_IP="192.168.137.67"
RELAY_PORT=2222
CHECK_ONLY=0
[ "${1:-}" = "--check" ] && CHECK_ONLY=1

ok()   { printf '  \033[32m✓\033[0m %s\n' "$*"; }
warn() { printf '  \033[33m⚠\033[0m %s\n' "$*"; }
err()  { printf '  \033[31m✗\033[0m %s\n' "$*"; }
step() { printf '\n== %s ==\n' "$*"; }

# ---------------------------------------------------------------------------
# 1/ Chẩn đoán
# ---------------------------------------------------------------------------
step "1/ Chẩn đoán"
echo "--- relay service ---"
systemctl status pi-portproxy-relay.service --no-pager 2>&1 | grep -E "Active:|Process:|Main PID:" || true
echo "--- tunnel service ---"
systemctl status pi-tunnel.service --no-pager 2>&1 | grep -E "Active:|Main PID:" || true
echo "--- tun0 ---"
ip -brief addr show tun0 2>/dev/null || echo "  tun0 KHÔNG tồn tại"
echo "--- route tới Pi ---"
ip route get "$PI_TUNNEL_REMOTE" 2>/dev/null || echo "  không có route"
echo "--- port $RELAY_PORT ---"
if timeout 3 bash -c "exec 3<>/dev/tcp/127.0.0.1/$RELAY_PORT" 2>/dev/null; then
    ok "port $RELAY_PORT có người phục vụ (Windows portproxy / relay)"
else
    warn "port $RELAY_PORT trống (relay sẽ phải bind)"
fi

if (( CHECK_ONLY )); then
    echo; echo "(--check: không đổi gì)"; exit 0
fi

# ---------------------------------------------------------------------------
# 2/ Đảm bảo relay script có guard "port bận → sleep" (durable)
# ---------------------------------------------------------------------------
step "2/ Kiểm tra guard trong $RELAY_SCRIPT"
if [[ -f "$RELAY_SCRIPT" ]] && grep -q "port_in_use" "$RELAY_SCRIPT" && grep -q "time.sleep(3600)" "$RELAY_SCRIPT"; then
    ok "Guard 'port bận → sleep' đã có"
else
    err "Thiếu guard — hãy cập nhật ~/.local/bin/pi_portproxy_relay.py theo tools/TUNNEL.md"
    echo "   (relay exit khi port bận → pi-tunnel.service bị Requires= kéo xuống)"
    exit 1
fi

# ---------------------------------------------------------------------------
# 3/ Restart tunnel nếu tun0 không đúng / route không đi qua tun0
# ---------------------------------------------------------------------------
step "3/ Đảm bảo tunnel lên"
ROUTE_OK=0
ip route get "$PI_TUNNEL_REMOTE" 2>/dev/null | grep -q "dev tun0" && ROUTE_OK=1
if (( ROUTE_OK )) && ip -brief addr show tun0 2>/dev/null | grep -q "10.200.0.1"; then
    ok "tun0 UP, route đúng"
else
    warn "tun0/route sai → restart pi-tunnel.service"
    sudo -n /usr/bin/systemctl restart pi-tunnel.service 2>&1 && ok "Đã restart tunnel" || err "Không restart được (cần sudo NOPASSWD cho pi-tunnel.service)"
    sleep 5
fi

echo "--- kiểm tra lại ---"
ip -brief addr show tun0 2>/dev/null || echo "  tun0 vẫn chưa có"
ip route get "$PI_TUNNEL_REMOTE" 2>/dev/null || true
timeout 5 bash -c "exec 3<>/dev/tcp/$PI_TUNNEL_REMOTE/22" 2>/dev/null && ok "SSH Pi:22 qua tunnel MỞ" || err "SSH Pi:22 qua tunnel ĐÓNG"

# ---------------------------------------------------------------------------
# 4/ Restart DDS participant trên Pi (fresh registration với discovery server)
# ---------------------------------------------------------------------------
step "4/ Restart DDS participant trên Pi"
if timeout 8 ssh -o BatchMode=yes -o ConnectTimeout=6 quan@"$PI_TUNNEL_REMOTE" \
    "sudo -n docker restart mecanum_hardware_gateway >/dev/null 2>&1 && echo OK" 2>/dev/null | grep -q OK; then
    ok "Đã restart container gateway trên Pi"
    echo "   Đợi 12 s cho node ROS khởi động..."
    sleep 12
else
    err "Không restart được gateway trên Pi (kiểm tra SSH / sudo -n trên Pi)"
fi

# ---------------------------------------------------------------------------
# 5/ Verify DDS topics
# ---------------------------------------------------------------------------
step "5/ Kiểm tra DDS topics (cần source ROS + profile laptop)"
if [[ -f /opt/ros/humble/setup.bash ]]; then
    # shellcheck disable=SC1091
    source /opt/ros/humble/setup.bash 2>/dev/null
    export ROS_DOMAIN_ID=17 ROS_DISCOVERY_SERVER="10.200.0.1:11812" ROS_SUPER_CLIENT=TRUE
    export FASTRTPS_DEFAULT_PROFILES_FILE="$WORKSPACE/tools/fastdds/laptop.xml"
    ros2 daemon stop >/dev/null 2>&1
    sleep 2
    for topic in /scan_full /imu/data_raw /robot/hardware/status \
                 /robot/bridge/esp32/rx /robot/bridge/stm32/rx; do
        printf '  %-38s ' "$topic"
        timeout 10 ros2 topic info "$topic" 2>&1 | grep -E "Publisher count" | tr -d '\n'
        echo
    done
else
    warn "Không thấy /opt/ros/humble/setup.bash — bỏ qua verify DDS"
fi

echo; echo "=== XONG ==="
echo "Nếu mọi topic có 'Publisher count: 1' ⇒ chạy lại: python3 app.py"
echo "Nếu vẫn lỗi: journalctl -u pi-tunnel.service -n 30 ; docker logs mecanum_hardware_gateway --tail 30"
