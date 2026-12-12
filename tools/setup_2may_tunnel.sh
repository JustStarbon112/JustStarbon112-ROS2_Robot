#!/bin/bash
# ============================================================================
# Kết nối MÁY 1 (WSL2)  <->  MÁY 2 (Ubuntu 192.168.137.168)
# bằng cách định tuyến vòng qua Pi, dùng luôn tunnel tun0 sẵn có:
#
#   máy 1 (10.200.0.1)  --tun0-->  Pi (10.200.0.2 / wlan0 192.168.137.67)
#                                                   |
#                                                   v  (cùng hotspot)
#                                       máy 2 (192.168.137.168)
#
# Pi ping được máy 2, nên chỉ cần 3 việc:
#   [máy 1] route 192.168.137.0/24 -> qua tun0
#   [Pi]    ip_forward=1 + mở FORWARD tun0<->wlan0 (kể cả khi Docker đặt DROP)
#   [máy 2] route 10.200.0.0/30    -> qua 192.168.137.67
#
# Script này chạy TRÊN MÁY 1 (sẽ hỏi mật khẩu sudo máy 1 và sudo của Pi).
# Nó tự làm 2 bước đầu và IN RA lệnh cho máy 2.
#
# Cách dùng:
#   ./tools/setup_2may_tunnel.sh            # dựng + kiểm tra
#   ./tools/setup_2may_tunnel.sh --check    # chỉ kiểm tra, không đổi gì
#
# Biến có thể đặt trước:
#   M2_IP          IP máy 2            (mặc định 192.168.137.168)
#   PI_WAN_IP      IP wlan0 của Pi     (mặc định 192.168.137.67)
#   MECANUM_PI_HOST  user@host để ssh  (mặc định quan@192.168.137.67)
#   TUN_IF         tên tunnel          (mặc định tun0)
# ============================================================================
set -u

PI_HOST="${MECANUM_PI_HOST:-quan@192.168.137.67}"
M2_IP="${M2_IP:-192.168.137.168}"
PI_WAN_IP="${PI_WAN_IP:-192.168.137.67}"
POINT="${POINT:-10.200.0.2}"        # đầu Pi của tunnel
SUBNET="${SUBNET:-10.200.0.0/30}"   # dải IP của tunnel
TUN_IF="${TUN_IF:-tun0}"
M2_SUBNET="${M2_SUBNET:-192.168.137.0/24}"
CHECK_ONLY=0
[ "${1:-}" = "--check" ] && CHECK_ONLY=1

hr() { printf '%s\n' "------------------------------------------------------------"; }
step() { echo; echo "== $* =="; }

echo "Kết nối máy 1 <-> máy 2 qua Pi"
echo "  máy 2        : $M2_IP"
echo "  Pi wlan0     : $PI_WAN_IP   (ssh: $PI_HOST)"
echo "  Pi $TUN_IF     : $POINT   (dải $SUBNET)"
[ "$CHECK_ONLY" = 1 ] && echo "  (chế độ --check: chỉ kiểm tra)"

# ---------------------------------------------------------------------------
step "0/3 [MÁY 1] kiểm tra tunnel $TUN_IF"
if ip link show "$TUN_IF" >/dev/null 2>&1; then
    echo "  OK: $TUN_IF tồn tại — $(ip -4 addr show "$TUN_IF" | awk '/inet /{print $2}')"
else
    echo "  !! CHƯA có $TUN_IF. Tunnel tới Pi chưa bật."
    echo "     (Tunnel này do dịch vụ WSL<->Pi dựng sẵn; bật nó trước rồi chạy lại.)"
fi

# ---------------------------------------------------------------------------
step "1/3 [MÁY 1] route tới máy 2 qua $TUN_IF"
if [ "$CHECK_ONLY" = 1 ]; then
    ip route show "$M2_IP" | grep -q . && echo "  OK: đã có route" || echo "  !!! thiếu route tới $M2_IP"
else
    sudo sysctl -w net.ipv4.ip_forward=1 >/dev/null
    if ip route show "$M2_IP/32" 2>/dev/null | grep -q "$M2_IP"; then
        echo "  -> route /32 đã có sẵn"
    else
        sudo ip route add "$M2_IP/32" via "$POINT" dev "$TUN_IF" \
            && echo "  -> đã thêm route /32" || echo "  !! thêm route /32 lỗi"
    fi
    # Cả subnet để mọi traffic tới hotspot (kể cả unicast DDS khác) đi đúng đường.
    if ip route show "$M2_SUBNET" 2>/dev/null | grep -q "$M2_SUBNET"; then
        echo "  -> route $M2_SUBNET đã có sẵn"
    else
        sudo ip route add "$M2_SUBNET" via "$POINT" dev "$TUN_IF" \
            && echo "  -> đã thêm route $M2_SUBNET" || echo "  !! thêm route subnet lỗi"
    fi
fi
echo "  bảng route liên quan:"
ip route show | grep -E "$M2_IP|$M2_SUBNET|$SUBNET" | sed 's/^/    /' || echo "    (không có)"

# ---------------------------------------------------------------------------
step "2/3 [Pi] bật chuyển tiếp gói giữa $TUN_IF <-> wlan0"
if [ "$CHECK_ONLY" = 1 ]; then
    ssh -o BatchMode=yes -o ConnectTimeout=8 "$PI_HOST" \
        'echo "  ip_forward=$(cat /proc/sys/net/ipv4/ip_forward)"; ip route show | sed "s/^/    /"' \
        || echo "  !! ssh tới Pi lỗi"
else
    ssh -t "$PI_HOST" '
        set -u
        sudo sysctl -w net.ipv4.ip_forward=1 >/dev/null
        opened=""
        if command -v iptables >/dev/null 2>&1; then
            # Docker thường đặt policy FORWARD=DROP -> phải CHÈN lên đầu, thứ tự
            # quan trọng (append sẽ nằm sau luật DROP của docker0).
            sudo iptables -C FORWARD -i tun0 -o wlan0 -j ACCEPT 2>/dev/null \
                || sudo iptables -I FORWARD 1 -i tun0 -o wlan0 -j ACCEPT
            sudo iptables -C FORWARD -i wlan0 -o tun0 -j ACCEPT 2>/dev/null \
                || sudo iptables -I FORWARD 1 -i wlan0 -o tun0 -j ACCEPT
            # Cho phép cả traffic đã thiết lập/quay lại (an toàn hơn).
            sudo iptables -C FORWARD -m conntrack --ctstate RELATED,ESTABLISHED -j ACCEPT 2>/dev/null \
                || sudo iptables -I FORWARD 1 -m conntrack --ctstate RELATED,ESTABLISHED -j ACCEPT
            opened="iptables"
        elif command -v nft >/dev/null 2>&1; then
            sudo nft add table inet mecanum_route 2>/dev/null
            sudo nft "add chain inet mecanum_route forward { type filter hook forward priority 0; policy accept; }" 2>/dev/null
            sudo nft add rule inet mecanum_route forward iifname tun0 oifname wlan0 accept 2>/dev/null
            sudo nft add rule inet mecanum_route forward iifname wlan0 oifname tun0 accept 2>/dev/null
            opened="nft"
        fi
        echo "  -> ip_forward=$(cat /proc/sys/net/ipv4/ip_forward)"
        echo "  -> đã mở FORWARD ($opened)"
        echo "  -> policy FORWARD: $(sudo iptables -S FORWARD 2>/dev/null | head -1 || echo n/a)"
    '
    [ $? -ne 0 ] && echo "  !! ssh/sudo trên Pi lỗi"
fi

# ---------------------------------------------------------------------------
step "3/3 [MÁY 2] chạy lệnh sau TRÊN MÁY 2 (một lần, cần sudo)"
echo "     sudo ip route add $SUBNET via $PI_WAN_IP"
echo "     # kiểm tra:  ping -c3 10.200.0.1   và   ping -c3 $PI_WAN_IP"

# ---------------------------------------------------------------------------
step "KIỂM TRA"
if [ "$CHECK_ONLY" = 1 ]; then
    ping -c1 -W2 "$M2_IP" >/dev/null 2>&1 && echo "  OK: ping máy 2 ($M2_IP)" || echo "  !!! chưa ping được máy 2"
else
    ok=0
    for i in 1 2 3; do
        if ping -c1 -W2 "$M2_IP" >/dev/null 2>&1; then ok=1; break; fi
        sleep 1
    done
    if [ "$ok" = 1 ]; then
        echo "  OK: máy 1 ping được máy 2 ($M2_IP). DDS hai máy đã thông."
    else
        echo "  CHƯA ping được máy 2:"
        echo "    - đã chạy lệnh route trên MÁY 2 chưa?"
        echo "    - Pi: ssh -o BatchMode=yes $PI_HOST 'ip -4 addr show $TUN_IF'"
        echo "    - Nếu máy 2 chưa cài sshd thì không sao: chỉ cần ping/DDS thông."
    fi
    hr
    echo "Xong. Ghi nhớ:"
    echo "  * route trên máy 1 KHÔNG mất khi reboot (nhưng tunnel phải bật lại)."
    echo "  * Pi giữ ip_forward + luật FORWARD (mất khi reboot Pi -> chạy lại script)."
    echo "  * Sau đó chạy:  máy 1: python3 app2.py"
    echo "                 máy 2: python3 app3.py   (đặt peer: 192.168.137.67,10.200.0.1)"
fi
