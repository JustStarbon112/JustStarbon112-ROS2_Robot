#!/usr/bin/env bash
# Cài/cập nhật các unit systemd phía LAPTOP (WSL) từ repo: tunnel SSH tới Pi, keepalive, Fast DDS Discovery Server.
#   sudo ./tools/systemd/install_laptop_units.sh              # cài, KHÔNG làm gián đoạn server/tunnel đang chạy
#   sudo ./tools/systemd/install_laptop_units.sh --restart-now # cài rồi khởi động lại discovery server ngay (tắt app trước)
# Chạy lại nhiều lần an toàn. Unit phía Pi (pi-mecanum-gateway*) cài trên Pi, không ở đây.
set -euo pipefail
[[ $EUID -eq 0 ]] || { echo "Cần sudo: sudo $0 $*"; exit 1; }
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
RESTART=0; [[ "${1:-}" == "--restart-now" ]] && RESTART=1
for unit in fastdds-discovery.service pi-tunnel.service pi-tunnel-keepalive.service pi-tunnel-keepalive.timer; do
  [[ -f "$HERE/$unit" ]] && install -m 0644 "$HERE/$unit" "/etc/systemd/system/$unit" && echo "  ✓ /etc/systemd/system/$unit"
done
for script in fastdds-discovery.sh pi-tunnel-run.sh pi-tunnel-keepalive.sh; do
  [[ -f "$HERE/$script" ]] && install -m 0755 "$HERE/$script" "/usr/local/sbin/$script" && echo "  ✓ /usr/local/sbin/$script"
done
# ADR-151: app.py / run_robot.sh --stop làm mới Discovery Server (xoá participant cũ) không cần mật khẩu.
SUDOERS_TMP="$(mktemp)"
cat > "$SUDOERS_TMP" <<EOF_SUDO
${SUDO_USER:-minhquan} ALL=(root) NOPASSWD: /usr/bin/systemctl restart fastdds-discovery.service
EOF_SUDO
if visudo -cf "$SUDOERS_TMP" >/dev/null; then
  install -m 0440 -o root -g root "$SUDOERS_TMP" /etc/sudoers.d/mecanum-discovery && echo "  ✓ /etc/sudoers.d/mecanum-discovery"
else
  echo "  ✗ sudoers mecanum-discovery không hợp lệ; bỏ qua"
fi
rm -f "$SUDOERS_TMP"
systemctl daemon-reload
systemctl enable fastdds-discovery.service pi-tunnel.service pi-tunnel-keepalive.timer >/dev/null 2>&1 || true
if ((RESTART)); then systemctl restart fastdds-discovery.service; echo "  ⟳ đã khởi động lại fastdds-discovery"; fi
partof="$(systemctl show -p PartOf --value fastdds-discovery.service)"
if [[ -z "$partof" ]]; then echo "OK: Discovery Server không còn bị khởi động lại khi tunnel rớt."
else echo "CẢNH BÁO: fastdds-discovery vẫn PartOf=$partof"; exit 1; fi
