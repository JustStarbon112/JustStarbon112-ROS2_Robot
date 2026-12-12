#!/usr/bin/env bash
set -euo pipefail

if pgrep -af '[p]ython3 app.py|[r]os2 run mecanum_robot dashboard|[m]ecanum_robot.dashboard' >/dev/null; then
  echo "ERROR: dừng app.py/dashboard trước khi cài vì tunnel sẽ được khởi động lại." >&2
  exit 5
fi

workspace_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
if [[ -f /opt/ros/humble/setup.bash ]]; then
  # app.py runs the installed ROS entry point; rebuild here so new dashboard
  # modules are guaranteed to be present even if the user skips a manual build.
  # ROS Humble's setup script reads AMENT_TRACE_SETUP_FILES before defining it;
  # temporarily disable nounset while sourcing, then restore strict mode.
  set +u
  source /opt/ros/humble/setup.bash
  set -u
  colcon build --symlink-install --packages-select mecanum_robot
else
  echo "ERROR: ROS 2 Humble is not installed; cannot update the dashboard package." >&2
  exit 7
fi

pi_host="${MECANUM_PI_HOST:-quan@10.200.0.2}"
pi_workspace="${MECANUM_PI_WORKSPACE:-/home/quan/DoAn_XeTuHanh_ROS2}"
deb_dir="$(mktemp -d /tmp/mecanum-camera-debs.XXXXXX)"
trap 'rm -rf "$deb_dir"' EXIT

echo "Cài camera HTTP trên ${pi_host}; Pi sẽ yêu cầu sudo để cài ustreamer/service."
package_uris="$(ssh "$pi_host" "apt-get --print-uris --yes install ustreamer" \
  | sed -n "s/^'\\(https\?[^']*\\)'.*/\\1/p")"
if [[ -n "$package_uris" ]]; then
  while IFS= read -r package_uri; do
    [[ -n "$package_uri" ]] || continue
    package_name="$(python3 -c 'from urllib.parse import unquote; import sys; print(unquote(sys.argv[1]))' "${package_uri##*/}")"
    echo "Tải gói ARM64 qua laptop: ${package_name}"
    curl --fail --location --silent --show-error "$package_uri" --output "$deb_dir/$package_name"
  done <<< "$package_uris"
fi
ssh "$pi_host" "mkdir -p /tmp/mecanum-camera-debs && chmod 0755 /tmp/mecanum-camera-debs"
scp "$workspace_dir/pi/mecanum-media.service" \
    "$workspace_dir/pi/install_mecanum_media.sh" \
    "$pi_host:${pi_workspace}/pi/"
if compgen -G "$deb_dir/*.deb" >/dev/null; then
  scp "$deb_dir"/*.deb "$pi_host:/tmp/mecanum-camera-debs/"
fi
ssh -t "$pi_host" "cd '${pi_workspace}' && sudo bash pi/install_mecanum_media.sh /tmp/mecanum-camera-debs"

echo "Cài route SSH/DDS trước; video camera sẽ cấu hình riêng qua Windows portproxy."
windows_gateway="$(ip -4 route show default | awk '{print $3; exit}')"
wsl_subnet="$(ip -4 route show dev eth0 scope link | awk 'NR == 1 {print $1; exit}')"
if [[ -z "$windows_gateway" || -z "$wsl_subnet" ]]; then
  echo "ERROR: không xác định được Windows gateway/WSL subnet." >&2
  exit 6
fi
sudo install -m 0755 "$workspace_dir/tools/systemd/pi-tunnel-run.sh" \
    /usr/local/sbin/pi-tunnel-run.sh
sudo install -m 0755 "$workspace_dir/tools/systemd/pi-tunnel-keepalive.sh" \
    /usr/local/sbin/pi-tunnel-keepalive.sh
sudo systemctl restart pi-tunnel.service

# Camera setup is deliberately after tunnel repair. If Windows portproxy or its
# firewall API is unavailable, SSH/DDS recovery must still complete and be
# independently verifiable instead of leaving every robot sensor offline.
windows_ps="$(wslpath -w "$workspace_dir/tools/windows/install_camera_portproxy.ps1")"
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "$windows_ps" \
  -ListenAddress "$windows_gateway" -WslSubnet "$wsl_subnet" -PiAddress 192.168.137.67

direct_route=""
tunnel_route=""
for _ in $(seq 1 30); do
  direct_route="$(ip -4 route get "$windows_gateway" 2>/dev/null || true)"
  pi_route="$(ip -4 route get 192.168.137.67 2>/dev/null || true)"
  tunnel_route="$(ip -4 route get 10.200.0.2 2>/dev/null || true)"
  if [[ "$direct_route" != *"dev tun0"* && "$pi_route" == *"dev tun0"* && "$tunnel_route" == *"dev tun0"* ]]; then
    break
  fi
  sleep 1
done
if [[ "$direct_route" == *"dev tun0"* ]]; then
  echo "ERROR: đường camera tới Windows port proxy vẫn qua tun0: $direct_route" >&2
  exit 3
fi
if [[ "$pi_route" != *"dev tun0"* ]]; then
  echo "ERROR: đường SSH tới Pi chưa được khôi phục qua tun0: $pi_route" >&2
  exit 4
fi
if [[ "$tunnel_route" != *"dev tun0"* ]]; then
  echo "ERROR: tunnel DDS tới Pi chưa hồi phục: $tunnel_route" >&2
  exit 5
fi
printf 'Camera bridge route: %s\nPi SSH route: %s\nDDS route: %s\n' "$direct_route" "$pi_route" "$tunnel_route"
camera_url="http://${windows_gateway}:8080/snapshot"
camera_ok=false
for _ in $(seq 1 10); do
  if curl --fail --silent --show-error --max-time 4 "$camera_url" --output /dev/null 2>/dev/null; then
    camera_ok=true
    break
  fi
  sleep 1
done
if [[ "$camera_ok" != true ]]; then
  echo "ERROR: Windows→Pi camera proxy không trả snapshot tại ${camera_url}." >&2
  echo "Kiểm tra Windows portproxy/firewall, Pi mecanum-media.service và /dev/video0; SSH/DDS route vẫn được giữ riêng." >&2
  exit 8
fi
echo "Cài đặt xong. Sau đó dùng python3 app.py như thường lệ."
