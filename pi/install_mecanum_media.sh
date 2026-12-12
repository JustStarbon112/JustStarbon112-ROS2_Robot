#!/usr/bin/env bash
set -euo pipefail

project_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
service_source="$project_dir/pi/mecanum-media.service"
service_target=/etc/systemd/system/mecanum-media.service
deb_dir="${1:-$project_dir/pi/debs}"

if [[ ! -e /dev/video0 ]]; then
  echo "ERROR: /dev/video0 is missing; connect the USB camera first." >&2
  exit 2
fi

offline_debs=("$deb_dir"/*.deb)
if [[ -e "${offline_debs[0]}" ]]; then
  # dpkg installs the local archives directly. `apt-get install /path/*.deb`
  # may reinterpret them as package names and try the unreachable Pi mirror.
  sudo dpkg -i "${offline_debs[@]}" || sudo apt-get install -y --no-download --fix-broken
  if ! dpkg-query -W -f='${Status}' ustreamer 2>/dev/null | grep -q 'install ok installed'; then
    echo "ERROR: ustreamer chưa được cài hoàn chỉnh." >&2
    exit 3
  fi
  rm -f "${offline_debs[@]}"
  rmdir "$deb_dir" 2>/dev/null || true
else
  sudo apt-get install -y ustreamer
fi
sudo install -m 0644 "$service_source" "$service_target"
sudo systemctl daemon-reload
sudo systemctl enable --now mecanum-media.service
sudo systemctl restart mecanum-media.service
sudo systemctl --no-pager --full status mecanum-media.service

cat <<'EOF'
Camera endpoint: http://192.168.137.67:8080/stream
Snapshot endpoint: http://192.168.137.67:8080/snapshot
The service is separate from ROS/DDS and runs at 640x480, up to 6 FPS (ADR-118).
EOF
