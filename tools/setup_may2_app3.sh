#!/usr/bin/env bash
# setup_may2_app3.sh - Chuan bi + chay giao dien dieu khien (app3.py) tren MAY 2.
#
# May 2 KHONG chay loi robot. No chi mo dashboard, doc ESP32/STM32 truc tiep tu
# Pi gateway va (khi may 1 dang chay) dung them telemetry da lam giau.
#
# Cach dung (tren MAY 2, trong thu muc goc du an):
#   chmod +x tools/setup_may2_app3.sh
#   ./tools/setup_may2_app3.sh                # cai thieu -> build -> kiem tra -> mo dashboard
#   ./tools/setup_may2_app3.sh --check        # chi kiem tra ket noi (khong mo giao dien)
#   ./tools/setup_may2_app3.sh --no-install   # bo qua buoc cai phu thuoc
#   ./tools/setup_may2_app3.sh --no-build     # bo qua buoc colcon build
#   ./tools/setup_may2_app3.sh --clean        # xoa build/install/log roi build lai sach
#
# Bien moi truong (tuy chon):
#   MECANUM_PI_HOST=quan@192.168.137.67   IP/tai khoan Pi (lay IP lam peer DDS)
#   MECANUM_STATIC_PEERS=...              ghi de peer, them IP may 1 neu can
#   MECANUM_ROS_DOMAIN_ID=17              phai GIONG may 1 va Pi
set -euo pipefail

project_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$project_dir"

ros_setup=/opt/ros/humble/setup.bash
if [[ ! -f "$ros_setup" ]]; then
  echo "ERROR: chưa có ROS 2 Humble ($ros_setup). Cài ROS 2 Humble trước." >&2
  exit 2
fi
# ROS setup scripts tham chiếu biến chưa đặt, nên phải tạm tắt "set -u".
set +u
# shellcheck disable=SC1090
source "$ros_setup"
set -u

mode_check=0
do_install=1
do_build=1
do_clean=0
for arg in "$@"; do
  case "$arg" in
    --check) mode_check=1 ;;
    --no-install) do_install=0 ;;
    --no-build) do_build=0 ;;
    --clean) do_clean=1 ;;
    -h|--help) sed -n '2,18p' "${BASH_SOURCE[0]}"; exit 0 ;;
    *) echo "Tham số lạ: $arg" >&2; exit 2 ;;
  esac
done

# 1) Phu thuoc cho dashboard (PyQt5, OpenCV, nav2_msgs, tf2_ros...).
if ! python3 -c "import rclpy, nav2_msgs, tf2_ros, cv2, PyQt5" >/dev/null 2>&1; then
  echo "[may2] thiếu thư viện Python/ROS cho dashboard."
  if (( do_install )); then
    bash scripts/install_dependencies.sh
  else
    echo "[may2] hãy chạy: bash scripts/install_dependencies.sh" >&2
  fi
fi

# 2) Build lai (idempotent, vai giay) de chac chan khong dung code cu trong install/.
if (( do_clean )); then
  echo "[may2] xóa build/ install/ log/ (thường là tàn dư từ máy khác)"
  rm -rf build install log
fi
if (( do_build )); then
  echo "[may2] colcon build --symlink-install --packages-select mecanum_robot"
  colcon build --symlink-install --packages-select mecanum_robot
elif [[ ! -f install/setup.bash ]]; then
  echo "[may2] ERROR: chưa có install/setup.bash mà lại dùng --no-build." >&2
  exit 3
fi
if [[ ! -f install/setup.bash ]]; then
  echo "[may2] ERROR: build xong nhưng không thấy install/setup.bash." >&2
  exit 3
fi
# shellcheck disable=SC1091
set +u
source install/setup.bash
set -u

# 3) Kiem tra ket noi roi mo giao dien.
if (( mode_check )); then
  exec python3 app3.py --check
fi
exec python3 app3.py
