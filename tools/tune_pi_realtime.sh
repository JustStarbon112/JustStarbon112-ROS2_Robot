#!/usr/bin/env bash
# Toi uu Raspberry Pi cho dieu khien robot real-time: giam jitter serial/USB.
#
# Chay tren PI (can sudo vi doi governor):
#     sudo ./tools/tune_pi_realtime.sh
#
# No lams 3 viec:
#   1. Dat CPU governor = "performance" (bo nhay 600<->1800MHz cua "ondemand"
#      lam jitter timing serial).
#   2. Kiem tra dien ap (undervoltage) - can sua bang nguon tot hon, khong sua
#      duoc bang code.
#   3. In goi y ve nguon dien + cap PSU.
set -u

echo "===== 1. CPU governor -> performance ====="
CUR=$(cat /sys/devices/system/cpu/cpu0/cpufreq/scaling_governor 2>/dev/null)
echo "hien tai: ${CUR}"
if [ "$CUR" != "performance" ]; then
  for g in /sys/devices/system/cpu/cpu*/cpufreq/scaling_governor; do
    echo performance > "$g" 2>/dev/null && echo "  da doi $g"
  done
  # Ghi nho de ton tai sau reboot (can cpufrequtils hoac ondemand config)
  if command -v cpufreq-set >/dev/null 2>&1; then
    for c in 0 1 2 3; do cpufreq-set -c "$c" -g performance 2>/dev/null; done
    echo "  da luu bang cpufreq-set"
  fi
else
  echo "  da la performance, bo qua"
fi

echo
echo "===== 2. Kiem tra nguon dien (undervoltage) ====="
TH=$(vcgencmd get_throttled 2>/dev/null | cut -d= -f2)
echo "throttled=${TH}"
python3 - "$TH" << 'PY'
import sys
t=int(sys.argv[1],16)
now={0x1:"DANG THIEU DIEN AP (undervoltage)",0x2:"DANG BI GIOI HAN TAN SO",0x4:"DANG BI THROTTLE ARM"}
past={0x10000:"da tung thieu dien ap",0x20000:"da tung bi cap freq",0x40000:"da tung bi throttle"}
bad=False
for b,n in now.items():
    if t&b: print("  [!] NGHIEM TRONG:",n); bad=True
for b,n in past.items():
    if t&b: print("  [*]",n)
if not t: print("  [OK] Nguon dien on dinh")
elif not bad: print("  [i] Chi lich su, hien tai OK")
else:
    print()
    print("  => NGUYEN NHAN GAY NHIEU SERIAL/USB: Pi thieu dien.")
    print("     Sua bang cac buoc sau (khong sua duoc bang code):")
    print("     - Dung PSU 5V/3A CHINH HANG (Pi4/CM4); bo qua cap tu USB may tinh.")
    print("     - Day USB cap ESP32/LiDAR/Camera keo dien qua port -> dung hub CO NGUON.")
    print("     - Kiem tra day micro-USB/USB-C: day te, day re lam sut dien ap.")
PY

echo
echo "===== 3. Cac goi y khac ====="
echo "  - Baud firmware/gateway hien tai: ESP32 921600, STM32 115200; LiDAR UART rieng 460800."
echo "  - Neu doi baud firmware, cap nhat dong bo robot.yaml va hardware_bridge truoc khi nap."
echo "  - Cam day dong hoc (twisted pair) cho UART, tranh gan day dong co/pin manh."
echo
echo "Done. Chay lai de xac nhan: vcgencmd get_throttled = 0x0"
