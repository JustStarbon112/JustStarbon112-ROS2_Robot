#!/usr/bin/env bash
set -euo pipefail

project_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
rules="$project_dir/src/mecanum_robot/config/99-mecanum-robot.rules"
config_file=/boot/firmware/config.txt
cmdline_file=/boot/firmware/cmdline.txt
stamp="$(date +%Y%m%d-%H%M%S)"

sudo install -m 0644 "$rules" /etc/udev/rules.d/99-mecanum-robot.rules
sudo udevadm control --reload-rules
sudo udevadm trigger

if ! grep -q '^enable_uart=1$' "$config_file"; then
  sudo cp -a "$config_file" "$config_file.backup-$stamp"
  printf '\nenable_uart=1\n' | sudo tee -a "$config_file" >/dev/null
fi

if ! grep -q '^dtparam=i2c_arm=on$' "$config_file"; then
  [[ -e "$config_file.backup-$stamp" ]] || sudo cp -a "$config_file" "$config_file.backup-$stamp"
  printf '\ndtparam=i2c_arm=on\n' | sudo tee -a "$config_file" >/dev/null
fi

if grep -Eq 'console=(ttyS0|serial0),[0-9]+|8250.nr_uarts=0' "$cmdline_file"; then
  sudo cp -a "$cmdline_file" "$cmdline_file.backup-$stamp"
  sudo sed -Ei 's/(^| )console=(ttyS0|serial0),[0-9]+//g; s/(^| )8250\.nr_uarts=0//g; s/  +/ /g' "$cmdline_file"
fi

sudo systemctl disable serial-getty@ttyS0.service 2>/dev/null || true
sudo systemctl disable serial-getty@serial0.service 2>/dev/null || true
sudo modprobe i2c-dev

target_user="${SUDO_USER:-$USER}"
sudo usermod -aG dialout,video,i2c "$target_user"

echo "Udev rules, GPIO UART and I2C enabled. Reboot, then verify /dev/serial0 and /dev/i2c-1."
echo "Backups use suffix: backup-$stamp"
