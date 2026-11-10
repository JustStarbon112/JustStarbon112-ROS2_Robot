#!/usr/bin/env bash
set -euo pipefail

echo "=== USB bus (ST-Link is 0483:3748; it does not create a tty port) ==="
lsusb || true

echo "=== USB serial devices ==="
for device in /dev/ttyUSB* /dev/ttyACM*; do
  [[ -e "$device" ]] || continue
  echo
  echo "$device"
  udevadm info -q property -n "$device" | grep -E 'ID_VENDOR_ID|ID_MODEL_ID|ID_SERIAL_SHORT|ID_MODEL=' || true
done
echo
echo "=== Raspberry Pi GPIO UART ==="
ls -l /dev/serial0 /dev/ttyAMA0 /dev/ttyS0 2>/dev/null || true
echo
echo "=== MPU6050 I2C (normally address 0x68) ==="
ls -l /dev/i2c-* 2>/dev/null || true
if [[ -e /dev/i2c-1 ]] && command -v i2cdetect >/dev/null; then
  i2cdetect -y 1 || true
fi
echo
echo "=== Cameras ==="
ls -l /dev/video* 2>/dev/null || true
