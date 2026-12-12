#!/usr/bin/env bash
# 꽂혀 있는 USB 시리얼/카메라 장치의 VID:PID, 시리얼 번호 출력 (udev 규칙을 고칠 때 사용)
for dev in /dev/ttyUSB* /dev/ttyACM* /dev/video*; do
  [ -e "$dev" ] || continue
  info=$(udevadm info -q property -n "$dev")
  vid=$(echo "$info" | sed -n 's/^ID_VENDOR_ID=//p')
  pid=$(echo "$info" | sed -n 's/^ID_MODEL_ID=//p')
  model=$(echo "$info" | sed -n 's/^ID_MODEL=//p')
  serial=$(echo "$info" | sed -n 's/^ID_SERIAL_SHORT=//p')
  printf '%-14s %s:%s  %-28s serial=%s\n' "$dev" "$vid" "$pid" "$model" "$serial"
done
echo
echo "링크: $(ls -l /dev/openrb /dev/ydlidar 2>/dev/null | awk '{print $9, $10, $11}' | tr '\n' ' ')"
