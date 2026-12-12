#!/usr/bin/env bash
# USB 장치 고정 이름 등록: OpenRB-150 → /dev/openrb, USB-TTL(라이다) → /dev/ydlidar
set -euo pipefail
REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
RULES="$REPO_DIR/ros2_ws/src/av_bringup/udev/99-av-bot.rules"

sudo cp "$RULES" /etc/udev/rules.d/99-av-bot.rules
sudo udevadm control --reload-rules
sudo udevadm trigger

# ModemManager 가 ttyACM(OpenRB)을 잠깐 붙잡아 처음 몇 초 통신이 안 되는 문제 방지
if systemctl is-active --quiet ModemManager 2>/dev/null; then
  echo "ModemManager 가 켜져 있습니다. 이 차에는 모뎀이 없으니 끕니다."
  sudo systemctl disable --now ModemManager
fi

sleep 1
echo "현재 연결된 장치:"
ls -l /dev/openrb /dev/ydlidar 2>/dev/null || true
[ -e /dev/openrb ]  || echo "  /dev/openrb 없음: OpenRB-150 USB-C 케이블(데이터용)을 확인하세요"
[ -e /dev/ydlidar ] || echo "  /dev/ydlidar 없음: USB-TTL 모듈을 꽂고 ./setup/find_usb_ids.sh 로 칩 ID를 확인하세요"
