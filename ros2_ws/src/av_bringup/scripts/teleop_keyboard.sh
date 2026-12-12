#!/usr/bin/env bash
# 키보드 텔레옵 (속도를 이 차에 맞게 낮춰서 시작)
#   ros2 run av_bringup teleop_keyboard.sh
# i 전진, , 후진, j/l 제자리 회전, u/o 커브, k 정지, q/z 속도 ±10%
# 창을 닫거나 키를 떼면 0.5초 뒤 브리지가 알아서 멈춤 (cmd_timeout)
exec ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args \
  -p speed:=0.10 -p turn:=1.0 "$@"
