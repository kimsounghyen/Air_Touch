#!/usr/bin/env bash
# YDLIDAR X4 PRO 드라이버 설치
#   1) YDLidar-SDK 를 빌드해 /usr/local 에 설치 (C++ 라이브러리)
#   2) ydlidar_ros2_driver (humble 브랜치) 를 ros2_ws/src/third_party/ 에 받음 → build.sh 가 함께 빌드
# apt 패키지가 없어서 소스로 설치합니다. 다시 실행하면 최신으로 갱신합니다.
set -euo pipefail

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SRC_DIR="$HOME/src"
THIRD_PARTY="$REPO_DIR/ros2_ws/src/third_party"

sudo apt-get install -y git cmake build-essential pkg-config

clone_or_pull() {   # $1=url $2=dir $3=branch(선택)
  if [ -d "$2/.git" ]; then
    git -C "$2" pull --ff-only
  else
    git clone ${3:+-b "$3"} "$1" "$2"
  fi
}

echo "== 1/2 YDLidar-SDK"
mkdir -p "$SRC_DIR"
clone_or_pull https://github.com/YDLIDAR/YDLidar-SDK.git "$SRC_DIR/YDLidar-SDK"
cmake -S "$SRC_DIR/YDLidar-SDK" -B "$SRC_DIR/YDLidar-SDK/build" -DCMAKE_BUILD_TYPE=Release
cmake --build "$SRC_DIR/YDLidar-SDK/build" -j"$(nproc)"
sudo cmake --install "$SRC_DIR/YDLidar-SDK/build"
sudo ldconfig

echo "== 2/2 ydlidar_ros2_driver (humble)"
mkdir -p "$THIRD_PARTY"
clone_or_pull https://github.com/YDLIDAR/ydlidar_ros2_driver.git "$THIRD_PARTY/ydlidar_ros2_driver" humble

echo
echo "완료. ./setup/build.sh 로 워크스페이스를 빌드하세요."
echo "라이다 단독 확인: ros2 launch av_bringup lidar.launch.py static_tf:=true  (RViz에서 Fixed Frame=base_link, /scan)"
