#!/usr/bin/env bash
# ROS 2 워크스페이스 빌드 (git pull 후 실행)
#   ./setup/build.sh          전체
#   ./setup/build.sh av_base  특정 패키지만
set -eo pipefail
REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash
cd "$REPO_DIR/ros2_ws"

rosdep install --from-paths src --ignore-src -r -y || true
if [ $# -gt 0 ]; then
  colcon build --symlink-install --packages-select "$@"
else
  colcon build --symlink-install
fi
echo
echo "빌드 완료. 새 터미널을 열거나:  source $REPO_DIR/ros2_ws/install/setup.bash"
