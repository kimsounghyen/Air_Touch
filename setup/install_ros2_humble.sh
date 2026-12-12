#!/usr/bin/env bash
# 젯슨 오린 NX (JetPack 6 = Ubuntu 22.04 arm64) 에 ROS 2 Humble + 이 차에 필요한 패키지 설치
#
#   ./setup/install_ros2_humble.sh            # 기본 (ros-base + 실차 패키지 + RViz)
#   ./setup/install_ros2_humble.sh --nav      # + SLAM(slam_toolbox), Nav2 (다음 단계용)
#   ./setup/install_ros2_humble.sh --no-gui   # RViz 없이 (모니터 없이 SSH로만 쓸 때)
#
# 여러 번 실행해도 안전합니다(이미 있는 건 건너뜀).
set -euo pipefail

WITH_NAV=0
WITH_GUI=1
for a in "$@"; do
  case "$a" in
    --nav) WITH_NAV=1 ;;
    --no-gui) WITH_GUI=0 ;;
    *) echo "알 수 없는 옵션: $a"; exit 1 ;;
  esac
done

. /etc/os-release
if [ "${VERSION_CODENAME:-}" != "jammy" ]; then
  echo "Ubuntu 22.04(jammy)가 아닙니다 (${PRETTY_NAME:-?}). ROS 2 Humble은 22.04용입니다."
  exit 1
fi

echo "== 1/4 로캘·저장소 설정"
sudo apt-get update
sudo apt-get install -y locales software-properties-common curl gnupg lsb-release
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
sudo add-apt-repository -y universe
if [ ! -f /usr/share/keyrings/ros-archive-keyring.gpg ]; then
  sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
    -o /usr/share/keyrings/ros-archive-keyring.gpg
fi
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu jammy main" \
  | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null
sudo apt-get update

echo "== 2/4 ROS 2 Humble + 빌드 도구"
PKGS=(
  ros-humble-ros-base ros-dev-tools python3-colcon-common-extensions python3-rosdep
  python3-serial python3-pytest v4l-utils
  ros-humble-xacro ros-humble-robot-state-publisher ros-humble-joint-state-publisher
  ros-humble-tf2-ros ros-humble-tf2-tools
  ros-humble-usb-cam ros-humble-image-transport-plugins ros-humble-camera-calibration
  ros-humble-teleop-twist-keyboard ros-humble-teleop-twist-joy ros-humble-joy
)
[ "$WITH_GUI" = 1 ] && PKGS+=(ros-humble-rviz2 ros-humble-rqt-image-view ros-humble-joint-state-publisher-gui)
[ "$WITH_NAV" = 1 ] && PKGS+=(ros-humble-slam-toolbox ros-humble-navigation2 ros-humble-nav2-bringup)
sudo apt-get install -y "${PKGS[@]}"

echo "== 3/4 rosdep"
if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
  sudo rosdep init
fi
rosdep update

echo "== 4/4 환경 설정 (~/.bashrc)"
REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
add_line() { grep -qxF "$1" ~/.bashrc || echo "$1" >> ~/.bashrc; }
add_line "source /opt/ros/humble/setup.bash"
add_line "[ -f $REPO_DIR/ros2_ws/install/setup.bash ] && source $REPO_DIR/ros2_ws/install/setup.bash"
add_line "export ROS_DOMAIN_ID=\${ROS_DOMAIN_ID:-30}   # 같은 와이파이의 다른 ROS 장치와 섞이지 않게"

# 시리얼 포트 권한 (OpenRB, 라이다)
if ! id -nG "$USER" | grep -qw dialout; then
  sudo usermod -aG dialout "$USER"
  echo "dialout 그룹에 추가했습니다. 한 번 로그아웃 후 다시 로그인하세요."
fi
# 웹캠 권한
id -nG "$USER" | grep -qw video || sudo usermod -aG video "$USER"

echo
echo "ROS 2 Humble 설치 완료. 다음: ./setup/install_ydlidar.sh → ./setup/install_udev.sh → ./setup/build.sh"
