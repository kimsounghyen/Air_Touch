# 젯슨 오린 NX 설치 가이드 (ROS 2 Humble)

대상: Seeed **J401** 캐리어 + Jetson Orin NX, **JetPack 6.x (Ubuntu 22.04, arm64)**
처음 한 번만 하면 되고, 이후에는 `git pull` → `./setup/build.sh` 만 하면 됩니다.

## 0. 준비

- JetPack 6을 NVMe SSD에 설치하고 부팅 (Seeed 위키의 J401 플래시 방법대로)
- 인터넷 연결 (유선 랜 또는 와이파이 모듈)
- 저장소 받기:
  ```bash
  sudo apt update && sudo apt install -y git
  cd ~ && git clone https://github.com/kimsounghyen/autonomous-mobile-bot.git
  cd ~/autonomous-mobile-bot
  ```

## 1. 순서대로 실행

```bash
./setup/install_ros2_humble.sh        # ROS 2 Humble + usb_cam, teleop, xacro 등 (약 10~20분)
                                      #   SLAM/Nav2도 미리 받으려면 --nav, 모니터 없이 쓰면 --no-gui
./setup/install_ydlidar.sh            # YDLidar-SDK(/usr/local) + ydlidar_ros2_driver 소스
./setup/install_udev.sh               # /dev/openrb, /dev/ydlidar 고정 이름
# 여기서 한 번 로그아웃 → 로그인 (dialout/video 그룹 권한 적용)
./setup/build.sh                      # colcon build
```

| 스크립트 | 하는 일 |
|---|---|
| `install_ros2_humble.sh` | ROS 2 apt 저장소 추가, `ros-humble-ros-base` + 이 차에 필요한 패키지, rosdep, `~/.bashrc`에 환경 추가(`ROS_DOMAIN_ID=30`), dialout·video 그룹 |
| `install_ydlidar.sh` | `~/src/YDLidar-SDK` 빌드·설치, `ros2_ws/src/third_party/ydlidar_ros2_driver`(humble 브랜치) 받기. third_party는 git에 올리지 않음 |
| `install_udev.sh` | `ros2_ws/src/av_bringup/udev/99-av-bot.rules` 를 등록하고 ModemManager를 끔 (OpenRB 통신을 방해함) |
| `find_usb_ids.sh` | 꽂힌 USB 시리얼·카메라의 VID:PID 확인 (udev 규칙 고칠 때) |
| `build.sh` | rosdep 의존성 설치 후 `colcon build --symlink-install` |

## 2. USB 연결

| 장치 | 젯슨 포트 | 장치 이름 | 비고 |
|---|---|---|---|
| OpenRB-150 | USB-A → USB-C (데이터 케이블) | `/dev/openrb` (→ ttyACM0) | VID:PID `2f5d:2202` |
| YDLIDAR X4 PRO | USB-A ← USB to TTL 모듈 ← PH2.0 8핀 | `/dev/ydlidar` (→ ttyUSB0) | 128000bps, 라이다 전원 5V는 XL4015에서 |
| FHD 웹캠 | USB-A | `/dev/video0` | MJPEG 640x480 30fps로 사용 |

J401의 USB-A가 2개뿐이면 OpenRB(USB 2.0으로 충분)와 USB-TTL은 작은 USB 허브로 묶어도 됩니다. 웹캠은 직접 꽂는 걸 권장합니다.

USB to TTL 모듈 칩이 CP2102 / CH340 / CH9102 / FT232 / PL2303 이면 자동으로 `/dev/ydlidar` 가 생깁니다. 다른 칩이면 `./setup/find_usb_ids.sh` 로 VID:PID를 보고 udev 규칙에 한 줄 추가하세요.

## 3. 설치 확인

```bash
ls -l /dev/openrb /dev/ydlidar /dev/video0          # 세 장치가 모두 보여야 함
v4l2-ctl -d /dev/video0 --list-formats-ext | head   # 웹캠 지원 해상도
ros2 pkg list | grep -E "av_|ydlidar|usb_cam"        # av_base av_bringup av_description av_sim usb_cam ydlidar_ros2_driver
```

다음은 [av_bringup README](../ros2_ws/src/av_bringup/README.md)의 "처음 켜 보기" 순서를 따르세요.

## 문제 해결

| 증상 | 확인 |
|---|---|
| `/dev/openrb` 가 없음 | 충전 전용 USB-C 케이블인지, `lsusb` 에 `2f5d:2202` 가 보이는지 |
| 브리지가 `OpenRB에서 상태 데이터가 오지 않습니다` | 펌웨어 업로드 여부, 아두이노 시리얼 모니터가 포트를 잡고 있지 않은지, 모터 전원(XT60 → OpenRB VIN, 전원 점퍼 VIN 쪽) |
| `Permission denied: /dev/ttyACM0` | `groups` 에 dialout 이 있는지 (설치 후 재로그인 필요) |
| 라이다 `cannot bind to the specified serial port` | `/dev/ydlidar` 존재, 다른 프로그램이 포트를 열고 있지 않은지 |
| 라이다 모터가 안 돌거나 `/scan` 이 안 나옴 | 5V 전원(XL4015 출력이 5.0V 맞는지), TX/RX 교차 연결, USB-TTL 로직 전압 3.3V |
| YDLidar-SDK cmake 에러 `Compatibility with CMake < 3.5` | pip 등으로 CMake 4.x를 설치한 경우. JetPack 기본 `/usr/bin/cmake`(3.22)로 실행 |
