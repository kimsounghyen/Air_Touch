# ros2_ws — 시뮬레이션 자율주행 (ROS 2 Humble + Gazebo Fortress)

Ubuntu 22.04 + ROS 2 Humble 기준입니다. 젯슨 오린 NX(JetPack 6 = Ubuntu 22.04)와 같은 버전이라
여기 노드를 실차에 그대로 옮길 수 있습니다.

| 패키지 | 하는 일 |
|---|---|
| [`av_sim`](src/av_sim/README.md) | 차량 모델(URDF, 샤시 v1 치수), Gazebo 월드 2개, 토픽 브리지 |
| `av_navigation` | SLAM Toolbox로 지도 만들기, 프런티어 자동 탐색, Nav2 목표 지점 주행 |
| `av_lane` | 웹캠 차선 인식(OpenCV 버드아이뷰) + 차선 추종(Pure Pursuit) |

## 1. 설치 (한 번만)

```bash
# ROS 2 Humble 저장소
sudo apt update && sudo apt install -y software-properties-common curl
sudo add-apt-repository universe
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu jammy main" | sudo tee /etc/apt/sources.list.d/ros2.list
sudo apt update

sudo apt install -y ros-humble-desktop ros-humble-ros-gz ros-humble-xacro \
  ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-slam-toolbox \
  ros-humble-cv-bridge ros-humble-teleop-twist-keyboard \
  python3-opencv python3-colcon-common-extensions
echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc && source ~/.bashrc
```

## 2. 빌드

```bash
cd ~/autonomous-mobile-bot/ros2_ws
colcon build --symlink-install
source install/setup.bash        # 새 터미널마다 (또는 ~/.bashrc에 추가)
```

## 3. 실행

### ① 차선 따라 달리기 (카메라)
```bash
ros2 launch av_lane lane_following.launch.py
```
차선 트랙(`lane_track.sdf`)이 뜨고 차가 반시계 방향으로 돕니다.
RViz 왼쪽 아래 **Lane Debug** 창에 버드아이뷰가 보입니다(파랑=왼쪽 선, 빨강=오른쪽 선, 초록=차선 중심, 노란 원=목표점).
인식만 보고 싶으면 `follow:=false` 후 키보드로 운전: `ros2 run teleop_twist_keyboard teleop_twist_keyboard`

### ② 지도 만들기 (라이다 SLAM)
```bash
ros2 launch av_navigation slam.launch.py explore:=true
```
프런티어 탐색 노드가 모르는 곳으로 알아서 이동하며 지도를 채우고, 다 채우면 "탐색 완료"를 출력합니다.
`explore:=false`로 두고 RViz의 **Nav2 Goal**로 직접 찍거나 키보드로 몰아도 됩니다.
다 만들었으면 저장:
```bash
ros2 run nav2_map_server map_saver_cli -f ~/autonomous-mobile-bot/ros2_ws/src/av_navigation/maps/test_arena
```

### 집 구조 월드 (방 4개 + 복도)
```bash
ros2 launch av_navigation slam.launch.py world:=house.sdf explore:=true      # 지도 만들기
ros2 launch av_navigation navigation.launch.py world:=house.sdf              # 목표 주행 (maps/house.yaml)
ros2 run av_navigation goal_tour.py --ros-args -p use_sim_time:=true \
  -p waypoints:="3.05,1.4,0; 2.75,4.2,1.57; -1.75,3.2,3.14; -2.75,0.7,-1.57; 0,0,0"   # 방 4개 순회
```

### ③ 저장한 지도에서 목표 지점 주행 (Nav2)
```bash
ros2 launch av_navigation navigation.launch.py            # 기본 지도: maps/test_arena.yaml
```
RViz 위쪽 **Nav2 Goal** 버튼으로 바닥을 찍으면 그곳으로 갑니다. 여러 곳을 차례로:
```bash
ros2 run av_navigation goal_tour.py --ros-args -p use_sim_time:=true \
  -p waypoints:="1.2,0.0,1.57; 1.5,2.7,3.14; -1.4,2.6,-1.57; 0,0,0"
```
**좌표 약속**: 지도(map)의 원점은 지도를 만들기 시작한 차의 위치·방향입니다.
그래서 지도를 만들 때와 같은 자리에서 출발하면 초기 위치를 따로 줄 필요가 없습니다.
다른 곳에서 출발했으면 RViz **2D Pose Estimate**로 현재 위치를 찍어 주세요.

### 공통 옵션
- `render_engine:=ogre` Gazebo가 켜지자마자 `GL3PlusTextureGpu::copyTo` 오류로 꺼질 때 (OpenGL 4.3 미만, 예: WSL2 Ubuntu 22.04의 Mesa 23.2)
- `headless:=true` Gazebo 창 없이 (저사양 PC·원격)
- `rviz:=false` RViz 끄기
- 느리면 카메라를 줄이기: `cam_w:=320 cam_h:=240 cam_fps:=10` (SLAM/Nav2 런치는 기본이 이미 320x240 10fps)

## Windows (WSL2)에서
1. PowerShell: `wsl --install -d Ubuntu-22.04` (ROS 2 Humble은 22.04 전용)
2. 22.04 안에서 위 1~3 단계 그대로
3. NVIDIA 노트북이면 `export MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA` (안 하면 내장 그래픽이 잡힐 수 있음)
4. 22.04 기본 Mesa는 OpenGL 4.2라 ogre2를 GPU로 쓰면 Gazebo가 꺼짐
   - 카메라만 쓰는 것(키보드 조종, 차선 주행): `render_engine:=ogre` (GPU, 단 이 방식에선 라이다 `/scan`이 안 나옴)
   - 라이다를 쓰는 것(SLAM, Nav2): `export LIBGL_ALWAYS_SOFTWARE=1` + `headless:=true` (CPU로 그림, 확인됨)
5. 화면이 버벅이면 `cam_w:=320 cam_h:=240 cam_fps:=10`, Gazebo 창과 RViz 중 하나만 띄우기

## 4. 이 저장소에서 검증한 결과 (2026-12-12)

클라우드 컨테이너(Ubuntu 24.04, GPU 없음)에서 conda **RoboStack**으로 ROS 2 Humble + Gazebo Fortress(ign-gazebo 6.16)를
설치하고 가상 디스플레이(Xvfb)로 헤드리스 실행했습니다. 위치 정확도는 Gazebo 참값(`/ground_truth/odom`)으로 쟀습니다.

| 항목 | 결과 |
|---|---|
| 차선 인식 단위 테스트 (합성 영상: 직선·커브·한쪽 선·선 없음) | 10개 모두 통과 |
| 차선 추종 (lane_track, 120~150초) | 1바퀴 이상, 차선 이탈 없음, 중심선 오차 평균 3.9~4.0cm / 최대 6.4cm (차선 반폭 20cm), 검출률 100% |
| SLAM + 자동 탐색 (test_arena) | 4×4m 벽과 장애물 3개가 모두 들어간 지도 생성 → `av_navigation/maps/test_arena.*` |
| SLAM + 자동 탐색 (house, 방 4개) | 시뮬레이션 약 3분 만에 방 4개·복도·가구가 모두 들어간 지도 → `maps/house.*` |
| Nav2 목표 주행 (house, 방 4곳 + 침대 옆 + 출발점) | 6/6 도착, 복구 동작(회전·후진) 0회, 약 4분 |
| 오도메트리 (회전·직진·후진 섞은 72초 주행) | `/odom` 방향 오차 0.5° (바퀴 충돌을 원통→구로 바꾸기 전에는 12°) |
| Nav2 목표 주행 (저장 지도 + AMCL, `goal_tour.py` 기본 4곳) | 4곳 모두 도착(시뮬레이션 약 125초). 첫 구간에서 가운데 기둥을 피해 돌아감. 도착 판정 거리 10cm |

집 월드에서 막힐 때 확인할 것:
- 가구는 벽에 붙이거나 0.45m 이상 띄웁니다. 0.2~0.4m 틈은 차가 들어갈 수는 있지만 돌 수 없어 갇힙니다(`tools/gen_house.py`).
- 직접 만든 지도가 번져 있으면(벽이 두껍고 점이 흩어짐) 문이 막힌 것처럼 보여 경로가 안 나옵니다. 저장소의 `maps/house.yaml`(기본값)을 쓰거나 다시 만드세요.

실제 Ubuntu 22.04 apt 설치 환경에서는 아직 돌려 보지 않았습니다(패키지 버전은 같은 Humble).

## 실차로 옮길 때
- 라이다: `ydlidar_ros2_driver`로 `/scan`(frame `lidar_link`) 발행, 스캔 10Hz 권장
- 웹캠: `v4l2_camera` 또는 `usb_cam`으로 `/camera/image_raw` + `/camera/camera_info`(체커보드 캘리브레이션 결과) 발행
- 구동: OpenRB 브리지(`motor_control/jetson/openrb_bridge.py`)를 `/cmd_vel` 구독·`/odom`+tf 발행 노드로 감싸기 (다음 작업)
- 런치에 `sim:=false use_sim_time:=false`
- 카메라 장착 높이·각도를 바꾸면 `urdf/av_bot.urdf.xacro`의 `cam_z`, `cam_pitch`와 `av_lane/config/lane.yaml`의 `cam_height`, `cam_pitch`를 같이 고치기

## 화면 예시 (시뮬레이션)
| 웹캠 영상 | 차선 인식 버드아이뷰 | SLAM 지도 (test_arena) |
|---|---|---|
| ![](../docs/images/sim_lane_camera.png) | ![](../docs/images/sim_lane_birdseye.png) | ![](../docs/images/sim_slam_map_test_arena.png) |
