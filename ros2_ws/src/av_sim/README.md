# av_sim: 자율주행차 Gazebo 시뮬레이션 (v0)

ROS 2 **Humble** + **Gazebo Fortress**(ros_gz) 기준, Ubuntu 22.04용입니다.
젯슨 오린 NX(JetPack 6, Ubuntu 22.04)와 같은 ROS 2 버전이라 여기서 만든 노드를 실차에 그대로 옮길 수 있습니다.

## 들어 있는 것
| 파일 | 내용 |
|---|---|
| `../av_description/urdf/av_bot.urdf.xacro` | 차량 모델 (실차와 공용, av_description 패키지로 옮김): 샤시 v1 판 3층, 바퀴 Ø66·간격 160mm 차동구동, 앞뒤 볼캐스터, 웹캠(2층 앞, 15° 아래), YDLIDAR X4 PRO(3층 중앙) |
| `worlds/test_arena.sdf` | 4×4m 연습장: 벽, 장애물 3개, 바닥 흰 차선 사각 루프 |
| `config/gz_bridge.yaml` | Gazebo↔ROS 2 토픽 연결 |
| `launch/sim.launch.py` | Gazebo + 차량 생성 + 브리지 + RViz 한 번에 실행 |

토픽: `/cmd_vel`(입력), `/odom`, `/tf`, `/joint_states`, `/scan`, `/camera/image_raw`, `/camera/camera_info`

## 1. 설치 (Ubuntu 22.04에서 한 번만)
```bash
# ROS 2 Humble 저장소 추가
sudo apt update && sudo apt install -y software-properties-common curl
sudo add-apt-repository universe
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu jammy main" | sudo tee /etc/apt/sources.list.d/ros2.list
sudo apt update

# ROS 2 + Gazebo(Fortress) + 필요한 패키지
sudo apt install -y ros-humble-desktop ros-humble-ros-gz ros-humble-xacro \
  ros-humble-teleop-twist-keyboard python3-colcon-common-extensions
echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc && source ~/.bashrc
```
NVIDIA 그래픽카드라면 `소프트웨어 & 업데이트 > 추가 드라이버`에서 권장 드라이버를 켜 주세요(카메라·라이다 시뮬레이션이 훨씬 빨라집니다).

## 2. 빌드
```bash
# 저장소를 clone했다면 ros2_ws 폴더가 그대로 워크스페이스입니다 (복사 필요 없음)
cd ~/autonomous-mobile-bot/ros2_ws && colcon build --symlink-install
source install/setup.bash
```

## 3. 실행
```bash
ros2 launch av_sim sim.launch.py
```
다른 터미널에서 키보드로 운전:
```bash
source ~/ros2_ws/install/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```
(i 전진, j/l 회전, k 정지. XL430 속도 한계 때문에 최고 약 0.18m/s로 제한돼 있습니다)

느리면 카메라 해상도를 낮추세요: `ros2 launch av_sim sim.launch.py cam_w:=320 cam_h:=240 rviz:=false`

## 실차와 맞출 값 (av_description/urdf/av_bot.urdf.xacro 맨 위 property)
- `max_wheel_rad_s`: XL430-W250T 12V 무부하 약 61rpm → 5.4 rad/s. 3S(11.1~12.6V) 실측 후 수정
- 질량 1.25kg(차체) + 바퀴·센서, 무게중심 오른쪽 10mm(배터리 치우침 반영)
- 카메라 화각 78°, 실제 웹캠 사양 확인 후 `horizontal_fov` 수정
- 라이다: YDLIDAR X4 PRO 사양(0.12~10m, 10Hz, 500점/회전)으로 맞춰 둠

## 다음 단계
실차 실행은 `av_bringup` 패키지([README](../av_bringup/README.md))에 있습니다. 토픽 이름이 같아서 여기서 만든 노드를 실차에 그대로 씁니다.
미션이 정해지면 추가합니다: SLAM(slam_toolbox) + 자율이동(Nav2), 카메라 차선 추종 노드, 장애물 회피 등.
