# av_bringup: 실차 실행 (젯슨 오린 NX)

설치는 [setup/README.md](../../../setup/README.md) 를 먼저 끝내세요.

```bash
ros2 launch av_bringup bringup.launch.py          # 모델 + OpenRB 브리지 + 라이다 + 웹캠
ros2 run av_bringup teleop_keyboard.sh            # 다른 터미널: 키보드 운전
```

## 패키지 구성 (ros2_ws/src)

| 패키지 | 내용 |
|---|---|
| `av_description` | 로봇 URDF (`urdf/av_bot.urdf.xacro`). **실차와 시뮬레이션이 같은 파일**을 씀. 치수는 샤시 v1 기준 |
| `av_base` | OpenRB-150 브리지 노드 `openrb_bridge`, 하드웨어 없이 시험하는 가상 보드 `fake_openrb` |
| `av_bringup` | 런치, 센서 설정(YDLIDAR X4 PRO, usb_cam), udev 규칙, 텔레옵 |
| `av_sim` | Gazebo 시뮬레이션 (PC용) |
| `third_party/ydlidar_ros2_driver` | 설치 스크립트가 받아 오는 라이다 드라이버 (git에 안 올림) |

## 런치 파일

| 명령 | 켜지는 것 |
|---|---|
| `ros2 launch av_bringup bringup.launch.py` | 전부. 옵션: `lidar:=false` `camera:=false` `fake_openrb:=true` `lidar_yaw:=3.14159` |
| `ros2 launch av_bringup base.launch.py` | OpenRB 브리지만 (`fake:=true` 면 가상 보드) |
| `ros2 launch av_bringup lidar.launch.py static_tf:=true` | 라이다만 (URDF 없이 단독 확인) |
| `ros2 launch av_bringup camera.launch.py width:=1280 height:=720` | 웹캠만 |
| `ros2 launch av_bringup teleop.launch.py` | 게임패드 텔레옵 (LB 누르고 있는 동안만 움직임) |
| `ros2 run av_bringup teleop_keyboard.sh` | 키보드 텔레옵 (0.10 m/s, 1.0 rad/s로 시작) |
| `ros2 launch av_description display.launch.py` | 하드웨어 없이 모델만 RViz로 |

라이다와 웹캠 노드는 장치가 없거나 빠지면 3초마다 다시 시작합니다. OpenRB 브리지는 USB가 빠지면 2초마다 다시 연결합니다.

## 토픽 · 좌표계

시뮬레이션(av_sim)과 이름이 같아서, 시뮬레이션에서 만든 노드를 실차에 그대로 쓸 수 있습니다.

| 토픽 | 타입 | 발행 | 비고 |
|---|---|---|---|
| `/cmd_vel` | geometry_msgs/Twist | 텔레옵, 자율주행 노드 | 0.5초 끊기면 정지 |
| `/odom` | nav_msgs/Odometry | openrb_bridge | 50Hz, odom → base_footprint |
| `/joint_states` | sensor_msgs/JointState | openrb_bridge | 바퀴 각도·속도 |
| `/battery_state` | sensor_msgs/BatteryState | openrb_bridge | 1Hz, XL430이 읽은 입력 전압 |
| `/scan` | sensor_msgs/LaserScan | ydlidar_ros2_driver | 10Hz, 0.12~10 m, frame `lidar_link` |
| `/camera/image_raw`, `/camera/camera_info` | sensor_msgs/Image, CameraInfo | usb_cam | frame `camera_optical_frame` |
| `/tf`, `/tf_static` | | openrb_bridge, robot_state_publisher | |

```
odom ─(openrb_bridge)→ base_footprint ─→ base_link (바퀴 축, 지면+33mm)
                                          ├─ left_wheel / right_wheel   (±80mm, /joint_states)
                                          ├─ front_caster / rear_caster (±72mm)
                                          ├─ camera_link (앞 85mm, 2층 위, 15° 아래) ─ camera_optical_frame
                                          └─ lidar_link  (중앙, 지면+183mm 스캔면)
```

## OpenRB 브리지 (`av_base/config/openrb.yaml`)

| 파라미터 | 기본값 | 설명 |
|---|---|---|
| `port` | `/dev/openrb` | |
| `wheel_radius` / `wheel_separation` | 0.033 / 0.160 m | 샤시 v1, URDF와 같아야 함 |
| `left_dir` / `right_dir` | 1 / -1 | 모터 장착 방향 (좌우 대칭이라 오른쪽 반대) |
| `max_linear` / `max_angular` | 0.15 m/s / 2.0 rad/s | 시뮬레이션과 같은 값 (하드웨어 최고 약 0.178 m/s) |
| `max_wheel_rpm` | 50 | 넘으면 v, w를 같은 비율로 줄여 궤적 유지 (0.178 m/s ≈ 51.5rpm보다 낮게) |
| `max_linear_accel` / `max_angular_accel` | 0.5 m/s² / 4.0 rad/s² | 급출발 방지 |
| `cmd_timeout` | 0.5 s | `/cmd_vel` 끊기면 정지 (펌웨어 워치독 300ms와 이중 안전장치) |
| `publish_tf` | true | 나중에 EKF(robot_localization)를 쓰면 false |
| `low_voltage_cutoff` / `low_voltage_hold` | 10.0 V / 3 s | 3S 배터리 보호. 걸리면 모터 정지 후 잠금, 노드 재시작으로 해제 |

서비스: `ros2 service call /openrb_bridge/reset_odometry std_srvs/srv/Trigger` (오도메트리 0으로)

## 처음 켜 보기 (실차 점검 순서)

**바퀴를 바닥에서 띄운 상태로** 시작하세요.

1. **OpenRB만**: `ros2 launch av_bringup bringup.launch.py lidar:=false camera:=false`
   - 로그에 `OpenRB 연결됨` → `ros2 topic hz /odom` 이 약 50Hz
   - `ros2 topic echo /battery_state --field voltage` 가 배터리 전압(11~12.6V)과 비슷한지
2. **바퀴 방향**: `ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.05}}"`
   - 두 바퀴가 모두 **앞으로** 돌아야 함. 한쪽이 거꾸로면 `openrb.yaml` 의 그 쪽 `*_dir` 부호를 바꿈
   - `angular: {z: 0.5}` 로 바꿔 위에서 봤을 때 **반시계(왼쪽)** 로 도는지
3. **오도메트리 보정** (바닥에 내려서): 줄자로 1 m 표시 → 키보드로 직진 → `ros2 topic echo /odom --field pose.pose.position`
   - 1 m 갔는데 x가 0.95면 `wheel_radius` 를 0.033 × 1/0.95 로. 제자리 360° 회전 후 각도가 덜/더 나오면 `wheel_separation` 조정 (URDF 값도 같이)
4. **라이다**: `ros2 launch av_bringup bringup.launch.py camera:=false` 후 PC나 젯슨에서 `rviz2` (Fixed Frame `base_link`, LaserScan `/scan` QoS Best Effort)
   - 차 **앞쪽**에 상자를 놓았을 때 RViz에서도 +x(빨간 축) 쪽에 보이면 정상
   - 뒤쪽에 보이면 `lidar_yaw:=3.14159` 로 실행 (자주 쓰면 `bringup.launch.py` 기본값을 바꿈)
   - 샤시 기둥 때문에 생기는 가짜 점은 `ydlidar_x4pro.yaml` 의 `ignore_array` 로 제외
5. **웹캠**: `ros2 run rqt_image_view rqt_image_view /camera/image_raw`. 나중에 체커보드로 보정해 `config/camera_info_640x480.yaml` 을 덮어쓰기

## PC에서 원격으로 보기

같은 와이파이에서 PC(Ubuntu 22.04 + ROS 2 Humble)에도 `export ROS_DOMAIN_ID=30` 을 맞추면 `rviz2`, `ros2 topic` 이 그대로 됩니다.
RViz 설정은 `ros2_ws/src/av_description/rviz/av_bot.rviz` 를 쓰면 로봇 모델·라이다·오도메트리·카메라가 한 화면에 나옵니다.

## 하드웨어 없이 시험

```bash
ros2 launch av_bringup bringup.launch.py fake_openrb:=true lidar:=false camera:=false
ros2 run av_bringup teleop_keyboard.sh
```
가상 OpenRB는 실제 펌웨어와 같은 프로토콜(50Hz 상태 보고, 300ms 워치독)로 동작합니다. 배터리 보호 시험은
`ros2 run av_base fake_openrb --voltage 9.5` + `ros2 run av_base openrb_bridge --ros-args -p port:=/tmp/openrb_fake`.

단위 테스트: `cd ros2_ws && colcon test --packages-select av_base && colcon test-result --verbose`
