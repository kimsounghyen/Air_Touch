# av_sim: 자율주행차 Gazebo 시뮬레이션

ROS 2 **Humble** + **Gazebo Fortress**(ros_gz), Ubuntu 22.04 기준. 설치·빌드는 [ros2_ws/README.md](../../README.md) 참고.

## 들어 있는 것
| 파일 | 내용 |
|---|---|
| `urdf/av_bot.urdf.xacro` | 차량 모델 (샤시 v1 조립 모델 실측값) |
| `worlds/test_arena.sdf` | 4×4m 연습장: 벽, 장애물 3개 (SLAM·Nav2용) |
| `worlds/lane_track.sdf` | 4×4m 안에 스타디움형 차선 트랙, 차선 폭 0.40m, 흰 실선 2개 (차선 추종용) |
| `worlds/house.sdf` | 8×6m 집 구조: 방 4개 + 복도, 문 폭 0.7m, 가구(상자·원기둥) |
| `tools/gen_house.py` | house.sdf 생성기 (벽·문·가구 위치 바꿀 때) |
| `tools/gen_lane_track.py` | lane_track.sdf 생성기 (트랙 치수 바꿀 때) |
| `config/gz_bridge.yaml` | Gazebo↔ROS 2 토픽 연결 |
| `launch/sim.launch.py` | Gazebo + 차량 생성 + 브리지 + RViz |

토픽: `/cmd_vel`(입력), `/odom`, `/tf`, `/joint_states`, `/scan`, `/camera/image_raw`, `/camera/camera_info`,
`/ground_truth/odom`(시뮬레이션 전용 참값 위치, 정확도 비교용)

## 실행
```bash
ros2 launch av_sim sim.launch.py                         # test_arena
ros2 launch av_sim sim.launch.py world:=lane_track.sdf   # 차선 트랙
ros2 run teleop_twist_keyboard teleop_twist_keyboard     # 다른 터미널에서 키보드 운전
```
옵션: `x:= y:= yaw:=`(출발 위치), `headless:=true`, `rviz:=false`, `cam_w:= cam_h:= cam_fps:=`, `cam_pitch:=`(rad)

## 차량 모델 치수 (샤시 v1 기준, 하드웨어 체크리스트와 동일 구성)
| 항목 | 값 |
|---|---|
| 판 | 1·2층 200×136, 3층 150×136, 두께 3mm. 아랫면 높이 50.2 / 98.2 / 156.2mm |
| 바퀴 | Ø66 × 폭 18mm, 좌우 중심 간격 160mm (바퀴 포함 폭 178mm), 바퀴축 = 차체 중심 |
| 구동 | XL430-W250T ×2, 최고 5.4rad/s(12V 무부하 약 61rpm) → 약 0.178m/s |
| 캐스터 | W420 볼 Ø15, 앞뒤 x=±72mm |
| 웹캠 | 2층 앞 마운트 위, 렌즈 높이 148mm, 렌즈면 x=117mm, 수평(숙임 0°), 화각 78° |
| 라이다 | YDLIDAR X4 PRO, 3층 위 중앙, 스캔면 높이 186mm, 0.12~10m, 10Hz·500점 |
| 기타 | 배터리(1층 오른쪽), 전원 PCB(1층 왼쪽), 젯슨(2층 뒤), OpenRB·XL4015(2층), 와이파이 안테나 2개 |
| 질량 | 차체 1.3kg + 바퀴 0.1 + 라이다 0.18 + 웹캠 0.08 ≈ 1.66kg, 무게중심 오른쪽 10mm |

실차에서 다르게 나오면 `urdf/av_bot.urdf.xacro` 맨 위 property만 고치면 됩니다.
- `max_wheel_rad_s`: 3S(11.1~12.6V)에서 실측 후 수정
- 웹캠 화각: 실제 웹캠 사양 확인 후 `horizontal_fov` 수정, 카메라 캘리브레이션 권장
