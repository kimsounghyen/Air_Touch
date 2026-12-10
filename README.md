# autonomous-mobile-bot

젯슨 오린 NX + OpenRB-150 + XL430-W250-T 차동구동 자율주행차 프로젝트 저장소입니다.
PC에서 수정하고 `git push`, 젯슨에서는 `git pull`만 하면 최신 코드가 들어오도록 정리했습니다.

![시스템 구성](docs/images/system_architecture.svg)

## 차량 프로토타입 (샤시 v0.1)

3층 적층형 차동구동 차체입니다. 1층 전원(배터리·전원 PCB·XL430), 2층 연산(젯슨·OpenRB·웹캠), 3층 라이다.
Fusion 360으로 옮기기 전 배치 초안이며, 3D 미리보기는 [hardware/chassis/chassis_v0_preview.html](hardware/chassis/chassis_v0_preview.html)을 브라우저로 열면 돌려 볼 수 있습니다.

![샤시 v0.1 3D](docs/images/chassis_v01_3d.png)

| 측면 | 층별 배치 (위에서 본 모습) |
|---|---|
| ![측면](docs/images/chassis_side_view.png) | ![층별 배치](docs/images/chassis_top_views.png) |

## 전원부 PCB (3S 전원 분배 보드 v1.2)

3S LiPo → 15A 퓨즈 → P-MOSFET 전원 스위치 → 젯슨용 / OpenRB용 XT60 출력 2개. 크기 95 × 60mm, M3 고정 구멍 4개.

| 윗면 | 아랫면 |
|---|---|
| ![PCB 윗면](docs/images/pcb_v12_3d_top.png) | ![PCB 아랫면](docs/images/pcb_v12_3d_bottom.png) |

회로도와 부품 목록은 [hardware/power_pcb](hardware/power_pcb/README.md)에 있습니다.

## 하드웨어 구성

| 구분 | 부품 |
|---|---|
| 연산장치 | Jetson Orin NX, ROBOTIS OpenRB-150 |
| 센서 | 웹캠 FHD 1080p, 2D 라이다 |
| 구동부 | ROBOTIS XL430-W250-T ×2 (차동구동) |
| 전원부 | 3S LiPo (XT60), 전원 분배 PCB v1.2, XT60(F)-DC5525(M), XL4015 벅컨버터 |
| 기구 | Fusion 360 설계, M규격 나사 |

## 폴더 구조

```
autonomous-mobile-bot/
├── motor_control/            모터 제어 (실차)
│   ├── openrb_firmware/      OpenRB-150 아두이노 펌웨어 (.ino)
│   ├── jetson/               젯슨에서 돌리는 파이썬 (openrb_bridge.py, demo_drive.py)
│   └── README.md             통신 프로토콜, 지연 시간, 사용법
├── ros2_ws/                  ROS 2 Humble 워크스페이스 (젯슨에서 그대로 colcon build)
│   └── src/av_sim/           Gazebo 시뮬레이션 패키지 (URDF, 월드, 런치)
├── hardware/
│   ├── power_pcb/            전원 분배 보드 KiCad 원본, 거버, BOM, JLCPCB 조립 파일
│   └── chassis/              샤시 3D 미리보기 (Fusion 360 원본은 여기에 추가 예정)
├── docs/images/              구성도, 샤시·PCB 이미지
└── requirements.txt          파이썬 패키지 목록
```

## 젯슨 오린 NX에서 처음 받기 (한 번만)

```bash
sudo apt update && sudo apt install -y git python3-pip
cd ~
git clone https://github.com/kimsounghyen/autonomous-mobile-bot.git
cd autonomous-mobile-bot
pip3 install -r requirements.txt

# OpenRB-150 USB 시리얼 권한 (한 번 하고 재로그인)
sudo usermod -aG dialout $USER
```

비공개 저장소라면 clone할 때 GitHub 아이디와 **Personal Access Token**(비밀번호 대신)을 물어봅니다.
GitHub → Settings → Developer settings → Personal access tokens에서 `repo` 권한 토큰을 만들고, 한 번만 입력하도록 저장해 두세요.

```bash
git config --global credential.helper store   # 첫 pull 때 입력한 토큰을 기억
```

## 평소 작업 흐름

PC(또는 Claude)에서 수정 → push:
```bash
git add -A
git commit -m "무엇을 바꿨는지"
git push
```

젯슨에서 최신 코드 받기:
```bash
cd ~/autonomous-mobile-bot
git pull
```

ROS 2 패키지를 고쳤다면 젯슨에서 다시 빌드합니다 (`--symlink-install`이라 파이썬·런치 파일만 바뀐 경우는 보통 재빌드 없이 반영됨):
```bash
cd ~/autonomous-mobile-bot/ros2_ws
colcon build --symlink-install
source install/setup.bash
```

젯슨에서 직접 고친 내용이 있으면 pull 전에 `git stash`로 치워 두거나, 젯슨에서도 commit 후 push 하세요. 충돌을 줄이려면 **수정은 한 곳(PC)에서, 젯슨은 pull만** 하는 것을 권장합니다.

## 바로 실행해 보기

모터 구동 데모 (OpenRB-150에 펌웨어를 올린 뒤, 젯슨에서):
```bash
cd ~/autonomous-mobile-bot/motor_control/jetson
python3 demo_drive.py --port /dev/ttyACM0
```

시뮬레이션 (Ubuntu 22.04 PC, ROS 2 Humble + Gazebo Fortress):
```bash
cd ~/autonomous-mobile-bot/ros2_ws
colcon build --symlink-install && source install/setup.bash
ros2 launch av_sim sim.launch.py
```

자세한 내용은 각 폴더의 README를 보세요:
[motor_control](motor_control/README.md) · [av_sim](ros2_ws/src/av_sim/README.md) · [power_pcb](hardware/power_pcb/README.md)

## 올리지 않는 것

빌드 결과물(`ros2_ws/build`, `install`, `log`), `__pycache__`, rosbag 녹화 파일, KiCad 백업, zip 압축본은 `.gitignore`로 제외했습니다.
GitHub는 100MB 넘는 파일을 받지 않으니 큰 데이터는 따로 보관하세요.
