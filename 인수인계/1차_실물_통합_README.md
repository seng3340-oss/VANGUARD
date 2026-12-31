# Vanguard 1차 실물 통합 · TurtleBot4 두 대의 도킹 시험

소스 기준은 `feat/phase1-docking-task`의 `dcb7a02`다. 관제 PC에서 Task Manager와 어댑터 두 개를 띄우고, 운영자가 별도 터미널에서 시작 신호를 한 번 발행한다. 두 AMR 모두 언도킹에 성공하고 최근 상태가 도킹 해제로 확인되면 **15초 대기 후 양쪽에 재도킹을 요청**한다. `/cam/detect`는 CCTV 세션 상태 관찰에 사용한다. 실물 시험의 시작 입력은 `/equipment_test/start`이며 웹캠이나 모델 가중치는 필요하지 않다.

## 1. 압축 풀기 및 빌드

ROS 2 Jazzy가 설치된 Ubuntu 24.04 PC를 사용한다. 다운로드한 ZIP을 홈 폴더 아래에 풀고 시스템 ROS 환경에서 빌드한다. 별도 CCTV PC에서 시작 신호를 발행한다면 해당 PC에도 같은 ZIP과 ROS 환경을 준비한다.

```bash
cd ~
unzip ~/Downloads/Vanguard_Phase1_Real_Docking_dcb7a02.zip
cd ~/vanguard_real_docking_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select detecting vanguard_interface
source install/local_setup.bash
ros2 interface show irobot_create_msgs/action/Undock
```

`irobot_create_msgs` 또는 `colcon`이 없는 PC에서는 Jazzy apt 저장소 설정 후 `sudo apt install ros-jazzy-irobot-create-msgs python3-colcon-common-extensions`로 설치한다.

## 2. 팀 로봇망 연결

두 로봇과 같은 Wi-Fi에 연결한다. 각 터미널에서 아래 환경을 적용한다. 팀 PC의 `/etc/turtlebot4_discovery/setup.bash`에 같은 값이 설정되어 있으면 해당 파일을 source해도 된다. 이 설정은 현재 시험장의 값이며 PC3의 Discovery Server(ID 0)가 실행 중이어야 한다.

```bash
source /opt/ros/jazzy/setup.bash
source ~/vanguard_real_docking_ws/install/local_setup.bash
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_DOMAIN_ID=8
export ROS_DISCOVERY_SERVER=192.168.109.179:11811
export ROS_SUPER_CLIENT=True
export ROS_LOCALHOST_ONLY=0
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
```

도메인이나 서버를 바꿨다면 한 번 `ros2 daemon stop`, `ros2 daemon start`를 순서대로 실행하고 장치 발견 시간을 준다. 아래 명령으로 두 대의 `is_docked: true` 및 로봇별 dock·undock 액션을 확인한다.

```bash
ros2 topic echo /robot2/dock_status --qos-reliability best_effort --once
ros2 topic echo /robot8/dock_status --qos-reliability best_effort --once
ros2 action list -t | grep -E '^/robot(2|8)/(un)?dock '
```

## 3. 터미널 두 개에서 시험

**터미널 1 · 관제 PC** — 2절 환경을 적용하고 아래 명령을 실행한 채 둔다. 팀 전체에서 이 launch는 한 번만 실행한다.

```bash
ros2 launch vanguard_interface docking_task.launch.py
```

**터미널 2 · 운영자** — 같은 환경을 적용하고 두 로봇 주변이 준비됐을 때 아래 명령을 한 번 실행한다. **이 명령이 실제 로봇을 움직인다.**

```bash
ros2 run detecting cctv_equipment_test
```

터미널 1에서 같은 시험 ID로 `undock → holding → dock → both_docked`가 찍히면 통과다. 다음 회차는 `both_docked` 확인 후 터미널 2의 명령만 다시 실행한다. 시험을 마치면 터미널 1에서 Ctrl+C로 종료한다.

## 4. 메시지와 실패 판정

| 경로 | 발행 → 구독 | ROS 2 메시지와 의미 |
|---|---|---|
| `/equipment_test/start` | 운영자 발행기 → Task Manager | `std_msgs/msg/Empty`, 시험 1회 시작 |
| `/{robot}/task/command` | Task Manager → 해당 어댑터 | `std_msgs/msg/String`, 시험 ID와 undock 또는 dock |
| `/{robot}/task/result` | 해당 어댑터 → Task Manager | `std_msgs/msg/String`, 시험 ID·동작·done 또는 failed |
| `/{robot}/dock_status` | Create 3 → Task Manager | `irobot_create_msgs/msg/DockStatus`, 최신 물리 상태 |
| `/task/status` | Task Manager → 운영자 | `std_msgs/msg/String`, 시험 ID와 진행 상태 또는 fault |

`{robot}`은 `robot2` 또는 `robot8`이다. 각 어댑터는 해당 로봇의 Create 3 Dock·Undock 액션을 호출한다. 시작 신호 전달 로그와 실제 시험 수락은 별개이므로 터미널 1의 `undock`을 확인한다. 시작이 거절되면 최근 5초 이내의 양쪽 도킹 상태와 어댑터 구독 연결을 확인한다. `fault`는 실패 또는 동작별 제한 시간(기본 150초) 초과다. 이 경우 양쪽 로봇의 실제 상태를 확인하고 초기 도킹 상태로 복구한 뒤 재시작한다.

## 검증 이력

실물 시험 1회에서 양쪽 언도킹 완료 확인 후 약 15.000초 뒤 도킹 명령이 발행됐고 최종 `both_docked`를 확인했다. 당시 Task Manager의 네 상태 로그는 ZIP 안의 `verification/real-cycle.log`에 있다. 소스 진입점은 `src/vanguard_interface/vanguard_interface/docking_task.py`, 운영자 발행기는 `src/vision/cctv/detecting/detecting/equipment_test.py`다.
