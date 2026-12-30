# VANGUARD TurtleBot ROS 2 인터페이스

`robot2`, `robot8`의 장비 데이터와 CCTV 영상·탐지 상태를 구독하고, Task에서 CCTV에 상황 종료를 요청하는 ROS 2 Jazzy 패키지입니다.

## 실행

저장소 루트에서 ROS 2 Jazzy의 표준 메시지를 사용하는 `ament_python` 패키지를 빌드합니다.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select vanguard_interface
source install/setup.bash
```

```bash
ros2 run vanguard_interface cam_sub
ros2 run vanguard_interface amr_sub
```

각 노드는 별도 터미널에서 실행하고 같은 빌드 환경을 불러옵니다. `cam_sub`는 상황 중에도 두 CCTV 영상을 계속 구독합니다. `amr_sub`는 두 로봇의 센서 데이터와 CCTV 탐지 상태를 구독합니다.

## CCTV 인터페이스

| 이름 | 타입 | 방향 | 통신 설정 |
|---|---|---|---|
| `/cam1/rgb/compressed`, `/cam2/rgb/compressed` | `sensor_msgs/msg/CompressedImage` | CCTV → `cam_sub` | 최선형, 최신 1건, 휘발성 |
| `/cam/detect` | `std_msgs/msg/String` (JSON) | CCTV → `cam_sub`, `amr_sub` | 신뢰성, 최신 1건, 휘발성 |
| `/detecting/end_situation` | `std_msgs/msg/String` (JSON) | Task → CCTV | 신뢰성, 최신 10건, 휘발성 |
| `/detecting/end_situation/response` | `std_msgs/msg/String` (JSON) | CCTV → Task | 신뢰성, 최신 10건, 휘발성 |

`amr_sub.latest_detection`에서 검증된 JSON 객체의 `header`와 `tracks`를 읽을 수 있습니다. `amr_sub.valid_tracks`에는 `position_valid=true`이면서 `LOST` 상태가 아닌 위치만 포함됩니다. 유효하지 않은 위치의 추적 상태는 전체 배열에서 확인할 수 있습니다. 탐지 메시지가 끊겨도 상황 종료 여부는 정해지지 않습니다.

## 상황 종료 요청

기존 `AmrSubscriber`에서는 운영자가 선택한 활성 상황 ID로 `node.end_situation(situation_id)`를 호출합니다. 다른 Task 노드에 통합할 때는 `EndSituationClient(node)`를 초기화 시 한 번 등록합니다. 응답 구독을 먼저 생성하므로 호출부는 ROS 노드 실행 중에 요청만 발행하면 됩니다.

```python
from vanguard_interface.task_client import EndSituationClient

end_situation_client = EndSituationClient(node)

# 운영자가 선택한 활성 상황 ID로 요청한다.
pending = end_situation_client.request_end(situation_id)
pending.future.add_done_callback(handle_end_response)

# 대기 시간 안에 응답이 없어서 재시도하기로 결정했을 때만 같은 식별자를 사용한다.
end_situation_client.request_end(pending.situation_id, request_id=pending.request_id)
```

응답의 `request_id`와 `situation_id`가 모두 일치하면 `pending.future.result()`에서 `success`와 `message`를 읽을 수 있습니다. 요청을 포기할 경우 `pending.future.cancel()`로 로컬 대기를 정리합니다. 타임아웃과 재시도 횟수는 호출부에서 정합니다.

CCTV 노드와 Task 노드의 이름은 달라도 됩니다. 양쪽의 전체 토픽 이름, 메시지 타입, 호환되는 통신 설정과 ROS 환경을 맞춥니다. 현재 요청 발행자와 응답 구독자는 기존 `amr_sub`에 등록되어 있습니다.

## 로봇 토픽

| 데이터 | robot2 | robot8 | 구독 타입 |
|---|---|---|---|
| 압축 RGB | `/robot2/oakd/rgb/image_raw/compressed` | `/robot8/oakd/rgb/image_raw/compressed` | `sensor_msgs/msg/CompressedImage` |
| 오도메트리 | `/robot2/odom` | `/robot8/odom` | `nav_msgs/msg/Odometry` |
| 배터리 | `/robot2/battery_state` | `/robot8/battery_state` | `sensor_msgs/msg/BatteryState` |

로봇의 토픽 이름은 제공된 실기기 목록을 사용합니다. `Odometry.header.frame_id`를 위치의 기준으로 확인하고, `BatteryState.percentage`는 0부터 1 사이의 값으로 해석합니다.

## 기존 FastAPI에 이벤트 저장

`/events` 노드는 ROS 2 데이터를 구독하고 기존 FastAPI의 `POST /api/events`로 전송합니다. FastAPI는 기존 MongoDB 연결을 사용해 설정된 DB의 `events` 컬렉션에 저장합니다. 연결 URI에 DB 이름이 없으면 `vanguard.events`를 사용합니다.

기존 백엔드 서버를 실행하고, 별도 터미널에서 ROS 워크스페이스를 빌드해 이벤트 노드를 시작합니다.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select vanguard_interface
source install/setup.bash
ros2 run vanguard_interface events
```

| 저장 대상 | 기본 동작 |
|---|---|
| `/cam/detect`와 상황 종료 요청·응답 | 수신한 탐지 스냅샷과 요청·응답 JSON을 기록합니다. |
| `robot2`, `robot8`의 `odom`, `battery_state` | 수신한 메시지의 필드를 기록합니다. |
| 두 CCTV와 두 로봇의 압축 영상 | 카메라별로 약 1초마다 프레임 시각, 포맷, 바이트 수를 기록합니다. |

FastAPI 주소는 `api_url`로 지정합니다. 기본값은 `http://127.0.0.1:8000/api/events`입니다. 추가 토픽은 `extra_topics`에 `/토픽=패키지/msg/타입` 형식으로 쉼표로 구분해 넣습니다. 예를 들어 `--ros-args -p extra_topics:=/robot2/scan=sensor_msgs/msg/LaserScan`으로 지정할 수 있습니다.

압축 영상 바이트까지 저장하려면 `--ros-args -p store_video_bytes:=true`를 사용합니다. 원본은 `payload.dataBase64`에 보관합니다. `video_interval_sec`와 `telemetry_interval_sec`를 각각 설정할 수 있고, 값을 `0.0`으로 두면 해당 종류의 수신 간격 제한을 해제합니다.

HTTP 재시도 시 동일 이벤트 ID를 사용해 중복 저장을 방지합니다. 이벤트는 메모리에서 전송을 기다리므로 대기열이 찼거나 노드가 종료되면 미전송 데이터가 남을 수 있습니다. 전송 제한을 넘는 큰 이벤트는 로그에 남깁니다.

## 실기기 목록에서 확인되지 않은 항목

| 회의 메모의 항목 | 확인할 내용 |
|---|---|
| `/{cam}/link` | 현장 상태와 상황 해제 기준을 합의합니다. |
| `/map` | 지도 발행자와 지도 용도를 확인합니다. |
| `/robot2/plan`, `/robot8/plan` | 내비게이션 실행 환경에서 실제 계획 경로 토픽을 확인합니다. |
| 배터리 10% 시 처리 | 저전력 시 동작은 담당 팀의 정책을 확인합니다. |

## 장비 시험용 Task Manager

`task_manager`는 CCTV 세션의 활성 상태를 관찰한다. 물리 도킹 사이클의 시작 입력은 운영자가 발행하는 독립적인 장비 시험 요청이다. `robot2`와 `robot8`에서 각각 Create 3의 `dock`, `undock` 액션 서버와 `dock_status` 발행기가 실행 중이어야 한다. ROS 환경은 각 장비의 실제 설정을 사용한다.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select detecting vanguard_interface
source install/setup.bash
ros2 launch vanguard_interface docking_task.launch.py
```

| 토픽 | 방향 | 타입 및 의미 |
| --- | --- | --- |
| `/cam/detect` | CCTV → Task Manager | String JSON, 세션 상태 관찰 |
| `/equipment_test/start` | CCTV PC의 cctv_equipment_test → Task Manager | Empty, 장비 시험 한 건 시작 |
| `/{robot}/task/command` | Task Manager → 도킹 어댑터 | String, 시험 ID와 동작(undock 또는 dock) |
| `/{robot}/task/result` | 도킹 어댑터 → Task Manager | String, 시험 ID·동작·결과(done 또는 failed) |
| `/{robot}/dock_status` | 베이스 → Task Manager | irobot_create_msgs/msg/DockStatus, 실제 도킹 상태 |
| `/task/status` | Task Manager → 운영자 | String, 시험 ID와 undock → holding → dock → both_docked 진행 상태 또는 fault |

다른 터미널에서 같은 ROS 환경을 불러온 뒤 `ros2 topic echo /task/status`로 진행 상태를 확인한다. 두 대가 도킹되어 있고 어댑터가 연결된 상태에서 CCTV PC의 터미널에서 운영자가 아래 1회 발행기를 실행하면 **연결된 장비가 실제로 움직인다.**

```bash
ros2 run detecting cctv_equipment_test
```

Task Manager는 각 로봇이 언도킹에 성공하고 두 대의 최신 도킹 상태가 모두 해제로 확인된 시점부터 자체 시계로 15초를 센다. 이후 두 대에 도킹을 요청하고 성공 응답과 최신 상태를 확인해 완료를 발행한다. 대기 중에는 추가 시험 요청을 무시한다. 동작별 제한 시간은 기본 150초(`motion_timeout_sec`)다. 한 대의 실패나 시간 초과는 fault로 기록한다. 한 대만 언도킹한 경우 운영자가 양쪽 상태를 확인·복구한 뒤 노드를 재시작한다. CCTV 세션 종료는 별도 운영 절차다.
