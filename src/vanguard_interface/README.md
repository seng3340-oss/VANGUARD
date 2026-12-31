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

HTTP 전송 전 로컬 SQLite에 저장합니다. DB 저장 응답을 받은 뒤 로컬 항목을 지우며, 재전송은 같은 이벤트 ID를 사용합니다.

## 실기기 목록에서 확인되지 않은 항목

| 회의 메모의 항목 | 확인할 내용 |
|---|---|
| `/{cam}/link` | 현장 상태와 상황 해제 기준을 합의합니다. |
| `/map` | 지도 발행자와 지도 용도를 확인합니다. |
| `/robot2/plan`, `/robot8/plan` | 내비게이션 실행 환경에서 실제 계획 경로 토픽을 확인합니다. |
| 배터리 10% 시 처리 | 저전력 시 동작은 담당 팀의 정책을 확인합니다. |

## 장비 시험용 Task Manager

`task_manager`는 CCTV 세션의 활성 상태를 관찰한다. 두 로봇이 도킹·준비 상태일 때 `/cam/detect`에 새 TRACKING 상황 ID가 들어오면 두 로봇의 도킹 사이클을 시작한다. 같은 ID의 반복 메시지는 한 번만 처리한다. 로봇에는 언도킹과 도킹 명령만 보낸다. `robot2`와 `robot8`에서 각각 Create 3의 `dock`, `undock` 액션 서버와 `dock_status` 발행기가 실행 중이어야 한다. ROS 환경은 각 장비의 실제 설정을 사용한다. launch는 AMR팀의 `move/patrol.py`를 설치한 `vanguard_amr/patrol` 실행기를 각 로봇 네임스페이스에서 하나씩 기동한다. 각 patrol은 Task Manager의 명령을 기다린다.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to detecting vanguard_interface
source install/setup.bash
ros2 launch vanguard_interface docking_task.launch.py
```

| 토픽 | 방향 | 타입 및 의미 |
| --- | --- | --- |
| `/cam/detect` | CCTV → Task Manager | String JSON, 새 활성 상황에서 도킹 사이클 시작 |
| `/equipment_test/start` | CCTV PC의 cctv_equipment_test → Task Manager | Empty, 별도 장비 점검을 위한 수동 시작(선택) |
| `/{robot}/task/command` | Task Manager → 로봇별 patrol | String, 시험 ID와 동작(undock 또는 dock) |
| `/{robot}/task/ready` | patrol → Task Manager | Bool, 명령 대기 중이고 Dock·Undock 서버 연결 가능 (0.5초 주기) |
| `/{robot}/task/result` | 로봇별 patrol → Task Manager | String, 시험 ID·동작·결과(done 또는 failed) |
| `/{robot}/dock_status` | 베이스 → Task Manager | irobot_create_msgs/msg/DockStatus, 실제 도킹 상태 |
| `/task/status` | Task Manager → 운영자 | String, 시험 ID와 undock → holding → dock → both_docked 진행 상태 또는 fault |

다른 터미널에서 같은 ROS 환경을 불러온 뒤 `ros2 topic echo /task/status`로 진행 상태를 확인한다. 자동 사이클은 탐지 메시지로 시작한다. 독립적인 수동 장비 점검에도 같은 사이클을 사용하며 아래 명령은 준비된 실물 로봇을 움직인다.

```bash
ros2 run vanguard_interface cctv_equipment_test
```

Task Manager는 각 로봇이 언도킹에 성공하고 두 대의 최신 도킹 상태가 모두 해제로 확인된 시점부터 자체 시계로 15초를 센다. 이후 두 대에 도킹을 요청하고 성공 응답과 최신 상태를 확인해 완료를 발행한다. 대기 중에는 추가 시험 요청을 무시한다. 동작별 제한 시간은 기본 150초(`motion_timeout_sec`)다. 한 대의 실패나 시간 초과는 fault로 기록한다. 한 대만 언도킹한 경우 운영자가 양쪽 상태를 확인·복구한 뒤 노드를 재시작한다. CCTV 세션 종료는 별도 운영 절차다.

### Task Manager 이벤트 저장

도킹 launch는 기본으로 기존 `events` 실행기를 `task_events`라는 이름으로 함께 시작한다. 아래 항목은 시나리오 시작 전의 준비 신호부터 기록기 종료까지, 수신할 때마다 저장한다. `{robot}`은 `robot2` 또는 `robot8`이다.

| MongoDB에서 찾을 기록 | ROS 입력 |
|---|---|
| ROS 실행 로그 (`kind: "ros_log"`) | 같은 ROS 도메인의 `/rosout`에 발행된 DEBUG·INFO·WARN·ERROR·FATAL. 로거명, 원문, 레벨, ROS 시각, 코드 파일·함수·행을 보관한다. |
| 시작·준비·실제 도킹 상태 | `/equipment_test/start`, `/{robot}/task/ready`, `/{robot}/dock_status`. 값이 반복돼도 수신한 메시지를 개별 기록한다. |
| 작업 진행·명령·결과 | `/task/status`, `/{robot}/task/command`, `/{robot}/task/result`. 기존 작업 ID와 UI가 읽는 정상 사이클 12건을 유지한다. |
| 도킹 액션 상태·피드백 | 두 로봇의 `dock`, `undock` 각각에 대해 `_action/status`와 `_action/feedback`. 발행된 메시지의 goal ID와 필드를 보관한다. |
| CCTV 상황 | JSON 모드의 `/cam/detect`, `/detecting/end_situation`, `/detecting/end_situation/response`. 로컬 remap을 사용하면 실제 수신 토픽명으로 기록한다. |

기록기는 ROS 로깅 레벨을 바꾸지 않는다. DEBUG까지 필요한 노드는 해당 노드의 실행 설정에서 DEBUG 발행을 켠다. 일반 터미널 출력, 영상 바이트, 액션 서비스 호출 본문은 위 항목과 별개다. 기본 `task_only=true`는 도킹 작업과 위 로그에 집중한다. 전체 기록 노드는 추가로 영상 메타데이터·오도메트리·배터리도 수집한다.

[백엔드의 MongoDB 설정](../app/backend/README.md#task-manager--mongodb)을 적용한다. 다른 PC의 백엔드는 `api_url:=http://<서버>:8000/api/events`로 지정한다. 같은 도메인과 토픽을 수집하는 전체 `events` 노드가 이미 실행 중이면 도킹 launch에 `record_events:=false`를 지정해 한 기록기만 사용한다.

수신한 메시지는 기록기 PC의 `${XDG_STATE_HOME:-~/.local/state}/vanguard/events/`에 SQLite 파일로 먼저 보관한다. API 주소·ROS 도메인·기록기 이름이 같은 설정으로 다시 시작하면 미전송 메시지를 이어 보낸다. 서버가 개별 메시지를 형식·크기 오류로 거부하면 해당 행을 `outbox.rejection`에 사유와 함께 보관한다. 수집 전에 사라진 메시지, 센서의 Best Effort 전송 손실, 디스크가 가득 차서 기록할 수 없는 경우까지 복구할 수는 없다.

### 합성 CCTV와 관제 UI를 함께 여는 가상 통합 시험

다음 명령은 그래픽 세션이 있는 이 PC에서 FastAPI와 Next.js를 시작하고, 브라우저 관제 창과 합성 CCTV 창을 연다. 팀의 CCTV 노드는 합성 영상을 발행하고 두 개의 실제 `patrol.py` 프로세스는 가상 도킹 액션 서버와 통신한다. 매회 별도 ROS 네임스페이스를 사용한다.

ROS 작업공간을 빌드하고 `install/setup.bash`를 불러온 터미널에서 실행한다. 실행에 사용하는 Python에는 `src/app/backend/requirements.txt`의 패키지가 필요하다. 관제 프런트엔드의 Node 의존성, Chrome, ROS Python의 OpenCV GUI, 읽기·쓰기가 가능한 `backend/.env`의 MongoDB 설정도 사용한다.

```bash
python src/vanguard_interface/tools/virtual_desktop_test.py --runs 10
```

각 회차는 다음 순서로 확인한다.

1. 두 가상 베이스가 도킹·준비 상태를 보고하면 합성 CCTV가 영상을 발행한다. Task Manager가 같은 세션의 `/cam/detect`를 받아 두 AMR에 언도킹을 요청한다.
2. 두 성공 응답과 도킹 해제 센서 상태가 모이면 Task Manager가 15초를 기다린 뒤 각각 재도킹을 요청한다. 마지막으로 언도킹하는 로봇을 회차마다 바꾼다.
3. 두 도킹 성공 응답과 센서 상태를 확인한 뒤 같은 상황의 반복 메시지로 다시 시작하지 않는지 검사한다. 이어서 시험기가 CCTV 상황 종료를 요청하고 종료 응답과 빈 탐지 상태를 확인한다.
4. 이벤트 기록기가 FastAPI로 전송한 데이터를 `vanguard.events`에서 읽어 작업 ID별 상태 4건, 명령 4건, 결과 4건을 대조한다. 탐지·센서·ROS 로그·상황 종료 요청과 응답은 해당 회차의 고유 네임스페이스로 확인한다. 관제 창에서도 같은 작업 ID, 두 대 도킹 완료 상태, 이력 12행을 확인해야 회차가 통과한다.

실행 시 출력하는 디렉터리에 `summary.csv`, 회차별 ROS 로그와 관제 화면 캡처가 저장된다. `--output`으로 새 결과 경로를 지정할 수 있다. 시험이 끝나면 시험기가 연 창과 서버가 종료된다.
