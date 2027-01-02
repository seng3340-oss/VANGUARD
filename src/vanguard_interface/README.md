# VANGUARD TurtleBot ROS 2 인터페이스

`robot2`, `robot8`의 장비 데이터와 AMR 작업 상태, 설정된 CCTV의 압축 영상 구독과 CCTV 상황 발생·종료 요청을 제공하는 ROS 2 Jazzy 패키지입니다.

## 실행

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to vanguard_interface
source install/setup.bash
```

```bash
ros2 run vanguard_interface cam_sub
ros2 run vanguard_interface amr_sub
```

각 노드는 별도 터미널에서 실행하고 같은 빌드 환경을 불러옵니다. 실시간 관제 화면과 저장 이력은 [기존 FastAPI의 관제 모드](../app/backend/README.md#ros-2-실시간-관제-및-저장)에서 확인할 수 있습니다.

## CCTV 영상

영상 구독 대수는 프로세스 시작 시 `VANGUARD_CCTV_COUNT`로 정합니다. 기본값은 2이고 허용 범위는 0~254입니다. 관제, `cam_sub`, CCTV 단독 녹화 프로세스에 같은 값을 지정합니다.

```bash
export VANGUARD_CCTV_COUNT=3
ros2 run vanguard_interface cam_sub
```

3대 설정은 `/cam1/rgb/compressed`부터 `/cam3/rgb/compressed`까지 각각 `sensor_msgs/msg/CompressedImage`로 구독합니다. 각 채널에 대응하는 영상 발행기가 필요합니다. QoS는 `BEST_EFFORT`, `KEEP_LAST(1)`, `VOLATILE`입니다.

## CCTV 상황 발생

상황 발생과 종료는 같은 `CctvClient`를 사용한다. `vanguard_interface`의 빌드 타입은 `ament_python`이다. [Situation.msg](msg/Situation.msg)와 [StartSituation.srv](srv/StartSituation.srv)를 구독기·클라이언트와 함께 유지한다.

ROS 2 Jazzy에서 `setup.py`가 `rosidl` 생성기를 호출한다. `data_files`는 명세와 검색 인덱스를 설치하고, `build_ext`는 Python 클래스와 rclpy가 직렬화에 쓰는 타입 지원 모듈을 생성한다. 빌드에는 ROS 개발 패키지, Python 개발 헤더와 NumPy가 필요하다. 두 노드 모두 다시 빌드한 뒤 새 셸에서 같은 설치 공간을 불러온다.

```bash
# 저장소 루트에서 관제와 CCTV 양쪽을 같은 규격으로 빌드한다.
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to vanguard_interface detecting
source install/setup.bash
ros2 interface show vanguard_interface/msg/Situation
ros2 interface show vanguard_interface/srv/StartSituation
# 설치한 타입으로 요청과 응답을 직렬화한 뒤 모든 필드가 복원되는지 검사한다.
python3 -m pytest -q src/vanguard_interface/test
```

- [서비스 정의](srv/StartSituation.srv)는 `/detecting/start_situation`에 등록한다. ROS 도메인 8의 격리된 시험 환경에서 기존 관제 노드의 클라이언트를 통해 `result = await client.start_situation(situation_id)`로 호출한다.
- 요청은 `uint64 situation_id` 한 개다. 관제 화면의 `/cam/detect`에서 읽어온 ID를 전달한다. 백엔드와 JSON 토픽은 브라우저가 정확히 표현할 수 있는 `0 ≤ id < 2^53` 범위를 사용한다.
- 응답의 `success`와 `message`는 처리 결과와 사유다. `situation`은 `vanguard_interface/msg/Situation` 타입이다. `situation.situation_id`가 요청 번호와 같고 `success=true`일 때 좌표를 사용한다.
- `situation.position`은 `geometry_msgs/PointStamped`다. `header.frame_id`는 지도 좌표계, `header.stamp`는 마지막 관측 시각, `point.x/y/z`는 미터 단위 좌표다. 관제 클라이언트가 기존 HTTP 응답의 `position.frame_id`, `position.stamp`, `position.x/y/z`로 변환한다.
- 성공 시 CCTV는 활성 상황의 탐지 주기 발행을 중지한다. 같은 ID로 재시도하면 같은 좌표를 반환한다. 종료 요청이 성공하면 다음 상황을 받을 수 있다.
- 실패 시 `success=false`이며 입력 오류나 좌표 무효 원인을 `message`에서 확인한다. ROS 기본 좌표는 사용하지 않고 관제에서는 `position=null`로 처리한다. 실패하면 탐지 발행을 계속한다.
- 관제에서 버튼을 사용하는 방법은 [관제 API](../app/backend/README.md#cctv-상황-발생과-종료)를 참고한다.

## CCTV 상황 종료

기존 노드에 `CctvClient(node)`를 연결한 다음 `await client.end_situation(situation_id, request_id=uuid4())`로 요청할 수 있습니다. 노드의 ROS 실행기와 호출 코드는 같은 비동기 이벤트 루프에서 실행합니다. 클라이언트는 `/detecting/end_situation`에 요청을 발행하고 `/detecting/end_situation/response`에서 요청 ID와 상황 ID가 일치하는 결과를 기다립니다. 양쪽 토픽은 `std_msgs/msg/String`에 JSON을 담아 `RELIABLE`, `KEEP_LAST(10)`, `VOLATILE`로 통신합니다.

FastAPI는 도메인 `8`의 기존 관제 노드에 이 클라이언트를 연결합니다. 호출 방법은 [FastAPI CCTV 제어 API](../app/backend/README.md#cctv-상황-발생과-종료)를 참고하세요.

## AMR 인터페이스 규격

### 순찰 시작·정지 요청

기본 명령은 ROS 2 서비스를 한 번 호출합니다. [swat_interfaces](../amr/swat_interfaces/README.md)의 클라이언트를 사용하며 요청과 응답의 타입은 AMR 노드에서 등록한 서비스 명세와 같습니다.

| 명령 | 서비스 | ROS 2 타입 |
| --- | --- | --- |
| `start_patrol` | `/swat/start_patrol` | `std_srvs/srv/Trigger` |
| `stop` | `/swat/stop` | `std_srvs/srv/Trigger` |
| 좌표 요청 | `/swat/declare_emergency` | `swat_interfaces/srv/DeclareEmergency` |

관제와 AMR의 ROS 도메인과 탐색 설정을 맞춥니다. 순찰 시작 서비스는 `enable_patrol=true`인 서버에서 제공합니다. 아래 명령은 형식과 연결된 서버를 확인합니다.

```bash
ros2 service type /swat/start_patrol
ros2 service type /swat/stop
ros2 interface show swat_interfaces/srv/DeclareEmergency
ros2 run vanguard_interface amr_pub --help
```

`amr_pub`의 인자는 `start_patrol` 또는 `stop`입니다. ROS 응답은 `success`, `message`이며 관제 출력에서 `request_id`를 함께 제공합니다. 동일 클라이언트가 실행 중인 동안에는 같은 UUID로 대기 중인 요청과 최근 100건의 완료 결과를 재사용합니다. 별도로 시작한 CLI 프로세스 간에는 이 기록을 공유하지 않습니다.

### 장비 데이터

| 데이터 | robot2 | robot8 | 구독 타입 |
|---|---|---|---|
| 압축 RGB | `/robot2/oakd/rgb/image_raw/compressed` | `/robot8/oakd/rgb/image_raw/compressed` | `sensor_msgs/msg/CompressedImage` |
| 오도메트리 | `/robot2/odom` | `/robot8/odom` | `nav_msgs/msg/Odometry` |
| 배터리 | `/robot2/battery_state` | `/robot8/battery_state` | `sensor_msgs/msg/BatteryState` |

장비 데이터의 기본 구독 QoS는 `BEST_EFFORT`, `KEEP_LAST(5)`, `VOLATILE`입니다. 실제 발행 주기와 발행 측 QoS는 실기기 환경에서 확인합니다. 오도메트리는 `header.frame_id`를 함께 해석하고, 배터리의 `percentage`는 0부터 1 사이의 비율입니다.

### AMR 작업 상태

| 토픽 | 타입 | AMR 발행 주기 | 사용 용도 |
|---|---|---|---|
| `/robot2/tactical_status`, `/robot8/tactical_status` | `swat_interfaces/msg/TacticalStatus` | 목표 5 Hz | 로봇별 준비 상태, 작업 진행, 지도 위치 |
| `/swat/mission_state` | `swat_interfaces/msg/MissionState` | 목표 5 Hz | 전체 임무 상태, 모드, 로봇 목록 |

`amr_sub`와 FastAPI 관제 노드는 `RELIABLE`, `KEEP_LAST(10)`, `VOLATILE` QoS로 같은 상태 토픽을 구독합니다. `amr_sub`에서는 `latest_robot_status`와 `latest_mission_state`로 최신값을 읽을 수 있습니다.

- 관제는 `TacticalStatus`의 `header`, `robot`, `task_id`, `state`, `ready`, `note`와 위치를 읽습니다. `state` 상수는 0 진행, 1 완료, 2 실패, 3 남은 작업 없음입니다.
- 관제는 `/{robot}/site_transform`의 마지막 변환을 구독해 `site` 위치를 로봇의 `map` 좌표로 환산합니다. `position_valid`, `map_x`, `map_y`, `map_yaw`는 관제 내부의 필드입니다. 좌표를 검증할 수 없는 동안에도 작업 상태는 갱신합니다.
- 전체 임무 상태에서는 `header`, `state`, `mode`, `robots`를 사용합니다.
- 작업 상태를 처음 받은 로봇은 이후 해당 상태 토픽을 마지막으로 수신한 시각을 기준으로 연결을 판정합니다. **2초 동안 새 상태가 없으면 수신 중단**으로 표시합니다. 이 경우에도 배터리나 영상의 수신 여부는 각각 확인할 수 있습니다.

FastAPI 관제 노드는 검증된 상태를 화면에 전달하고 작업은 `robot_tasks`, 유효한 위치는 `robot_positions`에 기록합니다. 저장한 이력과 CCTV 프레임은 관제의 **저장 이력**에서 조회합니다.

```bash
ros2 topic info -v /robot2/tactical_status
ros2 topic info -v /robot8/tactical_status
ros2 topic info -v /swat/mission_state
```

### 구형 장비 호환

기본값은 `VANGUARD_AMR_INTERFACE=ros2`입니다. 이전 장비를 연결할 때만 관제 시작 전에 `VANGUARD_AMR_INTERFACE=json`으로 지정하면 상태 구독 및 기존 명령·응답 토픽을 `std_msgs/msg/String`으로 연결합니다. 이 경우 명령 응답은 `/response` 토픽에서 요청 번호로 구분합니다. 같은 프로세스에서는 두 규격을 동시에 등록하지 않습니다.
