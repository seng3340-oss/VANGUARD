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

상황 발생과 종료는 같은 `CctvClient`를 사용한다. 기존 `vanguard_interface`는 Python 구독기·클라이언트를 묶는 패키지다. 기존 JSON 종료 응답은 성공 여부와 설명만 전달하고, 상황을 종료하면서 추적 이력을 비운다. 발생 시에는 추적을 유지하고 좌표와 시각을 반환해야 하므로 `vanguard_msgs`에서 공통 서비스 코드를 생성한다.

```bash
# 저장소 루트에서 관제와 CCTV 양쪽을 같은 규격으로 빌드한다.
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to vanguard_interface detecting
source install/setup.bash
ros2 interface show vanguard_msgs/srv/StartSituation
```

- [서비스 정의](../vanguard_msgs/srv/StartSituation.srv)는 `/detecting/start_situation`에 등록한다. ROS 도메인 8의 격리된 시험 환경에서 기존 관제 노드의 클라이언트를 통해 `result = await client.start_situation(situation_id)`로 호출한다.
- 요청은 `uint64 situation_id` 한 개다. 관제 화면의 `/cam/detect`에서 읽어온 ID를 전달한다. 백엔드와 JSON 토픽은 브라우저가 정확히 표현할 수 있는 `0 ≤ id < 2^53` 범위를 사용한다.
- 응답은 `bool success`, `string message`, `uint64 situation_id`, `geometry_msgs/PointStamped position`이다. `position.header.frame_id`에는 지도 이름, `position.header.stamp`에는 마지막 관측 시각, `position.point.x/y/z`에는 미터 단위의 좌표가 들어간다. map의 지면에서 z는 0이다. 관제는 이 값을 `position.frame_id`, `position.stamp`, `position.x/y/z`로 변환한다.
- 성공 시 CCTV는 활성 상황의 탐지 주기 발행을 중지한다. 같은 ID로 재시도하면 같은 좌표를 반환한다. 종료 요청이 성공하면 다음 상황을 받을 수 있다.
- 실패 시 `success=false`이며 입력 오류나 좌표 무효 원인을 `message`에서 확인한다. ROS 기본 좌표는 사용하지 않고 관제에서는 `position=null`로 처리한다. 실패하면 탐지 발행을 계속한다.
- 관제에서 버튼을 사용하는 방법은 [관제 API](../app/backend/README.md#cctv-상황-발생과-종료)를 참고한다.

## CCTV 상황 종료

기존 노드에 `CctvClient(node)`를 연결한 다음 `await client.end_situation(situation_id, request_id=uuid4())`로 요청할 수 있습니다. 노드의 ROS 실행기와 호출 코드는 같은 비동기 이벤트 루프에서 실행합니다. 클라이언트는 `/detecting/end_situation`에 요청을 발행하고 `/detecting/end_situation/response`에서 요청 ID와 상황 ID가 일치하는 결과를 기다립니다. 양쪽 토픽은 `std_msgs/msg/String`에 JSON을 담아 `RELIABLE`, `KEEP_LAST(10)`, `VOLATILE`로 통신합니다.

FastAPI는 도메인 `8`의 기존 관제 노드에 이 클라이언트를 연결합니다. 호출 방법은 [FastAPI CCTV 제어 API](../app/backend/README.md#cctv-상황-발생과-종료)를 참고하세요.

## AMR 인터페이스 규격

### 순찰 시작·정지 요청

`amr_pub`은 실행할 때 지정한 명령을 한 번 보냅니다. AMR 팀의 `swat_interfaces` 클라이언트를 사용하며, 각 토픽의 JSON 요청과 응답 타입은 `std_msgs/msg/String`입니다.

| 명령 | 요청 토픽 | 응답 토픽 |
| --- | --- | --- |
| `start_patrol` | `/swat/start_patrol` | `/swat/start_patrol/response` |
| `stop` | `/swat/stop` | `/swat/stop/response` |

AMR과 같은 ROS 도메인과 검색 설정을 사용합니다.

```bash
ros2 run vanguard_interface amr_pub start_patrol
ros2 run vanguard_interface amr_pub stop
```

응답에는 `request_id`, `success`, `message`가 들어갑니다. 명령 결과를 확인하지 못한 경우 출력된 UUID를 `--request-id`에 붙여 같은 요청을 다시 확인할 수 있습니다.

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
| `/robot2/tactical_status`, `/robot8/tactical_status` | `std_msgs/msg/String` (JSON) | 목표 5 Hz | 로봇별 준비 상태, 작업 진행, 지도 위치 |
| `/swat/mission_state` | `std_msgs/msg/String` (JSON) | 목표 5 Hz | 전체 임무 상태, 모드, 로봇 목록 |

`amr_sub`와 FastAPI 관제 노드는 `RELIABLE`, `KEEP_LAST(10)`, `VOLATILE` QoS로 같은 상태 토픽을 구독합니다. `amr_sub`에서는 `latest_robot_status`와 `latest_mission_state`로 최신값을 읽을 수 있습니다.

- 로봇별 상태는 `header`, `robot`, `task_id`, `state`, `ready`, `note`, `position_valid`를 사용합니다. `state`는 `0` 진행 중, `1` 작업 완료, `2` 실패, `3` 추가 작업 없음입니다.
- `position_valid=true`이면 `/swat/map`의 `site` 프레임에는 상태 헤더가 `site`인 `x, y, yaw`를 사용합니다. `map` 프레임에서는 `map_x, map_y, map_yaw`를 사용합니다.
- 전체 임무 상태에서는 `header`, `state`, `mode`, `robots`를 사용합니다.
- 작업 상태를 처음 받은 로봇은 이후 해당 상태 토픽을 마지막으로 수신한 시각을 기준으로 연결을 판정합니다. **2초 동안 새 상태가 없으면 수신 중단**으로 표시합니다. 이 경우에도 배터리나 영상의 수신 여부는 각각 확인할 수 있습니다.

FastAPI 관제 노드는 검증된 상태를 화면에 전달하고 작업은 `robot_tasks`, 유효한 위치는 `robot_positions`에 기록합니다. 저장한 이력과 CCTV 프레임은 관제의 **저장 이력**에서 조회합니다.

```bash
ros2 topic info -v /robot2/tactical_status
ros2 topic info -v /robot8/tactical_status
ros2 topic info -v /swat/mission_state
```
