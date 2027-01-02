# VANGUARD ROS 2 인터페이스 명세

[GitHub main 기준 커밋 68be086](https://github.com/seng3340-oss/VANGUARD/commit/68be0869c1d4f4591cf52e65303d765e44ff2c15) · PR #23 병합 · ROS 2 Jazzy

로컬 관제 변경 사항을 반영해 지도 기본값, CCTV 영상 채널 설정, WebSocket 채널 순서를 갱신했다.

저장소에서 이름과 타입을 지정한 ROS 2 통신, 관제 웹 API, 시뮬레이션 연결을 코드 기준으로 정리했다. 실제 장비의 실행 여부와 주기, 외부 패키지가 자동 생성하는 파라미터 서비스와 DDS 내부 엔드포인트는 집계에서 제외했다.

## 관제 연결 구조

```mermaid
flowchart LR
    C["CCTV 1~N"] -->|"/camN/rgb/compressed"| M["FastAPI ROS 2 관제 노드"]
    D["CCTV 탐지 노드"] -->|"/cam/detect"| M
    G["AMR 통합 지도"] -->|"/swat/map · site"| M
    R["robot2 · robot8"] -->|"tactical_status · 배터리 · 영상"| M
    M -->|"WebSocket /api/monitor/live"| UI["통합관제 · 전체 영상"]
    M -->|"이벤트 및 상태 저장"| DB[(MongoDB)]
    DB -->|"FastAPI /api/events"| H["저장 이력"]
```

관제 프로세스 시작 시 `VANGUARD_CCTV_COUNT`로 영상 구독 대수를 지정한다. 설정값 3이면 cam1, cam2, cam3를 각각 구독한다. 영상이 끊겨도 설정된 채널을 화면에 유지한다. CCTV 탐지 노드의 기본 영상 출력은 cam1이다. 추가 카메라는 각 번호에 맞는 토픽에 압축 영상을 발행해야 한다.

## 1. 명령 통신 방식

| 기능 | 이름 | 구현 방식 | 관제에서 쓰는 경로 |
|---|---|---|---|
| 순찰 시작 | `/swat/start_patrol` | 요청·응답 토픽 한 쌍, 같은 이름의 Trigger 서비스도 제공 | `amr_pub start_patrol`은 토픽 사용 |
| 정지 | `/swat/stop` | 요청·응답 토픽 한 쌍, 같은 이름의 Trigger 서비스도 제공 | `amr_pub stop`은 토픽 사용 |
| 좌표 출동 | `/swat/declare_emergency` | 요청·응답 토픽 한 쌍 | AMR 패키지의 `swat_interfaces command`에서 지원. `amr_pub`의 선택지는 순찰과 정지 두 개 |
| CCTV 상황 발생 | `/detecting/start_situation` | `vanguard_msgs/srv/StartSituation` 서비스 | CctvClient가 화면에서 선택한 ID로 요청한다. |
| CCTV 상황 종료 | `/detecting/end_situation` | 기본 JSON 모드는 요청·응답 토픽 한 쌍. 선택형 typed 모드는 서비스 | FastAPI의 CctvClient는 JSON 토픽 사용 |
| 경로 이동·회전 | `/{r}/navigate_to_pose`, `/{r}/follow_path`, `/{r}/spin` | Nav2 액션 | 각 로봇의 tactical_search가 호출 |

`{r}`은 실기기 관제에서 `robot2`, `robot8` 각각을 의미한다. 예를 들어 `/{r}/odom`은 `/robot2/odom`과 `/robot8/odom` 두 토픽이다. AMR 실행 시 로봇 이름은 현장 YAML에서 결정된다. 시뮬레이션에는 `robot1`, `robot2` 조합도 있다.

**통신 표기** · 화살표 왼쪽은 발행자 또는 호출자이고 오른쪽은 구독자 또는 서버다. `String · JSON`의 실제 ROS 타입은 `std_msgs/msg/String`이며 `data`에 JSON 문자열을 담는다. 아래의 `TacticalStatus` 같은 이름은 JSON의 구조를 뜻한다. 모든 QoS 깊이는 KEEP_LAST 기준이다.

## 2. 관제 ROS 2 인터페이스

### 2.1 관제 수신

| 이름 | 구분 | ROS 2 메시지 타입 | 발행 → 수신 | 주요 필드와 용도 | 구독 QoS |
|---|---|---|---|---|---|
| `/cam{N}/rgb/compressed` | 토픽 | `sensor_msgs/msg/CompressedImage` | CCTV N → cam_sub, 관제 | N은 1부터 `VANGUARD_CCTV_COUNT`까지. 기본값 2, 허용 범위 0~254. 채널별 발행기 필요 | Best effort 1 |
| `/cam/detect` | 토픽 | `std_msgs/msg/String` · JSON | detecting → 관제 | header, tracks[]. 탐지·추적 상태 | Reliable 1 |
| `/{r}/oakd/rgb/image_raw/compressed` | 토픽 | `sensor_msgs/msg/CompressedImage` | OAK-D → amr_sub, 관제 | format, data. 로봇 RGB 영상 | 센서 |
| `/{r}/odom` | 토픽 | `nav_msgs/msg/Odometry` | 로봇 → amr_sub, 관제 | header.frame_id, child_frame_id, pose.pose, twist.twist | 센서 |
| `/{r}/battery_state` | 토픽 | `sensor_msgs/msg/BatteryState` | 로봇 → amr_sub, 관제 | percentage는 0에서 1 사이 비율. 미측정 시 NaN 가능 | 센서 |
| `/{r}/tactical_status` | 토픽 | `std_msgs/msg/String` · JSON TacticalStatus | tactical_search → amr_sub, 관제, mission_manager, 상대 로봇 | 작업 진행·준비·맵 위치. 목표 5 Hz | Reliable 10 |
| `/swat/mission_state` | 토픽 | `std_msgs/msg/String` · JSON MissionState | mission_manager → amr_sub, 관제, tactical_search, map_compare | 임무 상태·모드·로봇 목록. 목표 5 Hz | Reliable 10 |
| `/{r}/amcl_pose` | 토픽 | `geometry_msgs/msg/PoseWithCovarianceStamped` | AMCL → 관제 | header.frame_id, pose.pose, pose.covariance. 지도 기준 위치 | 센서 |
| `/swat/map` | 토픽 | `nav_msgs/msg/OccupancyGrid` | 지도 발행기 → 관제 | header.frame_id, info.width/height/resolution/origin, data[] | Reliable 1, Transient local 기본 |
| `VANGUARD_ROBOT2_TASK_TOPIC`, `VANGUARD_ROBOT8_TASK_TOPIC`에 지정한 이름 | 선택 토픽 | `std_msgs/msg/String` | 외부 작업 발행기 → 관제 | data에 작업 설명. 환경변수 설정 시 중복 상태 토픽 제외 | 센서 |

- 관제는 FastAPI의 `vanguard_web_monitor` 노드다. `VANGUARD_ROS_MONITOR=1`로 활성화하며 도메인은 `8`이다. 독립 실행 노드는 같은 도메인과 검색 설정이 필요하다.
- 센서 프로필은 BEST_EFFORT, 깊이 5, VOLATILE이다. 위 표에서 별도 표시가 없는 내구성은 VOLATILE이다.
- 위치 경로는 `VANGUARD_ROBOT2_POSE_TOPIC`, `VANGUARD_ROBOT8_POSE_TOPIC`으로 바꾼다. `VANGUARD_MAP_TOPIC`의 기본값은 `/swat/map`이며 `VANGUARD_MAP_TRANSIENT_LOCAL=0`이면 VOLATILE이다. `site` 지도는 같은 프레임의 `x, y, yaw`를 사용한다. 개별 지도(`/map`)는 `map_x, map_y, map_yaw`를 사용한다.
- 작업 상태는 마지막 수신 후 2초가 지나면 수신 중단으로 처리한다. 위치가 유효하면 지도 프레임과 일치하는 좌표를 사용한다.

### 2.2 관제 명령 요청·응답 토픽

각 행은 독립적인 ROS 2 토픽이다. 응답은 요청 경로 뒤에 `/response`를 붙인다. 아래 여덟 토픽의 QoS는 RELIABLE, 깊이 10, VOLATILE이다.

| 이름 | 구분 | ROS 2 타입 | 발행 → 구독 | JSON 필드와 타입 |
|---|---|---|---|---|
| `/swat/start_patrol` | 요청 토픽 | `std_msgs/msg/String` | amr_pub 또는 AMR CLI → mission_manager | request_id: UUID 문자열 |
| `/swat/start_patrol/response` | 응답 토픽 | `std_msgs/msg/String` | mission_manager → 요청자 | request_id: string, success: bool, message: string |
| `/swat/stop` | 요청 토픽 | `std_msgs/msg/String` | amr_pub 또는 AMR CLI → mission_manager | request_id: UUID 문자열 |
| `/swat/stop/response` | 응답 토픽 | `std_msgs/msg/String` | mission_manager → 요청자 | request_id: string, success: bool, message: string |
| `/swat/declare_emergency` | 요청 토픽 | `std_msgs/msg/String` | AMR 명령 클라이언트 → mission_manager | request_id: UUID 문자열, x 및 y: 유한한 수, frame_id: 선택 문자열 map |
| `/swat/declare_emergency/response` | 응답 토픽 | `std_msgs/msg/String` | mission_manager → 요청자 | request_id: string, success: bool, message: string |
| `/detecting/end_situation` | 요청 토픽 | `std_msgs/msg/String` | CctvClient → detecting | request_id: UUID 문자열, situation_id: 정수 |
| `/detecting/end_situation/response` | 응답 토픽 | `std_msgs/msg/String` | detecting → CctvClient | request_id: string, situation_id: int, success: bool, message: string |

**AMR 명령** · `amr_pub`은 한 번 발행하고 연결과 응답을 합쳐 기본 3초까지 기다린다. `--request-id`로 기존 UUID를 지정할 수 있다. AMR 서버는 명령별 최근 100개 ID의 응답을 메모리에 보관한다. 서버 재시작이나 캐시 만료 뒤에는 같은 ID로 다시 실행될 수 있다. 정지는 현재 임무를 끝내므로 다시 순찰하려면 임무 관리자를 재시작해야 한다.

**좌표 출동** · `x`, `y`는 map 좌표계의 미터 단위 값이다. `frame_id` 생략 시 map을 사용한다. mission_manager는 두 로봇의 준비 상태를 확인하고 지도 좌표를 현장 좌표로 변환해 출동 요청을 처리한다. 성공 응답은 요청 수락을 의미하며 이후 진행 상태는 `/swat/mission_state`와 로봇별 상태에서 확인한다. 이 커밋의 FastAPI에는 AMR 명령 전송 API가 없다.

**CCTV 종료** · `0 ≤ situation_id < 2^53`이다. 관제는 request_id와 situation_id가 모두 일치하는 응답을 수락한다. 기본 응답 제한은 3초다. CCTV는 최근 256건을 캐시하며 같은 ID에 다른 상황 번호를 보내면 충돌로 응답한다.

### 2.3 같은 이름을 사용하는 서비스와 선택형 타입

| 이름 | 구분 | 타입 | 호출자 → 서버 | 요청 / 응답 |
|---|---|---|---|---|
| `/swat/start_patrol` | 서비스 | `std_srvs/srv/Trigger` | ROS 서비스 클라이언트 → mission_manager | 빈 요청 → bool success, string message |
| `/swat/stop` | 서비스 | `std_srvs/srv/Trigger` | ROS 서비스 클라이언트 → mission_manager | 빈 요청 → bool success, string message |
| `/cam/detect` | 토픽, typed 설정 | `detecting_interfaces/msg/ThreatTrackArray` | detecting → typed 구독자 | header, tracks[] |
| `/detecting/start_situation` | 서비스, 두 모드 공통 | `vanguard_msgs/srv/StartSituation` | CctvClient → detecting | uint64 situation_id → bool success, string message, uint64 situation_id, geometry_msgs/PointStamped position |
| `/detecting/end_situation` | 서비스, typed 설정 | `detecting_interfaces/srv/EndSituation` | typed 클라이언트 → detecting | situation_id → success, message |

AMR의 두 Trigger 서비스는 JSON 명령 토픽과 함께 등록된다. CCTV는 `interface=json`이 기본이며 `interface=typed`로 시작하면 탐지와 종료의 타입이 바뀐다. FastAPI는 JSON 모드와 연결된다. typed 모드에 필요한 `detecting_interfaces` 정의는 별도 설치가 필요하다.

**상황 발생** · [StartSituation.srv](../src/vanguard_msgs/srv/StartSituation.srv)를 사용한다. 성공하면 주기 탐지를 멈추고 마지막으로 발행된 `position_valid=true`인 **최종 메시지**의 지도 좌표를 반환한다. `position.header.frame_id`는 `map`, `position.header.stamp`는 `tracks[0].last_seen`, `position.point`는 `tracks[0].position`과 같다. 최종 메시지의 좌표가 무효라면 오류를 반환하고 탐지를 계속한다. 동일 ID로 다시 호출하면 확정값은 유지된다. 압축 영상은 계속 발행한다.

### 2.4 CCTV 탐지 JSON

| 경로 | 타입 | 의미 |
|---|---|---|
| `header` | object | frame_id는 map, stamp는 sec와 nanosec |
| `tracks` | array | 활성 상황이 없으면 빈 배열 |
| `tracks[].situation_id`, `global_id` | int | 상황 종료와 대상 식별에 사용 |
| `tracks[].position` | object | x, y, z 좌표 |
| `tracks[].position_valid` | bool | 좌표 사용 가능 여부 |
| `tracks[].tracking_state` | int | 0 추적, 1 가림, 2 상실 |
| `tracks[].confidence` | number | 신뢰도 |
| `tracks[].last_seen` | object | 마지막 관측 시각 sec, nanosec |
| `tracks[].path` | array | header, point(x, y, z)로 구성한 경로 |

detecting의 영상·탐지 발행 타이머는 각각 10 Hz, 5 Hz다. 실제 입력과 활성 상황에 따라 전송 빈도는 달라진다. 관제는 CCTV 탐지 데이터에서 추적 상태와 상황 번호를 읽으며 좌표 출동은 별도의 AMR 명령으로 처리한다.

## 3. AMR 내부 토픽

L은 RELIABLE, KEEP_LAST(1), TRANSIENT_LOCAL이다. 늦게 합류한 구독자도 보관된 마지막 값을 받을 수 있다. `map_compare`는 기존 지도를 사용하는 구성, `map_merger`는 SLAM 구성에서 동작한다.

| 이름 | 구분 | ROS 2 타입 | 발행 → 구독 | 내용 |
|---|---|---|---|---|
| `/swat/map` | 토픽 | `nav_msgs/msg/OccupancyGrid` | map_compare, map_merger → tactical_search | 격자 지도. L |
| `/swat/mission_state` | 토픽 | `std_msgs/msg/String` · JSON MissionState | mission_manager → map_compare, tactical_search, 관제 | 임무 상태, 5 Hz |
| `/swat/new_objects` | 토픽 | `std_msgs/msg/String` · JSON MapObjects | map_compare → mission_manager | 기존 지도 대비 물체 목록, 1 Hz. 기존 지도 모드 |
| `/swat/seen` | 토픽 | `nav_msgs/msg/OccupancyGrid` | map_compare, map_merger → tactical_search | 관찰한 영역. L, 약 1 Hz |
| `/swat/site_markers` | 토픽 | `visualization_msgs/msg/MarkerArray` | show_site → RViz | 현장 표시용 마커. L |
| `/{r}/detections` | 토픽 | `std_msgs/msg/String` · JSON Detection | 탐지 입력 또는 시뮬레이터 → mission_manager | 로봇별 탐지 한 건. map 좌표 |
| `/{r}/map` | 토픽 | `nav_msgs/msg/OccupancyGrid` | map_server 또는 SLAM → map_compare, map_merger | 격자 지도. L |
| `/{r}/oakd/rgb/camera_info` | 토픽 | `sensor_msgs/msg/CameraInfo` | OAK-D → tactical_search | 카메라 내부 파라미터. 센서 QoS |
| `/{r}/plan` | 토픽 | `nav_msgs/msg/Path` | tactical_search 및 Nav2 → tactical_search | 자기 경로와 상대 로봇 경로, 깊이 10 |
| `/{r}/scan` | 토픽 | `sensor_msgs/msg/LaserScan` | 라이다 → nav_starter, scan_filter, tactical_search | 라이다 원본. 센서 QoS |
| `/{r}/scan_filtered` | 토픽 | `sensor_msgs/msg/LaserScan` | scan_filter → map_compare, AMCL/SLAM | 다른 로봇을 걸러낸 스캔. 센서 QoS |
| `/{r}/seen` | 토픽 | `nav_msgs/msg/OccupancyGrid` | tactical_search → map_compare, map_merger | 관찰한 영역. L, 약 1 Hz |
| `/{r}/site_transform` | 토픽 | `geometry_msgs/msg/TransformStamped` | map_compare, map_merger → mission_manager, scan_filter, tactical_search | 각 로봇의 map과 공통 site 사이의 좌표 변환. L |
| `/{r}/speed_limit` | 토픽 | `nav2_msgs/msg/SpeedLimit` | tactical_search → Nav2 controller | 속도 제한, 깊이 1 |
| `/{r}/tactical_status` | 토픽 | `std_msgs/msg/String` · JSON TacticalStatus | tactical_search → map_merger, mission_manager, scan_filter, tactical_search, 관제 | 로봇별 작업 상태, 5 Hz |
| `/{r}/tactical_task` | 토픽 | `std_msgs/msg/String` · JSON TacticalTask | mission_manager → tactical_search | 로봇 한 대의 작업 지시. L |
| `/{r}/tf` | 토픽 | `tf2_msgs/msg/TFMessage` | TF 발행 노드 → map_compare | 로봇별 동적 좌표 변환 |
| `/{r}/tf_static` | 토픽 | `tf2_msgs/msg/TFMessage` | map_compare 및 로봇 TF → map_compare | 고정 좌표 변환. Transient local |
| `/{r}/virtual_obstacles` | 토픽 | `sensor_msgs/msg/PointCloud2` | tactical_search → Nav2 costmap | 가상 장애물 점군, 깊이 1 |
| `/{r}/cmd_vel` | 토픽 | `geometry_msgs/msg/TwistStamped` | 속도 제어부 → 베이스 또는 시뮬레이터 | twist.linear, twist.angular. 측정 스크립트는 --twist로 Twist 선택 가능 |
| `/{r}/cmd_vel_nav` | 토픽 | `geometry_msgs/msg/TwistStamped` | Nav2 controller·behavior → 속도 처리부 | launch에서 cmd_vel을 재매핑한 중간 속도 명령. 외부 Nav2의 stamped 설정에 따름 |
| `/swat/show_map` | 토픽 | `nav_msgs/msg/OccupancyGrid` | show_site_map → RViz | 도면 확인용 launch의 지도 |

### 3.1 AMR JSON 필드 사전

아래 표는 `swat_interfaces`의 메시지 정의에 기록된 전체 필드다. 중첩형도 별도 행에 표시했다. `int`는 정수, `number`는 실수 좌표와 비율을 포함한 JSON 숫자다.

| 구조 | 필드와 타입 |
|---|---|
| `Stamp` | `sec: int`, `nanosec: int` |
| `Header` | `stamp: Stamp`, `frame_id: string` |
| `TacticalTask` | `header: Header`, `task_id: int`, `type: int`, `room: string`, `x: number`, `y: number`, `yaw: number`, `speed_percent: number` |
| `TacticalStatus` | `header: Header`, `robot: string`, `task_id: int`, `state: int`, `ready: bool`, `x: number`, `y: number`, `yaw: number`, `goal_x: number`, `goal_y: number`, `goal_yaw: number`, `note: string`, `position_valid: bool`, `map_x: number`, `map_y: number`, `map_yaw: number` |
| `Detection` | `header: Header`, `label: string`, `confidence: number`, `x: number`, `y: number` |
| `MapObject` | `id: int`, `x: number`, `y: number`, `size: number` |
| `MapObjects` | `header: Header`, `objects: MapObject[]` |
| `Target` | `id: int`, `label: string`, `confirmed: bool`, `hits: int`, `confidence: number`, `x: number`, `y: number`, `map_x: number`, `map_y: number` |
| `MissionState` | `header: Header`, `state: string`, `mode: int`, `room: string`, `robots: string[]`, `roles: string[]`, `rooms_done: string[]`, `targets: Target[]` |

- 로봇 작업 상태 `state`는 0 진행, 1 완료, 2 실패, 3 남은 작업 없음이다. 임무 상태 `state`는 문자열이다.
- `TacticalStatus`의 `x, y, yaw`는 site 좌표다. `position_valid=true`일 때 지도 프레임에 맞춰 `site`의 현재 위치 또는 `map_x, map_y, map_yaw`를 선택한다. 관제는 작업 상태의 로봇 이름과 토픽을 대조하고 `MissionState`에서 `header, state, mode, robots`를 추출한다.
- JSON 메시지는 `std_msgs/msg/String.data`에 UTF-8 JSON을 한 번 직렬화한다. `header.stamp.sec`, `header.stamp.nanosec`는 정수이며 nanosec의 범위는 0 이상 10억 미만이다.

## 4. AMR 내부 서비스 및 액션

### 4.1 서비스

| 서비스 이름 | 구분 | ROS 2 타입 | 클라이언트 → 서버 | 요청 → 응답 |
|---|---|---|---|---|
| `/{r}/{node}/get_state` | 서비스 | `lifecycle_msgs/srv/GetState` | nav_starter → 각 관리 노드 | 빈 요청 → current_state(id, label) |
| `/{r}/{node}/change_state` | 서비스 | `lifecycle_msgs/srv/ChangeState` | nav_starter → 각 관리 노드 | transition(id, label) → success |
| `/{r}/map_server/map` | 서비스 | `nav_msgs/srv/GetMap` | nav_starter → map_server | 빈 요청 → map(OccupancyGrid) |
| `/{r}/global_costmap/get_costmap` | 서비스 | `nav2_msgs/srv/GetCostmap` | nav_starter → 전역 비용 지도 | specs → map(Costmap) |

`{node}`는 실행 구성에 따라 map_server, amcl, controller_server, planner_server, behavior_server, velocity_smoother, collision_monitor, bt_navigator 등으로 확장된다. `tactical_search`도 `/{r}/bt_navigator/get_state`를 호출해 Nav2 준비 상태를 확인한다. 관제 명령으로 제공하는 Trigger 서비스 2개와 CCTV typed 서비스의 요청·응답 타입은 2.3절에 정리했다.

### 4.2 액션

| 액션 이름 | 구분 | ROS 2 타입 | 클라이언트 → 서버 | Goal과 역할 |
|---|---|---|---|---|
| `/{r}/navigate_to_pose` | 액션 | `nav2_msgs/action/NavigateToPose` | tactical_search → Nav2 | pose(PoseStamped), map 기준 목표 자세 |
| `/{r}/spin` | 액션 | `nav2_msgs/action/Spin` | tactical_search → Nav2 | target_yaw, time_allowance. 상대 회전각과 허용 시간 |
| `/{r}/follow_path` | 액션 | `nav2_msgs/action/FollowPath` | tactical_search → Nav2 | path, controller_id, goal_checker_id. 지정 경로 추종 |
| `/{r}/undock` | 액션 | `irobot_create_msgs/action/Undock` | move/patrol.py → 로봇 베이스 | 기본 Goal. 충전대에서 분리 |
| `/{r}/dock` | 액션 | `irobot_create_msgs/action/Dock` | move/patrol.py → 로봇 베이스 | 기본 Goal. 충전대로 복귀 |

Nav2 액션은 비동기로 목표를 보내고 수락 여부와 결과 상태를 확인한다. 목표를 교체하거나 중단할 때는 진행 중인 목표를 취소한다. 별도 실행 스크립트 `src/amr/move/patrol.py`는 도킹 주기를 시험한다. `/swat/start_patrol` 명령은 mission_manager가 처리한다.

## 5. 시뮬레이션·시험 전용 연결

| 이름 | 구분 | 타입 | 발행 → 수신 | 용도 |
|---|---|---|---|---|
| `/clock` | 토픽 | `rosgraph_msgs/msg/Clock` | swat_sim 또는 Gazebo 브리지 → 시뮬레이션 노드 | 시뮬레이션 시각 |
| `/swat_sim/truth` | 토픽 | `std_msgs/msg/String` · JSON | two_robots 또는 gz_judge → operator | 시험 정답·기록 |
| `/gz/{r}/scan` → `/{r}/scan` | 토픽 | `sensor_msgs/msg/LaserScan` | Gazebo → ROS 브리지 | 로봇별 라이다 리매핑 |
| `/gz/{r}/cmd_vel` | 토픽 | `geometry_msgs/msg/Twist` | gz_base → Gazebo | TwistStamped에서 속도 본문 변환 |
| `/gz/{r}/odom` | 토픽 | `nav_msgs/msg/Odometry` | Gazebo → gz_base | 로봇별 오도메트리 |
| `/gz/{r}/truth` | 토픽 | `nav_msgs/msg/Odometry` | Gazebo → gz_judge | 평가용 실제 위치 |
| `/gz/top` | 선택 토픽 | `sensor_msgs/msg/Image` | Gazebo → gz_record | 상단 시점 영상 |
| `/world/swat/set_pose` | Gazebo Transport 서비스 | `gz.msgs.Pose` → `gz.msgs.Boolean` | gz_judge → Gazebo | 시험용 모델 자세 설정 |

시뮬레이터는 실기기와 같은 scan, odom, 카메라 보정 정보, detections, cmd_vel 및 임무 상태 경로를 재사용한다. 저장소의 `src/vision/amr_camera`는 영상 추론 코드를 제공한다. AMR의 `/{r}/detections` 구독과 시뮬레이터의 시험 발행은 코드에서 확인된다. 실기기 탐지 발행기의 실행 여부는 현장에서 확인해야 한다.

## 6. 관제 웹 API

| 경로 | 구분 | 전송 타입 | 방향 및 데이터 |
|---|---|---|---|
| `/health` | HTTP GET | JSON | 서버 상태 |
| `/api/robots/status` | HTTP GET | JSON RobotStatus[] | 저장된 robot2, robot8 상태 |
| `/api/events` | HTTP GET | JSON | topic, start, end, after, after_id, limit으로 저장 이력 조회. limit 기본 60, 최대 120. events[], hasMore 반환 |
| `/api/events/{event_id}/image` | HTTP GET | 이미지 바이너리 | 이벤트 UUID에 해당하는 저장 영상 프레임 |
| `/api/monitor/cctv/start-situation` | HTTP POST | JSON | `situation_id`를 전달해 해당 탐지 발행을 중단하고 성공 시 지도 좌표를 받는다. |
| `/api/monitor/cctv/end-situation` | HTTP POST | JSON | 관제 → FastAPI → CCTV 종료 요청. situation_id 필수, request_id 생략 시 서버가 UUID 생성 |
| `/api/monitor/live` | WebSocket | JSON 텍스트 및 바이너리 | FastAPI → 화면. 지도, 로봇·영상·상황 상태 및 카메라별 프레임 |

- WebSocket JSON의 `unavailable`은 실시간 관제 비활성, `map`은 지도, `status`는 상태 갱신이다. 상태 본문은 robots, videos, mission, cctvDetection, archive를 담는다.
- 영상 패킷은 첫 1바이트의 채널 번호와 뒤따르는 압축 영상 원본으로 구성된다. `status.videoIds`의 배열 순서를 사용한다. CCTV N대의 인덱스는 0부터 N−1까지며 robot2는 N, robot8은 N+1이다.
- CCTV 발생·종료 요청에는 화면에 표시된 `situation_id`를 보낸다. HTTP 200 응답의 `success`와 `message`를 확인한다. 동일 요청 ID 대기 중 409, 입력 검증 오류 422, 관제 또는 통신 연결 불가 503, 응답 시간 초과 504다.
- 프런트엔드는 HTTP와 WebSocket으로 FastAPI와 통신한다. FastAPI가 ROS 구독과 CCTV 발생·종료 요청을 담당한다.

## 7. 현장 확인

아래 명령은 실행 중인 그래프의 등록 이름과 타입을 조회한다. 토픽과 서비스 이름이 같으면 종류별로 각각 확인한다.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=8
ros2 node list
ros2 topic list -t
ros2 service list -t
ros2 action list -t
ros2 topic info -v /swat/start_patrol
ros2 service type /swat/start_patrol
ros2 topic info -v /swat/declare_emergency
ros2 topic info -v /cam/detect
ros2 topic info -v /detecting/end_situation
ros2 action info /robot2/navigate_to_pose
```

## 8. 기준 소스

아래 링크는 표 작성에 사용한 커밋을 고정한다.

- [src/vanguard_interface/vanguard_interface/amr_pub.py](https://github.com/seng3340-oss/VANGUARD/blob/68be0869c1d4f4591cf52e65303d765e44ff2c15/src/vanguard_interface/vanguard_interface/amr_pub.py)
- [src/vanguard_interface/vanguard_interface/amr_status.py](https://github.com/seng3340-oss/VANGUARD/blob/68be0869c1d4f4591cf52e65303d765e44ff2c15/src/vanguard_interface/vanguard_interface/amr_status.py)
- [src/vanguard_interface/vanguard_interface/cctv_client.py](https://github.com/seng3340-oss/VANGUARD/blob/68be0869c1d4f4591cf52e65303d765e44ff2c15/src/vanguard_interface/vanguard_interface/cctv_client.py)
- [src/amr/swat_tactics/swat_tactics/nodes/mission_manager_node.py](https://github.com/seng3340-oss/VANGUARD/blob/68be0869c1d4f4591cf52e65303d765e44ff2c15/src/amr/swat_tactics/swat_tactics/nodes/mission_manager_node.py)
- [src/amr/swat_tactics/swat_tactics/nodes/tactical_search_node.py](https://github.com/seng3340-oss/VANGUARD/blob/68be0869c1d4f4591cf52e65303d765e44ff2c15/src/amr/swat_tactics/swat_tactics/nodes/tactical_search_node.py)
- [src/amr/swat_tactics/swat_tactics/nodes/nav_starter_node.py](https://github.com/seng3340-oss/VANGUARD/blob/68be0869c1d4f4591cf52e65303d765e44ff2c15/src/amr/swat_tactics/swat_tactics/nodes/nav_starter_node.py)
- [src/amr/swat_tactics/launch/tactics.launch.py](https://github.com/seng3340-oss/VANGUARD/blob/68be0869c1d4f4591cf52e65303d765e44ff2c15/src/amr/swat_tactics/launch/tactics.launch.py)
- [src/amr/move/patrol.py](https://github.com/seng3340-oss/VANGUARD/blob/68be0869c1d4f4591cf52e65303d765e44ff2c15/src/amr/move/patrol.py)
- [src/amr/swat_gazebo/launch/gazebo.launch.py](https://github.com/seng3340-oss/VANGUARD/blob/68be0869c1d4f4591cf52e65303d765e44ff2c15/src/amr/swat_gazebo/launch/gazebo.launch.py)
- [src/amr/swat_sim/swat_sim/two_robots.py](https://github.com/seng3340-oss/VANGUARD/blob/68be0869c1d4f4591cf52e65303d765e44ff2c15/src/amr/swat_sim/swat_sim/two_robots.py)
- [src/vanguard_interface/vanguard_interface/amr_sub.py](https://github.com/seng3340-oss/VANGUARD/blob/68be0869c1d4f4591cf52e65303d765e44ff2c15/src/vanguard_interface/vanguard_interface/amr_sub.py)
- [src/vanguard_interface/vanguard_interface/cam_sub.py](https://github.com/seng3340-oss/VANGUARD/blob/68be0869c1d4f4591cf52e65303d765e44ff2c15/src/vanguard_interface/vanguard_interface/cam_sub.py)
- [src/amr/swat_interfaces/swat_interfaces/ros.py](https://github.com/seng3340-oss/VANGUARD/blob/68be0869c1d4f4591cf52e65303d765e44ff2c15/src/amr/swat_interfaces/swat_interfaces/ros.py)
- [src/amr/swat_interfaces/swat_interfaces/msg.py](https://github.com/seng3340-oss/VANGUARD/blob/68be0869c1d4f4591cf52e65303d765e44ff2c15/src/amr/swat_interfaces/swat_interfaces/msg.py)
- [src/vision/cctv/detecting/detecting/node.py](https://github.com/seng3340-oss/VANGUARD/blob/68be0869c1d4f4591cf52e65303d765e44ff2c15/src/vision/cctv/detecting/detecting/node.py)
- [src/vision/cctv/detecting/detecting/core.py](https://github.com/seng3340-oss/VANGUARD/blob/68be0869c1d4f4591cf52e65303d765e44ff2c15/src/vision/cctv/detecting/detecting/core.py)
- [src/app/backend/app/services/monitor.py](https://github.com/seng3340-oss/VANGUARD/blob/68be0869c1d4f4591cf52e65303d765e44ff2c15/src/app/backend/app/services/monitor.py)
- [src/app/backend/app/routers/monitor.py](https://github.com/seng3340-oss/VANGUARD/blob/68be0869c1d4f4591cf52e65303d765e44ff2c15/src/app/backend/app/routers/monitor.py)
- [src/app/backend/app/routers/events.py](https://github.com/seng3340-oss/VANGUARD/blob/68be0869c1d4f4591cf52e65303d765e44ff2c15/src/app/backend/app/routers/events.py)
- [src/app/backend/app/routers/robots.py](https://github.com/seng3340-oss/VANGUARD/blob/68be0869c1d4f4591cf52e65303d765e44ff2c15/src/app/backend/app/routers/robots.py)
- [src/app/backend/app/main.py](https://github.com/seng3340-oss/VANGUARD/blob/68be0869c1d4f4591cf52e65303d765e44ff2c15/src/app/backend/app/main.py)
- [src/amr/swat_tactics/swat_tactics/nodes/map_compare_node.py](https://github.com/seng3340-oss/VANGUARD/blob/68be0869c1d4f4591cf52e65303d765e44ff2c15/src/amr/swat_tactics/swat_tactics/nodes/map_compare_node.py)
- [src/amr/swat_tactics/swat_tactics/nodes/map_merger_node.py](https://github.com/seng3340-oss/VANGUARD/blob/68be0869c1d4f4591cf52e65303d765e44ff2c15/src/amr/swat_tactics/swat_tactics/nodes/map_merger_node.py)
- [src/amr/swat_tactics/swat_tactics/nodes/scan_filter_node.py](https://github.com/seng3340-oss/VANGUARD/blob/68be0869c1d4f4591cf52e65303d765e44ff2c15/src/amr/swat_tactics/swat_tactics/nodes/scan_filter_node.py)
