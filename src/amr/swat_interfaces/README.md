# 관제와 AMR(swat_tactics) 통신 규격

모든 메시지는 `std_msgs/msg/String` 의 `data` 에 JSON 으로 담습니다. CCTV 의 `/cam/detect`, `/detecting/end_situation` 과 같은 방식입니다. **관제 PC 에서 우리 패키지를 빌드할 필요가 없습니다.** `ROS_DOMAIN_ID` 와 디스커버리 서버 설정은 로봇 쪽과 같아야 합니다.

## 1. 관제 → AMR (명령)

통신 설정: RELIABLE, 최신 10건, VOLATILE. 받는 곳은 전체에 하나(1호 로봇 노트북의 `mission_manager`)입니다.

| 요청 토픽 | 응답 토픽 | 하는 일 | 요청 JSON |
|---|---|---|---|
| `/swat/declare_emergency` | `/swat/declare_emergency/response` | 사건 선포. 두 대 출동 | `{"request_id": "UUID", "x": 2.46, "y": 0.23}` |
| `/swat/stop` | `/swat/stop/response` | 두 대 정지, **임무 끝** | `{"request_id": "UUID"}` |
| `/swat/start_patrol` | `/swat/start_patrol/response` | 순찰 시작 | `{"request_id": "UUID"}` |

- 순찰은 다음 판에서 빠질 예정입니다(순찰은 다른 파트가 맡음). 관제는 **사건 선포와 정지** 두 가지를 먼저 붙이면 됩니다.
- `x`, `y`: 목표(테러범의 마지막 목격 위치). **맵 좌표, m** 입니다. `/cam/detect` 의 `position.x`, `position.y` 와 같은 기준(SWAT_map)입니다.
- 응답은 모두 `{"request_id": "보낸 값 그대로", "success": true, "message": "두 대가 출동합니다."}` 입니다. `success` 가 `false` 면 `message` 에 이유가 있습니다.
- 응답이 없으면 **같은 `request_id`** 로 다시 보냅니다. 같은 번호는 한 번만 실행하고 처음 답을 다시 보냅니다.
- 선포는 두 로봇이 모두 준비됐고(`ready`) 대기 중이거나 순찰 중일 때만 됩니다.
- 정지는 일시 정지가 아닙니다. 다시 시작하려면 1호 노트북의 launch 를 다시 켭니다. 비상 정지 버튼을 대신하지 않습니다.

## 2. AMR → 관제 (상태)

통신 설정: RELIABLE, 최신 10건, VOLATILE. 관제는 BEST_EFFORT 로 받아도 됩니다.

### `/swat/mission_state` (초당 5번): 임무 전체

```json
{"header": {"stamp": {"sec": 1798681984, "nanosec": 248000000}, "frame_id": "site"},
 "state": "SWEEP", "mode": 2, "room": "A",
 "robots": ["robot8", "robot2"], "roles": ["먼저 진입", "교차 진입"], "rooms_done": [],
 "targets": [{"id": 2, "label": "box", "confirmed": true, "hits": 3, "confidence": 0.81,
              "x": 3.41, "y": 3.28, "map_x": 1.63, "map_y": -1.94}]}
```

| 칸 | 뜻 |
|---|---|
| `state` | `STANDBY` 대기, `PATROL` 순찰, `STACK` 큰 방 문 앞 대기, `CROSS_ENTRY` 교차 진입, `SWEEP` 큰 방 수색, `SMALL_STACK` 작은 방 문 앞 대기, `SMALL_ENTRY` 작은 방 진입, `JOIN` 합류, `VERIFY` 재확인, `REPORT` 끝(보고) |
| `mode` | 0 대기나 보고, 1 순찰, 2 큰 방, 3 작은 방 |
| `room`, `rooms_done` | 지금 방, 끝낸 방 (`A` 큰 방, `A1` 작은 방) |
| `robots`, `roles` | 로봇 이름과 역할. 순서가 서로 같음 |
| `targets[].label` | `terrorist`, `hostage`, `bomb`, `bag`, `box`, `unknown`(라이다로만 찾아 종류를 모름) |
| `targets[].confirmed` | 확인을 마쳤는지 (폭탄처럼 위험한 물건은 두 방향에서 봐야 `true`) |
| `targets[].map_x`, `map_y` | **관제 지도에는 이 값**을 씁니다. `x`, `y` 는 우리 내부 좌표입니다 |

### `/robot2/tactical_status`, `/robot8/tactical_status` (초당 5번): 로봇 한 대

```json
{"header": {"stamp": {"sec": 1798681984, "nanosec": 248000000}, "frame_id": "site"},
 "robot": "robot8", "task_id": 12, "state": 0, "ready": true,
 "x": 2.7, "y": 1.0, "yaw": -2.36, "goal_x": 2.7, "goal_y": 1.0, "goal_yaw": -2.36,
 "note": "이동 수색", "position_valid": true, "map_x": 2.44, "map_y": 0.21, "map_yaw": 0.81}
```

| 칸 | 뜻 |
|---|---|
| `ready` | 지도, 위치, Nav2 가 모두 준비됨. 두 대 모두 `true` 여야 선포할 수 있음 |
| `state` | 0 하는 중, 1 끝남, 2 못 함, 3 더 볼 곳 없음 |
| `note` | 지금 하는 일. 관제 화면의 작업 상태에 그대로 쓸 수 있음 |
| `position_valid` | `true` 일 때만 아래 맵 좌표를 씀 |
| `map_x`, `map_y`, `map_yaw` | **관제 지도에 찍는 로봇 위치**(m)와 방향(rad) |

2초 넘게 안 오면 관제 화면에서 연결 끊김으로 보는 것을 권합니다.

### ROS 표준 메시지로 나가는 것 (바뀌지 않음)

| 토픽 | 타입 | 내용 |
|---|---|---|
| `/robotN/map` | nav_msgs/OccupancyGrid | 맵. 구독도 TRANSIENT_LOCAL 이어야 받음 |
| `/robotN/amcl_pose` | geometry_msgs/PoseWithCovarianceStamped | 맵에서의 위치. 움직일 때만 나옴. 구독은 TRANSIENT_LOCAL |
| `/robotN/plan` | nav_msgs/Path | 이동 경로 (맵 좌표) |

`/swat/map` 은 우리 내부 좌표의 지도라 관제 지도로 쓰면 안 됩니다. `/robotN/odom` 은 맵 좌표가 아닙니다.

## 3. 로봇 카메라 탐지 → AMR

`/robotN/detections` 에 하나 찾을 때마다 보냅니다. `x`, `y` 는 맵 좌표입니다.

```json
{"header": {"stamp": {"sec": 0, "nanosec": 0}, "frame_id": "map"}, "label": "bag", "confidence": 0.9, "x": 3.31, "y": 0.9}
```

`label`: `terrorist`, `hostage`, `bomb`, `bag`, `box`

## 4. 우리 노드끼리만 쓰는 것 (관제는 쓰지 않음)

`/robotN/tactical_task`, `/swat/new_objects`. 형식은 `swat_interfaces/msg.py` 에 있습니다.

## 5. 확인해 보기

```bash
# 우리 패키지가 있는 PC
ros2 run swat_interfaces command declare_emergency 2.46 0.23
ros2 run swat_interfaces command stop

# 우리 패키지가 없는 PC (관제)
ros2 topic echo /swat/mission_state std_msgs/msg/String --full-length
ros2 topic pub --once -w 1 /swat/stop std_msgs/msg/String "{data: '{\"request_id\": \"6f1c1a52-4c3e-4d0f-9a57-2f0d0b7b7a01\"}'}"
```

`ros2 service call /swat/start_patrol`, `/swat/stop`(std_srvs/Trigger)도 전처럼 됩니다. 사건 선포는 전용 서비스가 없어졌으므로 위의 명령을 씁니다.

형식이 틀린 메시지(칸이 빠짐, 숫자 자리에 글자, NaN)는 로그에 알리고 버립니다. 모르는 칸은 무시하므로 칸을 더해도 됩니다.

## 6. 파이썬에서 보내기 (관제 노드 안)

```python
import json
from uuid import uuid4
from std_msgs.msg import String

self.declare = self.create_publisher(String, '/swat/declare_emergency', 10)
self.create_subscription(String, '/swat/declare_emergency/response', self.on_answer, 10)
self.create_subscription(String, '/swat/mission_state', lambda m: self.show(json.loads(m.data)), 10)

self.declare.publish(String(data=json.dumps({'request_id': str(uuid4()), 'x': 2.46, 'y': 0.23})))
```
