# VANGUARD 백엔드

`src/app/backend/.env`에 MongoDB 접속 주소와 인증 정보를 설정합니다.

```dotenv
MONGODB_URI=mongodb://127.0.0.1:27017
MONGODB_USERNAME=your_username
MONGODB_PASSWORD=your_password
```

FastAPI는 시작할 때 MongoDB에 `ping`을 보내고, 연결이 성공하면 요청 처리를 시작합니다. 설정이 없거나 연결에 실패하면 시작 오류가 발생합니다. 서버가 종료되면 MongoDB 클라이언트를 닫습니다.

`uv`가 설치된 환경에서 저장소 루트를 기준으로 다음 명령을 실행합니다. `uv`는 백엔드 의존성을 준비하고 `pyproject.toml`에 등록된 FastAPI 앱을 시작합니다.

```bash
cd src/app/backend
uv run fastapi dev
```

- [헬스 체크](http://127.0.0.1:8000/health)는 `{"status":"ok"}`를 반환합니다.
- [API 문서](http://127.0.0.1:8000/docs)에서 엔드포인트를 확인하고 호출할 수 있습니다.
- [AMR 상태](http://127.0.0.1:8000/api/robots/status)는 `amr_states`에서 `robot2`, `robot8`의 상태를 읽습니다. URI에 DB 이름이 없으면 `vanguard`를 사용합니다.

로컬 프런트엔드(`http://localhost:3000`, `http://127.0.0.1:3000`)의 브라우저 GET 요청을 허용합니다.
관제 화면의 기본 API 주소는 `http://127.0.0.1:8000`입니다. 다른 주소를 사용하려면 프런트엔드에 `NEXT_PUBLIC_API_BASE_URL`을 지정합니다. 별도 호스트에서 브라우저를 열면 백엔드의 `VANGUARD_FRONTEND_ORIGINS`에 해당 프런트엔드 주소를 쉼표로 구분해 추가합니다.

## ROS 2 실시간 관제 및 저장

저장소 루트에서 ROS 2 Jazzy와 `vanguard_interface`를 불러옵니다. `VANGUARD_ROS_MONITOR=1`은 실시간 관제를 켭니다. FastAPI 관제 노드는 셸의 `ROS_DOMAIN_ID`와 관계없이 도메인 `8`을 사용합니다. CCTV와 AMR 발행기도 `ROS_DOMAIN_ID=8`로 실행하고 검색 범위를 맞춥니다.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to vanguard_interface
source install/setup.bash

cd src/app/backend
python3 -m venv --system-site-packages .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
VANGUARD_ROS_MONITOR=1 python -m uvicorn app.main:app
```

프런트엔드는 `src/app/frontend`에서 `npm run dev`로 실행합니다. 실시간 영상과 AMR 상태는 FastAPI 관제 노드가 구독해 화면에 전달하고 MongoDB에 기록합니다.

| 표시 데이터 | ROS 2 기본 토픽 | 저장 |
| --- | --- | --- |
| CCTV 영상 | `/cam{N}/rgb/compressed` (N은 1부터 설정 대수까지) | 수신한 JPEG·PNG 프레임 원본을 `events.payload.dataBase64`에 저장하고 수신 상태를 `cctv_states`에 갱신합니다. |
| CCTV 탐지 | `/cam/detect` (`std_msgs/msg/String`, JSON) | 상황 ID, 추적·가림·상실 건수, 마지막 수신 시각을 실시간 관제에 표시합니다. |
| AMR 배터리·이동 | `/robot2/battery_state`, `/robot8/battery_state`, 각 로봇의 `odom` | 원본 메시지를 `events`에 저장하고 최신 배터리·영상 연결 상태·수신 시각을 `amr_states`에 갱신합니다. AMR 영상은 실시간 미리보기에 표시합니다. |
| AMR 지도 위치 | 각 로봇의 `tactical_status`, `amcl_pose` | `position_valid=true`일 때 `site` 지도에는 `x, y, yaw`, `map` 지도에는 `map_x, map_y, map_yaw`를 사용합니다. |
| AMR 작업 상태 | `/robot2/tactical_status`, `/robot8/tactical_status`, `/swat/mission_state` | 검증된 관제 상태를 `events`에 보관합니다. 로봇별 준비 여부와 작업 설명을 실시간으로 표시하고 `amr_states.task`를 갱신합니다. |
| 지도 | `/swat/map` (`nav_msgs/msg/OccupancyGrid`) | 수신한 격자와 같은 프레임의 로봇 위치를 표시합니다. |

- 로봇별 작업 상태를 처음 받은 뒤에는 해당 토픽을 2초 동안 받지 못하면 화면에 수신 중단으로 표시합니다. 영상과 배터리의 수신 상태는 별도로 확인합니다.
- 위치 토픽을 바꾸려면 `VANGUARD_ROBOT2_POSE_TOPIC`, `VANGUARD_ROBOT8_POSE_TOPIC`을 지정합니다. 지도는 `VANGUARD_MAP_TOPIC`으로 바꿀 수 있습니다. 지도가 휘발성 QoS로 발행되는 경우 `VANGUARD_MAP_TRANSIENT_LOCAL=0`을 지정합니다.
- 실행 전 `export VANGUARD_CCTV_COUNT=3`으로 CCTV 영상 대수를 설정합니다. 기본 2대, 범위 0~254대입니다. 재시작하면 `/cam1/rgb/compressed`부터 설정 대수까지 구독하고 첫 프레임이 오기 전에도 채널을 표시합니다. 각 채널에 별도 압축 영상 발행기가 필요합니다. 탐지와 상황 종료는 기존 공통 경로를 사용합니다.
- WebSocket `status.videoIds`가 영상 패킷 첫 바이트의 0부터 시작하는 순서를 지정합니다. 예를 들어 3대일 때 `["cctv1","cctv2","cctv3","robot2","robot8"]`입니다. 관제 백엔드와 프런트엔드를 함께 갱신하세요.
- 합친 지도는 `site` 프레임입니다. 개별 지도 사용 시 `VANGUARD_MAP_TOPIC=/map`을 지정합니다.
- CCTV 탐지 토픽은 `RELIABLE`, `VOLATILE`, `KEEP_LAST(1)`로 구독합니다. 탐지 배열을 받다가 2초 동안 갱신이 없으면 `탐지 갱신 중단`, CCTV에서 빈 `tracks` 배열을 받으면 `활성 탐지 없음`으로 표시합니다. 탐지 요약은 실시간 상태에만 보관합니다.
- 관제의 **저장 이력**에서 기간과 ROS 토픽을 골라 원본 메시지를 확인하거나, CCTV 프레임을 해당 페이지 안에서 재생합니다. 조회 API는 `GET /api/events`, 프레임 API는 `GET /api/events/{event_id}/image`입니다.
- 영상과 AMR 상태는 MongoDB 기록을 기다리지 않고 화면에 표시합니다. DB 장애 시 같은 이벤트 ID로 재시도합니다. 메모리 대기열 한도나 개별 프레임 크기 한도(8 MiB)를 넘으면 관제 화면의 누락 건수가 올라갑니다. 백엔드가 종료되기 전에 쓰지 못한 메모리 대기 이벤트는 유실될 수 있습니다.
- 기존 `events`, `amr_states`, `cctv_states`와 문서 필드를 사용합니다. DB 계정에는 해당 컬렉션 조회 및 쓰기 권한이 필요합니다. CCTV 원본 프레임은 들어온 수신 빈도로 저장되므로 실제 장비 시험 중 DB 용량을 확인합니다.

### CCTV 상황 종료 요청

FastAPI 실행 환경에 `VANGUARD_ROS_MONITOR=1`과 `VANGUARD_CCTV_CONTROL_TOKEN`을 설정합니다. 관제 API는 토큰을 `Authorization: Bearer …` 헤더로 받습니다. ROS 도메인 `8`의 CCTV가 `interface=json`으로 실행 중이어야 합니다.

`POST /api/monitor/cctv/end-situation`에 관제 화면에서 확인한 `situation_id`를 JSON으로 보냅니다. 예시 본문은 `{"situation_id": 17}`입니다. 호출자가 `request_id`를 UUID로 지정할 수 있으며, 생략하면 FastAPI가 생성합니다.

| ROS 토픽 | 방향 | `std_msgs/msg/String`의 JSON 필드 |
| --- | --- | --- |
| `/detecting/end_situation` | FastAPI → CCTV | `request_id`, `situation_id` |
| `/detecting/end_situation/response` | CCTV → FastAPI | `request_id`, `situation_id`, `success`, `message` |

HTTP `200` 응답 본문의 `success`로 CCTV의 처리 결과를 확인합니다. CCTV 토픽이 연결되지 않았으면 `503`, 연결 후 3초 내에 해당 요청의 응답을 받지 못했으면 `504`를 반환합니다. `504` 응답의 `request_id`와 `situation_id`를 그대로 사용해 같은 요청을 다시 확인할 수 있습니다. 관제의 탐지 상태는 CCTV가 `/cam/detect`로 보내는 빈 `tracks` 배열에서 갱신됩니다. 영상은 기존 영상 토픽에서 계속 수신합니다.

## CCTV 상태 저장 전용 실행

실시간 관제 모드 없이 CCTV 영상 연결 상태만 기록할 때 사용합니다. CCTV 발행기와 같은 ROS 2 환경에서 저장 프로세스를 실행합니다.

```bash
# 저장소 루트에서 실행합니다.
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to vanguard_interface
source install/setup.bash

# 현재 CCTV 통합 노드의 로컬 테스트 설정입니다.
export ROS_DOMAIN_ID=99
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST

cd src/app/backend
python3 -m venv --system-site-packages .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python -m app.services.cctv_sync
```

저장 프로세스는 FastAPI와 같은 `.env`를 사용합니다. MongoDB URI에 DB 이름이 없으면 `vanguard.cctv_states`에 기록합니다. DB 계정에는 이 컬렉션을 갱신할 권한이 필요합니다.

- `VANGUARD_CCTV_COUNT`로 설정한 각 토픽의 최신 영상 수신 시각을 `lastVideoReceivedAt`에 기록합니다. 첫 프레임 수신 이후 3초 동안 영상이 없으면 `videoConnected`를 `false`로 기록합니다.
- 최신 상태는 약 1초마다 반영합니다. 영상 본문은 MongoDB에 저장하지 않습니다.
