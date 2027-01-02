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
- [로봇 상태](http://127.0.0.1:8000/api/robots/status)는 실시간 관제에서는 토픽별 만료 시간을 적용한 상태를 보여줍니다. 조회 전용 서버에서는 `robots`, `robot_tasks`, `robot_positions`에서 마지막 작업과 수신 시각을 읽고 배터리와 영상 연결 상태에 `null`을 반환합니다.

로컬 프런트엔드(`http://localhost:3000`, `http://127.0.0.1:3000`)의 브라우저 GET 요청을 허용합니다.
관제 화면의 기본 API 주소는 `http://127.0.0.1:8000`입니다. 다른 주소를 사용하려면 프런트엔드에 `NEXT_PUBLIC_API_BASE_URL`을 지정합니다. 별도 호스트에서 브라우저를 열면 백엔드의 `VANGUARD_FRONTEND_ORIGINS`에 해당 프런트엔드 주소를 쉼표로 구분해 추가합니다.

## ROS 2 실시간 관제 및 저장

저장소 루트에서 ROS 2 Jazzy와 `vanguard_interface`를 불러옵니다. `VANGUARD_ROS_MONITOR=1`은 실시간 관제를 켭니다. FastAPI 관제 노드는 셸의 `ROS_DOMAIN_ID`와 관계없이 도메인 `8`을 사용합니다. CCTV와 AMR 발행기도 `ROS_DOMAIN_ID=8`로 실행하고 검색 범위를 맞춥니다.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to vanguard_interface detecting
source install/setup.bash

cd src/app/backend
python3 -m venv --system-site-packages .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
VANGUARD_ROS_MONITOR=1 python -m uvicorn app.main:app
```

프런트엔드는 `src/app/frontend`에서 `npm run dev`로 실행합니다. 관제 수집기는 장비당 한 프로세스만 실행하세요. 조회 전용 서버는 관제 세션을 생성하지 않습니다.

| 표시 데이터 | ROS 2 기본 토픽 | 저장 |
| --- | --- | --- |
| CCTV 영상 | `/cam{N}/rgb/compressed` | `cameras`와 `cctv_recordings`를 참조하여 원본 JPEG·PNG를 `cctv_frames.image`에 BSON Binary로 저장합니다. |
| CCTV 탐지 | `/cam/detect` (`std_msgs/msg/String`, JSON) | 상황 ID, 추적·가림·상실 건수, 마지막 수신 시각을 실시간 관제에 표시합니다. |
| AMR 배터리·이동 | 각 로봇의 `battery_state`, `odom` | 배터리, 이동 속도와 연결 상태를 실시간 화면에 표시합니다. |
| AMR 지도 위치 | 각 로봇의 `tactical_status`, `amcl_pose` | 작업 상태에서 `position_valid=true`인 좌표를 `robot_positions`에 기록합니다. 통합 지도는 `site`, 개별 지도는 `map` 좌표를 씁니다. |
| AMR 작업 상태 | `/robot2/tactical_status`, `/robot8/tactical_status` (`swat_interfaces/msg/TacticalStatus`) | `robots`에 장비를 등록하고 각 장비의 작업 번호가 바뀔 때마다 새 `robot_tasks` 구간을 엽니다. |
| 지도 | `/swat/map` (`nav_msgs/msg/OccupancyGrid`) | 수신한 격자와 같은 프레임의 로봇 위치를 표시합니다. |

- 로봇별 작업 상태를 처음 받은 뒤에는 해당 토픽을 2초 동안 받지 못하면 화면에 수신 중단으로 표시합니다. 영상과 배터리의 수신 상태는 별도로 확인합니다.
- 위치 토픽을 바꾸려면 `VANGUARD_ROBOT2_POSE_TOPIC`, `VANGUARD_ROBOT8_POSE_TOPIC`을 지정합니다. 지도는 `VANGUARD_MAP_TOPIC`으로 바꿀 수 있습니다. 지도가 휘발성 QoS로 발행되는 경우 `VANGUARD_MAP_TRANSIENT_LOCAL=0`을 지정합니다.
- 실행 전 `export VANGUARD_CCTV_COUNT=3`으로 CCTV 영상 대수를 설정합니다. 기본 2대, 범위 0~254대입니다. 재시작하면 `/cam1/rgb/compressed`부터 설정 대수까지 구독하고 첫 프레임이 오기 전에도 채널을 표시합니다. 각 채널에 별도 압축 영상 발행기가 필요합니다. 탐지, 상황 발생, 상황 종료는 카메라 번호와 별개인 공통 경로를 사용합니다.
- WebSocket `status.videoIds`가 영상 패킷 첫 바이트의 0부터 시작하는 순서를 지정합니다. 예를 들어 3대일 때 `["cctv1","cctv2","cctv3","robot2","robot8"]`입니다. 관제 백엔드와 프런트엔드를 함께 갱신하세요.
- 합친 지도는 `site` 프레임입니다. 개별 지도 사용 시 `VANGUARD_MAP_TOPIC=/map`을 지정합니다.
- CCTV 탐지 토픽은 `RELIABLE`, `VOLATILE`, `KEEP_LAST(1)`로 구독합니다. 탐지 배열을 받다가 2초 동안 갱신이 없으면 `탐지 갱신 중단`, CCTV에서 빈 `tracks` 배열을 받으면 `활성 탐지 없음`으로 표시합니다. 탐지 요약은 실시간 상태에만 보관합니다.

### 관제 기록과 이력 조회

- 관제 프로세스가 시작할 때 `data`에 세션을 만들고 종료할 때 열린 녹화와 작업, 세션을 함께 닫습니다. 같은 카메라에서 3초 이상 영상이 끊기면 재연결부터 새 녹화 ID를 사용합니다. 컬렉션별 필드와 인덱스는 [MongoDB 설계안](MONGODB_DESIGN.md)에 있습니다.
- 영상과 좌표에는 각각 독립적인 버퍼가 있습니다. 카메라 전체에서 영상 10장, 로봇 전체에서 유효 좌표 10건이 모이면 해당 버퍼를 비웁니다. 첫 건부터 500ms가 지나거나 관제가 종료되면 1~9건도 저장합니다. MongoDB 응답을 기다리는 동안에도 최신 화면은 갱신됩니다.
- DB에 다시 연결할 때 기존 문서 ID를 재사용합니다. 영상은 장당 8MiB, 대기 이미지 합계 64MiB로 제한합니다. 각 버퍼는 저장 중인 묶음을 포함해 최대 2,048건까지 유지합니다. WebSocket의 `status.archive`에서 재시도와 누락 누계, `frames`와 `positions`의 미저장 건수를 확인합니다. 강제 종료 시 메모리에 있는 데이터는 유실될 수 있습니다.
- `GET /api/events/sessions`로 최근 세션의 `dataId`를 확인한 뒤 `GET /api/events?data_id=세션ID`로 영상과 좌표를 수신 순서대로 조회합니다. `topic`에 `/cam1/rgb/compressed`, `/robot2/tactical_status` 등을 지정할 수 있습니다. `start`와 `end`는 시간대가 있는 ISO 8601 형식으로 전달합니다.
- 다음 페이지에는 직전 페이지 마지막 건의 `receivedAt`과 `eventId`를 각각 `after`, `after_id`에 넣습니다. 프레임 목록에서 `hasImage=true`인 건의 원본은 `GET /api/events/{event_id}/image`로 내려받습니다. 배터리·영상 연결 상태·오도메트리·전체 임무·탐지 요약은 실시간 관제용으로만 유지합니다.
- API 서버는 연결 문자열에 명시한 DB를 사용합니다. 이름을 생략하면 `vanguard`로 연결합니다. [관제 기록 설계](MONGODB_DESIGN.md)의 8개 컬렉션과 검증 규칙, 인덱스가 있는 DB에서 실행하세요.

### CCTV 상황 발생과 종료

실시간 관제(`VANGUARD_ROS_MONITOR=1`)와 CCTV(`interface=json`)를 ROS 도메인 8에서 실행합니다. 관제 화면 오른쪽 **CCTV 탐지** 패널에서 활성 상황 한 건을 수신하면 **상황 발생**을 누릅니다. 화면이 해당 상황 ID를 요청에 자동으로 넣고, 좌표가 확정되면 같은 자리에서 **상황 종료**를 누를 수 있습니다.

| 관제 API | ROS 2 경로 | 확인 결과 |
|---|---|---|
| `/api/monitor/live` (WebSocket) | `/cam/detect` | 탐지 건수·상황 ID와 관제 서버가 확정한 위치 |
| `POST /api/monitor/cctv/start-situation` | `/detecting/start_situation` 서비스 | 마지막 발행 좌표와 원본 관측 시각 |
| `POST /api/monitor/cctv/end-situation` | 기존 JSON 요청·응답 토픽 | 상황 ID 및 성공 여부 |

발생 요청은 `{"situation_id":17}` 형식입니다. 성공 시 `position`에 `frame_id`, `stamp.sec`, `stamp.nanosec`, `x`, `y`, `z`가 들어갑니다. CCTV는 다음 종료 요청까지 해당 상황의 탐지 발행만 중지하고 영상은 계속 보냅니다. 활성 상황 불일치나 좌표 무효는 `success=false`, `position=null`로 반환합니다. 시간 초과 시 같은 ID로 다시 확인하세요. 버튼은 성공 시 **상황 종료**로 바뀝니다.

탐지 ID를 처음 수신하면 `situations`에 한 건을 생성합니다. 발생 버튼을 누르면 CCTV가 확정한 좌표와 시각을 저장한 뒤 WebSocket의 `cctvDetection.reported`에 표시합니다. 종료 응답이 성공하면 같은 문서의 상태를 `ENDED`로 변경하고 확정 위치를 보존합니다. [상황 이력 설계](SITUATION_DESIGN.md)에서 상태 전환과 실패 시 재시도 방법을 확인할 수 있습니다.

- 새 DB에서 기존 7개 컬렉션을 준비한 다음 백엔드 디렉터리에서 `.venv/bin/python -m app.database.situations`를 실행합니다. 같은 검증 규칙으로 다시 실행해도 저장된 문서를 보존합니다.
- 현재 탐지 발행기는 `cctv1`입니다. 발행기가 다른 카메라라면 `VANGUARD_DETECTION_CAMERA_ID`에 해당 ID를 지정합니다. 카메라를 식별할 수 없으면 빈 문자열로 설정합니다.
- `GET /api/events/situations?data_id=세션ID`로 해당 세션에서 수신한 상황의 상태와 좌표를 최신 탐지 순서로 조회합니다. 기본 100건이며 `limit`으로 최대 500건까지 지정할 수 있습니다.

`POST /api/monitor/cctv/end-situation`에 관제 화면에서 확인한 `situation_id`를 JSON으로 보냅니다. 예시 본문은 `{"situation_id": 17}`입니다. 호출자가 `request_id`를 UUID로 지정할 수 있으며, 생략하면 FastAPI가 생성합니다.

| ROS 토픽 | 방향 | `std_msgs/msg/String`의 JSON 필드 |
| --- | --- | --- |
| `/detecting/end_situation` | FastAPI → CCTV | `request_id`, `situation_id` |
| `/detecting/end_situation/response` | CCTV → FastAPI | `request_id`, `situation_id`, `success`, `message` |

종료 요청은 HTTP `200` 응답 본문의 `success`로 CCTV의 처리 결과를 확인합니다. CCTV 토픽이 연결되지 않았으면 `503`, 연결 후 3초 내에 해당 요청의 응답을 받지 못했으면 `504`를 반환합니다. `504` 응답의 `request_id`와 `situation_id`를 그대로 사용해 같은 요청을 다시 확인할 수 있습니다. 관제의 탐지 상태는 CCTV가 `/cam/detect`로 보내는 빈 `tracks` 배열에서 갱신됩니다. 영상은 기존 영상 토픽에서 계속 수신합니다.

## CCTV 단독 녹화 실행

관제 서버를 켜지 않고 CCTV 영상만 별도 세션에 녹화할 때 사용합니다. 같은 카메라를 관제 서버와 동시에 구독하면 영상이 두 세션에 중복 저장됩니다. 발행기와 같은 ROS 2 환경에서 실행합니다.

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

저장 프로세스는 FastAPI와 같은 `.env`와 영상 버퍼를 사용합니다. `VANGUARD_CCTV_COUNT`로 구독 대수를 설정합니다. 녹화 구간별 시작과 종료 시각은 `cctv_recordings`에, 압축 원본은 `cctv_frames`에 저장합니다.
