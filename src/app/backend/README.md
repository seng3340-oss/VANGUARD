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

저장소 루트에서 ROS 2 Jazzy와 `vanguard_interface`를 불러옵니다. 카메라와 로봇 발행기와 동일한 ROS 도메인 및 검색 범위를 사용합니다.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select vanguard_interface
source install/setup.bash

cd src/app/backend
python3 -m venv --system-site-packages .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
VANGUARD_ROS_MONITOR=1 python -m uvicorn app.main:app
```

프런트엔드는 `src/app/frontend`에서 `npm run dev`로 실행합니다. 실시간 관제 연결은 백엔드 단일 프로세스에서 제공됩니다. 이 모드에서는 별도 CCTV 상태 저장 프로세스와 `ros2 run vanguard_interface events`를 중복 실행하지 않습니다.

| 표시 데이터 | ROS 2 기본 토픽 | 저장 |
| --- | --- | --- |
| CCTV 01·02 영상 | `/cam1/rgb/compressed`, `/cam2/rgb/compressed` | 수신한 JPEG·PNG 프레임 원본을 `events.payload.dataBase64`에 저장하고 수신 상태를 `cctv_states`에 갱신합니다. |
| AMR 배터리·이동 | `/robot2/battery_state`, `/robot8/battery_state`, 각 로봇의 `odom` | 원본 메시지를 `events`에 저장하고 최신 배터리·영상 연결 상태·수신 시각을 `amr_states`에 갱신합니다. AMR 영상은 실시간 미리보기에 표시합니다. |
| AMR 지도 위치 | 각 로봇의 `amcl_pose` | 원본 위치를 `events`에 기록합니다. 지도와 위치의 좌표계가 같을 때 위치와 방향을 표시합니다. 지도 좌표계의 오도메트리 위치가 수신되면 그 위치를 사용합니다. |
| AMR 임무 상태 | `VANGUARD_ROBOT2_TASK_TOPIC`, `VANGUARD_ROBOT8_TASK_TOPIC`에 설정한 `std_msgs/msg/String` | 원본을 `events`에 보관하고 최신 임무 값을 `amr_states.task`에 갱신합니다. |
| 지도·CCTV 탐지 알림 | `/map` (`nav_msgs/msg/OccupancyGrid`), `/cam/detect` | 탐지는 `events` 및 `cctv_states`에 보관합니다. 지도는 수신한 격자를 표시합니다. |

- 위치 토픽을 바꾸려면 `VANGUARD_ROBOT2_POSE_TOPIC`, `VANGUARD_ROBOT8_POSE_TOPIC`을 지정합니다. 지도는 `VANGUARD_MAP_TOPIC`으로 바꿀 수 있습니다. 지도가 휘발성 QoS로 발행되는 경우 `VANGUARD_MAP_TRANSIENT_LOCAL=0`을 지정합니다.
- CCTV 02의 실제 화면에는 `/cam2/rgb/compressed` 발행기가 필요합니다. 저장소의 기존 CCTV 탐지 패키지는 `cam1`을 발행합니다. 두 채널은 각 ROS 토픽에서 독립적으로 수신합니다.
- 관제의 **저장 이력**에서 기간과 ROS 토픽을 골라 원본 메시지를 확인하거나, CCTV 프레임을 해당 페이지 안에서 재생합니다. 조회 API는 `GET /api/events`, 프레임 API는 `GET /api/events/{event_id}/image`입니다.
- 영상과 AMR 상태는 MongoDB 기록을 기다리지 않고 화면에 표시합니다. DB 장애 시 같은 이벤트 ID로 재시도합니다. 메모리 대기열 한도나 개별 프레임 크기 한도(8 MiB)를 넘으면 관제 화면의 누락 건수가 올라갑니다. 백엔드가 종료되기 전에 쓰지 못한 메모리 대기 이벤트는 유실될 수 있습니다.
- 기존 `events`, `amr_states`, `cctv_states`와 문서 필드를 사용합니다. DB 계정에는 해당 컬렉션 조회 및 쓰기 권한이 필요합니다. CCTV 원본 프레임은 들어온 수신 빈도로 저장되므로 실제 장비 시험 중 DB 용량을 확인합니다.

## CCTV 상태 저장 전용 실행

실시간 관제 모드 없이 CCTV 상태만 기록할 때 사용합니다. CCTV 발행기와 같은 ROS 2 환경에서 저장 프로세스를 실행합니다. 현재 CCTV의 JSON 모드와 `vanguard_interface` 구독을 사용합니다.

```bash
# 저장소 루트에서 실행합니다.
source /opt/ros/jazzy/setup.bash
colcon build --packages-select vanguard_interface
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

- `/cam1/rgb/compressed`와 `/cam2/rgb/compressed`의 최신 영상 수신 시각을 `lastVideoReceivedAt`에 기록합니다. 첫 프레임 수신 이후 3초 동안 영상이 없으면 `videoConnected`를 `false`로 기록합니다.
- 현재 단일 `cam1` 발행기의 `/cam/detect` JSON은 검증 후 `cam1.lastDetection`에 저장합니다. 빈 `tracks`가 도착하면 그 스냅샷으로 갱신합니다.
- 최신 상태는 약 1초마다 반영합니다. 영상 본문은 MongoDB에 저장하지 않습니다.
