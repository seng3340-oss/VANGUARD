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
AMR 상태 패널은 기본적으로 `http://127.0.0.1:8000`의 API를 호출합니다. 다른 API 주소를 사용하려면 프런트엔드의 `NEXT_PUBLIC_API_BASE_URL`을 지정합니다.

## CCTV 상태 저장

CCTV 발행기와 같은 ROS 2 환경에서 저장 프로세스를 실행합니다. 현재 CCTV의 JSON 모드와 `vanguard_interface` 구독을 사용합니다. 저장 프로세스가 직접 토픽을 구독합니다.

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

## Task Manager → MongoDB

기본 저장 위치는 `vanguard.events`이다. 팀 Atlas 프로젝트에서 **Clusters → Connect → Drivers → Python**을 열어 클러스터 주소와 옵션을 확인한다. 백엔드는 계정과 비밀번호를 별도 환경 변수로 전달한다. 클러스터 주소를 넣을 때는 URI에서 사용자 정보 부분을 빼고 대상 DB를 `vanguard`로 지정한다. Atlas의 네트워크 접근 목록에는 FastAPI 서버가 접속할 주소가 필요하다. [Atlas 연결 안내](https://www.mongodb.com/docs/atlas/driver-connection/)

```dotenv
MONGODB_URI=mongodb+srv://<Atlas 클러스터 호스트>/vanguard?authSource=admin&retryWrites=true&w=majority
MONGODB_USERNAME=<팀 DB 계정>
MONGODB_PASSWORD=<팀 DB 계정 비밀번호>
```

로컬 시험 DB(`mongodb/team-mongod.yaml`)를 사용하는 경우 아래 형식을 쓴다. CA 파일은 **API가 실행되는 PC**에서 읽을 수 있어야 하며, `authSource`는 계정을 생성한 데이터베이스로 맞춘다.

```dotenv
MONGODB_URI=mongodb://127.0.0.1:27018/vanguard?authSource=admin&tls=true&tlsCAFile=/home/hv-10/rokey_ws/mongodb/.runtime/access/ca.crt
MONGODB_USERNAME=<events에 쓰기 가능한 계정>
MONGODB_PASSWORD=<해당 계정의 비밀번호>
```

도킹 launch가 실행한 `task_events` 노드는 `POST /api/events`에 기존 ROS 이벤트 형식으로 전송한다. API는 MongoDB의 필수 필드와 원본 ROS 메시지를 함께 저장한다. Task Manager의 문자열에는 장비 발생 시각이 없어 `occurredAt`과 `receivedAt`은 기록 노드의 수신 시각을 사용한다. `payload.cycleId`는 한 시험 전체의 ID이고, 문서의 `_id`는 재전송 시 중복 삽입을 막는 개별 이벤트 ID다.

MongoDB Compass에서 `events`를 열어 `{"kind":"task_status"}`로 시험 ID를 찾는다. 그다음 `{"payload.cycleId":"<시험 ID>"}`로 필터링하고 `receivedAt`을 오름차순 정렬하면 상태, 두 로봇에 보낸 명령, 로봇별 응답을 함께 볼 수 있다. 정상 사이클의 작업 ID가 붙는 이벤트는 상태 4건·명령 4건·결과 4건이다. 같은 시간대의 실행 로그와 센서 메시지는 별도 문서로 저장한다. 실패 응답과 `fault` 상태에는 `warning: true`가 기록된다.

### 실행 로그 조회

MongoDB Compass에서 `vanguard.events`를 열고 다음 필터를 사용한다.

| 확인하려는 내용 | 필터 |
|---|---|
| 모든 ROS 로그 | `{"kind":"ros_log"}` |
| 경고 이상의 ROS 로그 | `{"kind":"ros_log","warning":true}` |
| 특정 노드의 로그 | `{"kind":"ros_log","payload.name":"robot8.patrol"}` |
| 장비 시작·준비·도킹 센서·액션 메시지 | `{"kind":{"$in":["equipment_start","task_ready","dock_status","action_status","action_feedback"]}}` |

`occurredAt`은 ROS 로그에 유효한 발행 시각이 있으면 그 시각이고, `receivedAt`은 기록기 수신 시각이다. 로그의 원래 나노초 값은 `payload.stamp`에 남는다. 서로 다른 장비 시계나 시뮬레이션 시계를 쓰는 경우 작업 전후 조회에는 기록기의 `receivedAt` 범위를 사용한다. 작업 ID가 없는 로그와 센서 메시지에는 임의의 작업 ID를 붙이지 않는다.
