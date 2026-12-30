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
