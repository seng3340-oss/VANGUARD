# VANGUARD 백엔드

`src/app/backend/.env`에 MongoDB 접속 주소와 인증 정보를 설정합니다.

```dotenv
MONGODB_URI=mongodb://127.0.0.1:27017
MONGODB_USERNAME=your_username
MONGODB_PASSWORD=your_password
```

FastAPI는 시작할 때 MongoDB에 `ping`을 보내고, 연결이 성공하면 요청 처리를 시작합니다. 설정이 없거나 연결에 실패하면 시작 오류가 발생합니다. 서버가 종료되면 MongoDB 클라이언트를 닫습니다.

저장소 루트에서 다음 명령으로 FastAPI 개발 서버를 실행합니다.

```bash
cd src/app/backend
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python -m uvicorn app.main:app --reload
```

- [헬스 체크](http://127.0.0.1:8000/health)는 `{"status":"ok"}`를 반환합니다.
- [API 문서](http://127.0.0.1:8000/docs)에서 엔드포인트를 확인하고 호출할 수 있습니다.
- [AMR 상태](http://127.0.0.1:8000/api/robots/status)는 `amr_states`에서 `robot2`, `robot8`의 상태를 읽습니다. URI에 DB 이름이 없으면 `vanguard`를 사용합니다.

로컬 프런트엔드(`http://localhost:3000`, `http://127.0.0.1:3000`)의 브라우저 GET 요청을 허용합니다.
AMR 상태 패널은 기본적으로 `http://127.0.0.1:8000`의 API를 호출합니다. 다른 API 주소를 사용하려면 프런트엔드의 `NEXT_PUBLIC_API_BASE_URL`을 지정합니다.
