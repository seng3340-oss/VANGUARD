# 관제 UI에서 도킹 작업 확인하기

Git의 Next.js 관제 대시보드 상단에서 **AMR 도킹 작업**을 펼치면 최근 작업의 단계, robot2·robot8의 마지막 명령 또는 결과, 작업 ID와 수신 시각(KST)을 볼 수 있다. 기록은 최신순이며 한 작업에 최대 100건을 표시한다. 화면은 2초 간격으로 자동 갱신한다. 서버 연결이 끊기면 마지막으로 받은 기록과 갱신 중단 표시가 함께 남는다.

## 실행

1. [백엔드 설정](backend/README.md#task-manager--mongodb)에 따라 FastAPI용 계정을 준비한다. 기록 저장에는 `vanguard.events` 쓰기 권한이, 화면 조회에는 같은 컬렉션의 읽기 권한이 필요하다.
2. 저장소 루트에서 백엔드의 Python 가상환경을 활성화한 뒤 아래 명령으로 통합 API를 실행한다. 이 진입점에는 기존 이벤트 수신·로봇 상태 API와 도킹 작업 조회 API가 함께 들어 있다.

   ```bash
   cd src/app/backend
   python -m pip install -r requirements.txt
   python -m uvicorn app.task_monitor:app --host 127.0.0.1 --port 8000
   ```

3. 새 터미널에서 저장소 루트를 기준으로 UI를 실행한다.

   ```bash
   cd src/app/frontend
   npm ci
   npm run dev
   ```

   이 노트북에서 설치된 의존성과 Codex에 포함된 Node.js를 사용할 때는 프런트엔드 디렉터리에서 아래 명령으로 실행한다. `PATH`를 지정하면 Turbopack의 CSS 작업 프로세스도 같은 `node`를 찾을 수 있다.

   ```bash
   PATH="/usr/lib/chatgpt/resources:$PATH" VANGUARD_API_URL=http://127.0.0.1:8000 \
     /usr/lib/chatgpt/resources/node node_modules/next/dist/bin/next dev --hostname 127.0.0.1 --port 3000
   ```

4. [관제 화면](http://localhost:3000)을 열고 **AMR 도킹 작업**을 펼친다. [도킹 launch의 이벤트 기록기](../vanguard_interface/README.md#task-manager-이벤트-저장)가 같은 백엔드에 기록을 보내면 다음 조회에 반영된다. 기존 기록이 있으면 로봇을 가동하지 않아도 볼 수 있다.

## 연결 확인

- FastAPI의 `GET /api/tasks/latest`가 최근 작업 ID와 상태·명령·결과 목록을 반환한다. 작업 기록이 없는 DB의 정상 응답은 `{"cycleId":null,"events":[]}`이다.
- 브라우저는 Next.js의 같은 경로로 요청한다. Next.js 서버가 FastAPI로 전달하므로 DB 계정은 백엔드에만 설정한다. API가 다른 PC에 있으면 UI 서버의 `VANGUARD_API_URL`에 해당 FastAPI 주소를 지정한다. 기본값은 `NEXT_PUBLIC_API_BASE_URL` 또는 `http://127.0.0.1:8000`이다.
- 표의 시각은 기록 노드가 ROS 메시지를 받은 시각이다. 표시된 단계는 마지막으로 저장된 작업 상태다. 관제 화면을 열거나 기록을 펼치는 동작은 로봇 명령을 발행하지 않는다.
