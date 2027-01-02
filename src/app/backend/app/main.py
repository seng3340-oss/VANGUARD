import os
from contextlib import asynccontextmanager

from fastapi import Depends, FastAPI
from fastapi.middleware.cors import CORSMiddleware

from app.database.mongo import connect_mongo
from app.routers.auth import require_user, router as auth_router
from app.routers.events import router as events_router
from app.routers.monitor import LOCAL_FRONTENDS, router as monitor_router
from app.routers.robots import router as robots_router
from app.services.monitor import run_monitor


FRONTEND_ORIGINS = tuple(dict.fromkeys((
    *LOCAL_FRONTENDS,
    *(origin.strip() for origin in os.getenv("VANGUARD_FRONTEND_ORIGINS", "").split(",") if origin.strip()),
)))


@asynccontextmanager
async def lifespan(_app: FastAPI):
    # FastAPI는 요청을 받기 전에 yield 앞부분을 실행한다. MongoDB 연결 확인이 끝나면
    # 공유 상태에 클라이언트를 넣어 각 요청에서 request.state.mongo_client로 꺼내 쓸 수 있게 한다.
    # 서버가 종료되어 이 컨텍스트를 벗어나면 connect_mongo에서도 클라이언트를 정리한다.
    async with connect_mongo() as client:
        await client.get_default_database(default="vanguard").user_sessions.create_index("expires_at", expireAfterSeconds=0)
        if os.getenv("VANGUARD_ROS_MONITOR") == "1":
            database = client.get_default_database(default="vanguard")
            async with run_monitor(database) as monitor:
                _app.state.monitor = monitor
                try:
                    yield {"mongo_client": client}
                finally:
                    _app.state.monitor = None
        else:
            yield {"mongo_client": client}


# Uvicorn의 app.main:app은 이 모듈에서 아래 FastAPI 객체를 불러온다.
app = FastAPI(title="VANGUARD API", lifespan=lifespan)
app.state.monitor = None
app.state.frontend_origins = FRONTEND_ORIGINS
# 라우터를 등록하면 그 안의 GET /api/robots/status가 이 애플리케이션에 연결된다.
app.include_router(auth_router)
app.include_router(robots_router, dependencies=[Depends(require_user)])
app.include_router(events_router, dependencies=[Depends(require_user)])
app.include_router(monitor_router)

# 관제 영상 조회와 제어 요청 모두 등록된 프런트엔드 주소만 허용한다.
app.add_middleware(
    CORSMiddleware,
    allow_origins=FRONTEND_ORIGINS,
    # 관제 조회는 GET, 상황 발생·종료 버튼은 JSON POST로 요청한다.
    allow_methods=["GET", "POST"],
    allow_headers=["Content-Type"],
)


# 요청마다 DB를 확인하는 비용 없이 FastAPI가 응답하는지 확인하는 헬스 체크다.
# 최초 DB 연결 여부는 위 lifespan의 ping에서 확인한다.
@app.get("/health", tags=["Health"])
async def health() -> dict[str, str]:
    return {"status": "ok"}
