from contextlib import asynccontextmanager

from fastapi import FastAPI
from fastapi.middleware.cors import CORSMiddleware

from app.database.mongo import connect_mongo
from app.routers.events import router as events_router
from app.routers.robots import router as robots_router


@asynccontextmanager
async def lifespan(_app: FastAPI):
    # FastAPI는 요청을 받기 전에 yield 앞부분을 실행한다. MongoDB 연결 확인이 끝나면
    # 공유 상태에 클라이언트를 넣어 각 요청에서 request.state.mongo_client로 꺼내 쓸 수 있게 한다.
    # 서버가 종료되어 이 컨텍스트를 벗어나면 connect_mongo에서도 클라이언트를 정리한다.
    async with connect_mongo() as client:
        yield {"mongo_client": client}


# Uvicorn의 app.main:app은 이 모듈에서 아래 FastAPI 객체를 불러온다.
app = FastAPI(title="VANGUARD API", lifespan=lifespan)
# 라우터를 등록하면 그 안의 GET /api/robots/status가 이 애플리케이션에 연결된다.
app.include_router(robots_router)
app.include_router(events_router)

# 브라우저에서 포트 3000으로 띄운 Next.js가 포트 8000의 API를 읽을 수 있도록
# 등록된 로컬 프런트엔드 주소의 교차 출처 GET 요청을 허용한다.
app.add_middleware(
    CORSMiddleware,
    allow_origins=["http://localhost:3000", "http://127.0.0.1:3000"],
    allow_methods=["GET"],
)


# 요청마다 DB를 확인하는 비용 없이 FastAPI가 응답하는지 확인하는 헬스 체크다.
# 최초 DB 연결 여부는 위 lifespan의 ping에서 확인한다.
@app.get("/health", tags=["Health"])
async def health() -> dict[str, str]:
    return {"status": "ok"}
