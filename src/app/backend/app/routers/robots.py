from fastapi import APIRouter, HTTPException, Request
from pymongo.errors import PyMongoError

from app.schemas.robot_status import RobotStatus


# 접두사와 아래 경로를 합쳐 GET /api/robots/status를 만든다.
# tags는 Swagger UI에서 이 엔드포인트를 Robots 그룹에 표시한다.
router = APIRouter(prefix="/api/robots", tags=["Robots"])


@router.get("/status", response_model=list[RobotStatus])
async def get_robot_status(request: Request):
    # 애플리케이션 시작 시 만든 클라이언트를 재사용한다.
    # 연결 URI에 DB 이름이 있으면 그 이름을 사용하고, 없으면 vanguard에서 읽는다.
    database = request.state.mongo_client.get_default_database(default="vanguard")
    try:
        # 관제 화면에 표시되는 두 로봇의 현재 상태 문서를 amr_states에서 조회한다.
        # find의 첫 인자는 문서 필터이고, 두 번째 인자는 응답에 필요한 필드만 읽는 투영이다.
        # MongoDB는 이 필드 목록에 _id를 기본으로 포함하며, 응답 모델은 이를 robot으로 변환한다.
        # 문서가 없으면 목록에서 빠지고, 저장된 필드가 비어 있으면 응답에 null로 전달된다.
        return await database.amr_states.find(
            {"_id": {"$in": ["robot2", "robot8"]}},
            {"task": 1, "batteryPct": 1, "updatedAt": 1, "videoConnected": 1},
        ).to_list()
    except PyMongoError as error:
        # 조회 오류는 서비스 일시 불가를 뜻하는 HTTP 503으로 전달한다.
        # 브라우저에는 짧은 메시지만 보내고 원래 예외는 서버에서 원인을 추적할 수 있도록 연결한다.
        raise HTTPException(status_code=503, detail="Robot status unavailable") from error
