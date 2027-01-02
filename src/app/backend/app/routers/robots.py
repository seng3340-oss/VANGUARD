from time import monotonic

from fastapi import APIRouter, HTTPException, Request
from pymongo.errors import PyMongoError

from app.schemas.robot_status import RobotStatus
from app.services.monitor import AMR_IDS


# 접두사와 아래 경로를 합쳐 GET /api/robots/status를 만든다.
# tags는 Swagger UI에서 이 엔드포인트를 Robots 그룹에 표시한다.
router = APIRouter(prefix="/api/robots", tags=["Robots"])


@router.get("/status", response_model=list[RobotStatus])
async def get_robot_status(request: Request):
    # 장비 등록 문서에는 이름과 모델만 허용된다. 최신 배터리와 연결 여부는
    # WebSocket과 같은 캐시를 읽어 토픽별 만료 시간이 두 API에서 일치하게 한다.
    monitor = request.app.state.monitor
    if monitor is not None:
        now = monotonic()
        # 응답 모델이 _id를 robot으로 변환하고 실시간 화면에만 필요한 내부 필드는 제외한다.
        return [{"_id": robot, **monitor.robot_status(robot, now)} for robot in AMR_IDS]

    # 조회 전용으로 실행한 서버에서는 가장 최근에 관측한 작업과 시각까지만 복원한다.
    # 과거 작업을 현재 배터리나 영상 연결 상태로 해석하지 않도록 실시간 필드는 null로 둔다.
    database = request.state.mongo_client.get_default_database(default="vanguard")
    try:
        rows = await database.robots.find({"_id": {"$in": list(AMR_IDS)}}).to_list()
        for robot in rows:
            task = await database.robot_tasks.find_one(
                {"robotId": robot["_id"]}, sort=[("startedAt", -1), ("_id", -1)]
            )
            if task:
                position = await database.robot_positions.find_one(
                    {"taskId": task["_id"]}, {"receivedAt": 1}, sort=[("receivedAt", -1)]
                )
                robot["task"] = task["taskName"]
                robot["updatedAt"] = position["receivedAt"] if position else task["startedAt"]
        return rows
    except PyMongoError as error:
        raise HTTPException(status_code=503, detail="Robot status unavailable") from error
