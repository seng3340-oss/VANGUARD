"""세션별 녹화 영상과 로봇 이동 경로를 관제 화면의 공통 이력 형식으로 제공한다."""

import os
from datetime import datetime
from typing import Annotated
from uuid import UUID

from fastapi import APIRouter, HTTPException, Query, Request, Response
from pydantic import AwareDatetime
from pymongo.errors import PyMongoError

from app.services.monitor_media import image_type

router = APIRouter(prefix="/api/events", tags=["Events"])


@router.get("/sessions")
async def list_sessions(request: Request, limit: Annotated[int, Query(ge=1, le=120)] = 60):
    """관제 시작 시각이 최근인 세션부터 반환한다. 종료 시각이 null인 세션도 조회된다."""
    database = request.state.mongo_client.get_default_database(default="vanguard")
    try:
        sessions = await database.data.find({}).sort("startedAt", -1).limit(limit).to_list()
    except PyMongoError as error:
        raise HTTPException(status_code=503, detail="Session history unavailable.") from error
    return [{"dataId": row["_id"], "startedAt": row["startedAt"], "endedAt": row["endedAt"]} for row in sessions]


@router.get("/situations")
async def list_situations(
    request: Request,
    data_id: Annotated[str, Query(min_length=1, max_length=128)],
    limit: Annotated[int, Query(ge=1, le=500)] = 100,
):
    """세션에서 감지한 상황을 최근 순으로 조회한다. ROS 수집기를 꺼도 이력을 읽을 수 있다."""
    # ROS의 상황 번호는 다른 세션에서 재사용될 수 있다. 화면에서 선택한 세션 ID를
    # 조건에 포함하고, 세션의 탐지 시각 인덱스를 역순으로 읽어 최근 상황을 먼저 보여준다.
    database = request.state.mongo_client.get_default_database(default="vanguard")
    try:
        cursor = database.situations.find({"dataId": data_id}).sort("detectedAt", -1)
        rows = await cursor.limit(limit).to_list()
    except PyMongoError as error:
        raise HTTPException(status_code=503, detail="상황 이력을 조회할 수 없습니다.") from error
    # _id는 MongoDB 문서의 UUID다. CCTV 제어에 쓰는 rosSituationId와 혼동하지 않도록
    # 외부 응답에서는 다른 이력 API처럼 참조 필드에 ID의 대상 이름을 붙인다.
    for row in rows:
        row["situationId"] = row.pop("_id")
    return rows


async def history(
    database, topic: str | None, data_id: str | None, query: dict, limit: int,
    *, lower: datetime | None = None, end: datetime | None = None,
) -> list[dict]:
    """두 종류의 이력을 기존 저장 이력 화면에서 사용하는 공통 응답으로 변환한다."""
    # 부모 문서에만 장비와 세션이 있으므로 먼저 필요한 녹화·작업 ID를 찾는다.
    # 한 세션 안에서 같은 장비가 여러 번 재연결되거나 작업을 바꿀 수 있다.
    parent = {"dataId": data_id} if data_id else {}
    # 열린 구간은 endedAt이 null이다. 같은 밀리초에 작업이 여러 번 바뀔 경우를 고려해
    # 부모 종료 시각이 커서와 같은 구간까지 조회하고, 마지막 경계는 자식 문서에서 판단한다.
    if lower:
        parent["$or"] = [{"endedAt": None}, {"endedAt": {"$gte": lower}}]
    if end:
        parent["startedAt"] = {"$lt": end}

    # 카메라 이름·장소는 바뀔 수 있어 녹화 문서에는 장비 ID만 유지한다.
    # 이력 응답에서는 등록된 토픽으로 복원하여 카메라 번호가 두 자리여도 정확히 찾는다.
    topics = {row["_id"]: row["topic"] for row in await database.cameras.find(
        {"topic": topic} if topic else {}, {"topic": 1},
    ).to_list()}
    rows = []
    if topics:
        recordings = await database.cctv_recordings.find(
            {**parent, "cameraId": {"$in": list(topics)}}
        ).to_list()
        by_id = {r["_id"]: r for r in recordings}
        if recordings:
            # 원본은 단일 프레임 API에서만 읽는다. 조회 목록에는 서버가 계산한 바이트 수만 포함한다.
            # 큰 영상을 정렬 단계까지 들고 가면 동시 조회 시 메모리 사용량이 빠르게 커진다.
            cursor = await database.cctv_frames.aggregate([
                {"$match": {**query, "recordingId": {"$in": list(by_id)}}},
                {"$project": {"recordingId": 1, "receivedAt": 1, "capturedAt": 1, "sequence": 1,
                              "format": 1, "sizeBytes": {"$binarySize": "$image"}}},
                {"$sort": {"receivedAt": 1, "_id": 1}},
                {"$limit": limit},
            ])
            for frame in await cursor.to_list(limit):
                recording = by_id[frame["recordingId"]]
                camera = recording["cameraId"]
                rows.append({
                    "eventId": frame.pop("_id"), "receivedAt": frame.pop("receivedAt"),
                    "topic": topics[camera], "messageType": "sensor_msgs/msg/CompressedImage",
                    "hasImage": True, "dataId": recording["dataId"],
                    "payload": {"cameraId": camera, **frame},
                })

    # 백엔드가 ROS를 구독할 때 사용하는 타입 이름을 표시한다. 저장된 이력은 필드 일부만
    # 추린 데이터이므로 원본 ROS 메시지나 전체 직렬화 바이트를 내보내지 않는다.
    status_type = "swat_interfaces/msg/TacticalStatus"
    if os.getenv("VANGUARD_AMR_INTERFACE", "ros2").lower() == "json":
        status_type = "std_msgs/msg/String"

    # 작업 상태 토픽만 경로 이력에 연결한다. 등록되지 않은 토픽은 빈 목록을 반환한다.
    robots = {f"/{r['_id']}/tactical_status": r["_id"] for r in await database.robots.find({}, {"_id": 1}).to_list()}
    if not topic or topic in robots:
        tasks = await database.robot_tasks.find(
            {**parent, "robotId": {"$in": [robots[topic]] if topic else list(robots.values())}}
        ).to_list()
        by_id = {t["_id"]: t for t in tasks}
        if tasks:
            positions = database.robot_positions.find({**query, "taskId": {"$in": list(by_id)}})
            for point in await positions.sort([("receivedAt", 1), ("_id", 1)]).limit(limit).to_list():
                task = by_id[point["taskId"]]
                robot = task["robotId"]
                rows.append({
                    "eventId": point.pop("_id"), "receivedAt": point.pop("receivedAt"),
                    "topic": f"/{robot}/tactical_status", "messageType": status_type,
                    "hasImage": False, "dataId": task["dataId"],
                    "payload": {"robot": robot, "task_id": task["rosTaskId"], "note": task["taskName"],
                                "position_valid": True, **point},
                })

    # 두 컬렉션에서 각각 한 페이지씩만 가져와 합친다. 밀리초가 같은 문서는 UUID로
    # 순서를 확정해야 다음 페이지에서 같은 문서가 반복되거나 빠지지 않는다.
    return sorted(rows, key=lambda row: (row["receivedAt"], row["eventId"]))


@router.get("")
async def list_events(
    request: Request,
    topic: Annotated[str | None, Query(max_length=256, pattern=r"^/")] = None,
    start: AwareDatetime | None = None,
    end: AwareDatetime | None = None,
    after: AwareDatetime | None = None,
    after_id: UUID | None = None,
    limit: Annotated[int, Query(ge=1, le=120)] = 60,
    data_id: Annotated[str | None, Query(min_length=1, max_length=128)] = None,
):
    """영상과 이동 경로를 한 번에 조회하거나 data_id, 토픽, 수신 기간으로 범위를 제한한다.

    시각은 시간대를 포함한 ISO 8601 문자열로 받는다. 다음 페이지를 요청할 때는
    이전 응답의 마지막 receivedAt과 eventId를 after, after_id로 함께 전달한다.
    """
    if (after is None) != (after_id is None) or (start and end and start >= end):
        raise HTTPException(status_code=422, detail="Invalid event range or cursor.")
    query: dict = {}
    if start or end:
        query["receivedAt"] = {}
        if start:
            query["receivedAt"]["$gte"] = start
        if end:
            query["receivedAt"]["$lt"] = end
    # 페이지 커서는 BSON Date의 1ms보다 촘촘하게 들어온 기록을 구별하기 위해 _id까지 비교한다.
    if after is not None:
        query["$or"] = [
            {"receivedAt": {"$gt": after}},
            {"receivedAt": after, "_id": {"$gt": str(after_id)}},
        ]

    database = request.state.mongo_client.get_default_database(default="vanguard")
    try:
        # 페이지의 마지막 행을 기준으로 두 종류의 이력을 함께 이어 읽는다.
        # 각 종류에서 최대 limit+1건만 읽으면 전체 다음 페이지 유무를 판단할 수 있다.
        rows = await history(database, topic, data_id, query, limit + 1, lower=after or start, end=end)
    except PyMongoError as error:
        raise HTTPException(status_code=503, detail="Event history unavailable.") from error
    return {"events": rows[:limit], "hasMore": len(rows) > limit}


@router.get("/{event_id}/image")
async def event_image(event_id: UUID, request: Request):
    database = request.state.mongo_client.get_default_database(default="vanguard")
    try:
        # 프레임 문서의 _id가 이력 화면의 eventId다. BSON Binary에는 수신한 압축
        # 바이트가 그대로 들어 있어 디코딩이나 재압축 없이 HTTP 응답으로 보낼 수 있다.
        event = await database.cctv_frames.find_one({"_id": str(event_id)}, {"image": 1})
    except PyMongoError as error:
        raise HTTPException(status_code=503, detail="Archived image unavailable.") from error
    image = event.get("image") if event else None
    if isinstance(image, bytes):
        media = image_type(image)
        if media:
            return Response(image, media_type=media, headers={"Cache-Control": "private, max-age=300"})
    raise HTTPException(status_code=404, detail="No image was stored for this event.")
