"""ROS 2 이벤트와 CCTV 원본 프레임을 저장하고 조회한다."""

from base64 import b64decode
from binascii import Error
from typing import Annotated
from uuid import UUID

from fastapi import APIRouter, HTTPException, Query, Request, Response
from pydantic import AwareDatetime, BaseModel, ConfigDict, Field, JsonValue
from pymongo.errors import PyMongoError

from app.database.events import insert_events
from app.services.monitor_media import image_type

router = APIRouter(prefix="/api/events", tags=["Events"])


class RosEvent(BaseModel):
    """토픽에서 수신한 메시지 한 건과 수신 시각이다."""

    model_config = ConfigDict(extra="forbid")

    eventId: UUID
    topic: str = Field(min_length=2, max_length=256, pattern=r"^/")
    messageType: str = Field(min_length=1, max_length=256)
    receivedAt: AwareDatetime
    payload: dict[str, JsonValue]


class EventBatch(BaseModel):
    """ROS 노드가 한 번의 요청에 묶어서 보내는 이벤트 목록이다."""

    events: list[RosEvent] = Field(min_length=1, max_length=25)


@router.post("")
async def store_events(batch: EventBatch, request: Request) -> dict[str, int]:
    database = request.state.mongo_client.get_default_database(default="vanguard")

    # 전송을 재시도할 때도 이벤트 ID는 같다. 이미 저장된 문서를 다시 만들거나 덮어쓰지 않는다.
    documents = {}
    for event in batch.events:
        documents.setdefault(str(event.eventId), event.model_dump(exclude={"eventId"}))
    try:
        inserted = await insert_events(database.events, documents)
    except PyMongoError as error:
        # MongoDB 저장이 실패하면 ROS 노드가 같은 이벤트 ID로 다시 요청할 수 있게 한다.
        raise HTTPException(status_code=503, detail="이벤트 저장을 완료하지 못했습니다.") from error

    return {"received": len(batch.events), "inserted": inserted}


@router.get("")
async def list_events(
    request: Request,
    topic: Annotated[str | None, Query(max_length=256, pattern=r"^/")] = None,
    start: AwareDatetime | None = None,
    end: AwareDatetime | None = None,
    after: AwareDatetime | None = None,
    after_id: UUID | None = None,
    limit: Annotated[int, Query(ge=1, le=120)] = 60,
):
    if (after is None) != (after_id is None) or (start and end and start >= end):
        raise HTTPException(status_code=422, detail="Invalid event range or cursor.")
    query: dict = {"topic": topic} if topic else {}
    if start or end:
        query["receivedAt"] = {}
        if start:
            query["receivedAt"]["$gte"] = start
        if end:
            query["receivedAt"]["$lt"] = end
    if after is not None:
        query["$or"] = [
            {"receivedAt": {"$gt": after}},
            {"receivedAt": after, "_id": {"$gt": str(after_id)}},
        ]

    database = request.state.mongo_client.get_default_database(default="vanguard")
    try:
        cursor = await database.events.aggregate([
            {"$match": query},
            {"$sort": {"receivedAt": 1, "_id": 1}},
            {"$limit": limit + 1},
            {"$set": {"hasImage": {"$eq": [{"$type": "$payload.dataBase64"}, "string"]}}},
            {"$unset": "payload.dataBase64"},
        ])
        rows = await cursor.to_list(limit + 1)
    except PyMongoError as error:
        raise HTTPException(status_code=503, detail="Event history unavailable.") from error
    events = [
        {"eventId": row["_id"], **{key: value for key, value in row.items() if key != "_id"}}
        for row in rows[:limit]
    ]
    return {"events": events, "hasMore": len(rows) > limit}


@router.get("/{event_id}/image")
async def event_image(event_id: UUID, request: Request):
    database = request.state.mongo_client.get_default_database(default="vanguard")
    try:
        event = await database.events.find_one(
            {"_id": str(event_id), "messageType": "sensor_msgs/msg/CompressedImage"},
            {"payload.dataBase64": 1},
        )
    except PyMongoError as error:
        raise HTTPException(status_code=503, detail="Archived image unavailable.") from error
    encoded = event.get("payload", {}).get("dataBase64") if event else None
    if isinstance(encoded, str):
        try:
            image = b64decode(encoded, validate=True)
        except (Error, ValueError):
            pass
        else:
            media = image_type(image)
            if media:
                return Response(image, media_type=media, headers={"Cache-Control": "private, max-age=300"})
    raise HTTPException(status_code=404, detail="No image was stored for this event.")
