"""관제에서 저장한 ROS 2 이벤트와 CCTV 원본 프레임을 조회한다."""

from base64 import b64decode
from binascii import Error
from typing import Annotated
from uuid import UUID

from fastapi import APIRouter, HTTPException, Query, Request, Response
from pydantic import AwareDatetime
from pymongo.errors import PyMongoError

from app.services.monitor_media import image_type

router = APIRouter(prefix="/api/events", tags=["Events"])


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
