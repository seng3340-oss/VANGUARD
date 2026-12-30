"""ROS 2에서 전달한 이벤트를 MongoDB에 저장한다."""

from uuid import UUID

from fastapi import APIRouter, HTTPException, Request
from pydantic import AwareDatetime, BaseModel, ConfigDict, Field, JsonValue
from pymongo import UpdateOne
from pymongo.errors import PyMongoError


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
        result = await database.events.bulk_write(
            [
                UpdateOne({"_id": event_id}, {"$setOnInsert": document}, upsert=True)
                for event_id, document in documents.items()
            ],
            ordered=False,
        )
    except PyMongoError as error:
        # MongoDB 저장이 실패하면 ROS 노드가 같은 이벤트 ID로 다시 요청할 수 있게 한다.
        raise HTTPException(status_code=503, detail="이벤트 저장을 완료하지 못했습니다.") from error

    return {"received": len(batch.events), "inserted": result.upserted_count}
