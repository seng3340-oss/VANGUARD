"""ROS 2에서 전달한 이벤트를 MongoDB에 저장한다."""

from datetime import UTC, datetime, timedelta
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


def event_document(event: RosEvent) -> dict:
    """Preserve the ROS envelope and supply the team's events collection fields."""
    doc = event.model_dump(exclude={"eventId"})
    parts = event.topic.strip("/").split("/")
    robot = next((p for p in parts if p in ("robot2", "robot8")), None)
    camera = next((p for p in parts if p in ("cam1", "cam2", "cam", "detecting")), None)
    source_type, source_id = "control", "ros"
    if robot:
        source_type, source_id = "amr", robot
    elif camera:
        source_type, source_id = "cctv", camera

    kind, message, warning = "ros_message", event.topic, False
    occurred_at = event.receivedAt
    channel = parts[-1]
    if event.messageType == "rcl_interfaces/msg/Log":
        payload = doc["payload"]
        logger = payload.get("name")
        source_id = logger if isinstance(logger, str) and logger else "ros"
        names = source_id.replace("/", ".").split(".")
        source_type = "amr" if any(n in ("robot2", "robot8") for n in names) else "control"
        if "detecting_node" in names:
            source_type = "cctv"
        level = payload.get("level")
        kind = "ros_log"
        payload["levelName"] = {10: "DEBUG", 20: "INFO", 30: "WARN", 40: "ERROR", 50: "FATAL"}.get(
            level if isinstance(level, int) else -1, "UNKNOWN")
        warning = isinstance(level, int) and level >= 30
        raw = payload.get("msg")
        message = raw if isinstance(raw, str) and raw else "(빈 ROS 로그)"
        stamp = payload.get("stamp")
        if isinstance(stamp, dict):
            sec, ns = stamp.get("sec"), stamp.get("nanosec")
            if (isinstance(sec, int) and -(2**31) <= sec < 2**31 and
                    isinstance(ns, int) and 0 <= ns < 10**9 and (sec or ns)):
                occurred_at = datetime.fromtimestamp(sec, UTC) + timedelta(microseconds=ns // 1000)
    elif parts[-2:] == ["equipment_test", "start"]:
        kind = "equipment_start"
    elif parts[-2:] == ["task", "ready"]:
        kind = "task_ready"
    elif channel == "dock_status":
        kind = "dock_status"
    elif len(parts) >= 3 and parts[-3] in ("dock", "undock") and parts[-2] == "_action":
        kind = f"action_{channel}"
    elif len(parts) >= 2 and parts[-2] == "task" and channel in ("status", "command", "result"):
        kind = f"task_{channel}"
        if channel != "result":
            source_type, source_id = "control", "task_manager"
        raw = doc["payload"].get("data")
        if isinstance(raw, str):
            fields = raw.split(maxsplit=2)
            if len(fields) >= 2:
                cycle, state = fields[:2]
                payload = doc["payload"]
                payload["cycleId"] = cycle
                payload["state" if channel == "status" else "action"] = state
                if robot:
                    payload["robot"] = robot
                if len(fields) == 3:
                    payload["result" if channel == "result" else "detail"] = fields[2]
                warning = state == "fault" or payload.get("result") == "failed"
                message = raw

    doc.update(sourceType=source_type, sourceId=source_id, kind=kind, warning=warning,
               message=message, occurredAt=occurred_at)
    return doc


class EventBatch(BaseModel):
    """ROS 노드가 한 번의 요청에 묶어서 보내는 이벤트 목록이다."""

    events: list[RosEvent] = Field(min_length=1, max_length=25)


@router.post("")
async def store_events(batch: EventBatch, request: Request) -> dict[str, int]:
    database = request.state.mongo_client.get_default_database(default="vanguard")

    # 전송을 재시도할 때도 이벤트 ID는 같다. 이미 저장된 문서를 다시 만들거나 덮어쓰지 않는다.
    documents = {}
    for event in batch.events:
        documents.setdefault(str(event.eventId), event_document(event))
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
