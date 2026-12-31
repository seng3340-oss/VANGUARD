"""관제 화면에서 기존 이벤트 저장소의 최근 도킹 작업을 읽는다."""

from datetime import datetime
from typing import Literal

from fastapi import HTTPException, Request, Response
from pydantic import BaseModel
from pymongo.errors import PyMongoError

from app.main import app


class TaskEvent(BaseModel):
    id: str
    time: datetime
    kind: Literal["task_status", "task_command", "task_result"]
    robot: str | None
    state: str | None
    action: str | None
    result: str | None
    detail: str | None
    warning: bool


class TaskCycle(BaseModel):
    cycleId: str | None
    events: list[TaskEvent]


@app.get("/api/tasks/latest", tags=["Task Manager"])
async def latest_task(request: Request, response: Response) -> TaskCycle:
    response.headers["Cache-Control"] = "no-store"
    collection = request.state.mongo_client.get_default_database(default="vanguard").events
    kinds = {"$in": ["task_status", "task_command", "task_result"]}
    order = [("occurredAt", -1), ("_id", -1)]
    try:
        latest = await collection.find_one(
            {"kind": kinds, "payload.cycleId": {"$type": "string", "$ne": ""}},
            {"payload.cycleId": 1}, sort=order,
        )
        if latest is None:
            return TaskCycle(cycleId=None, events=[])
        cycle = latest["payload"]["cycleId"]
        documents = await collection.find(
            {"kind": kinds, "payload.cycleId": cycle},
            {"occurredAt": 1, "kind": 1, "warning": 1, "payload": 1},
        ).sort(order).limit(100).to_list()
    except PyMongoError as error:
        raise HTTPException(503, "도킹 기록을 조회할 수 없습니다.") from error

    events = []
    for doc in documents:
        payload = doc["payload"]
        events.append(TaskEvent(
            id=str(doc["_id"]), time=doc["occurredAt"], kind=doc["kind"],
            robot=payload.get("robot"), state=payload.get("state"), action=payload.get("action"),
            result=payload.get("result"), detail=payload.get("detail"), warning=doc["warning"],
        ))
    return TaskCycle(cycleId=cycle, events=events)
