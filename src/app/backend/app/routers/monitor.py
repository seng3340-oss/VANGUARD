import asyncio
import os
from hmac import compare_digest
from time import monotonic
from typing import Annotated
from uuid import UUID, uuid4

from fastapi import APIRouter, Depends, HTTPException, Request, WebSocket, WebSocketDisconnect
from fastapi.encoders import jsonable_encoder
from fastapi.security import HTTPAuthorizationCredentials, HTTPBearer
from pydantic import BaseModel, Field

from app.services.monitor import VIDEO_IDS, VIDEO_TIMEOUT


router = APIRouter()
LOCAL_FRONTENDS = ("http://localhost:3000", "http://127.0.0.1:3000")
control_credentials = HTTPBearer(auto_error=False)


class EndSituationRequest(BaseModel):
    situation_id: int = Field(strict=True, ge=0, lt=1 << 53)
    request_id: UUID = Field(default_factory=uuid4)


class EndSituationResponse(BaseModel):
    request_id: UUID
    situation_id: int
    success: bool
    message: str


@router.post("/api/monitor/cctv/end-situation", response_model=EndSituationResponse)
async def end_cctv_situation(
    body: EndSituationRequest,
    request: Request,
    credentials: Annotated[HTTPAuthorizationCredentials | None, Depends(control_credentials)],
):
    """입력한 상황을 CCTV에 종료 요청하고, CCTV가 확인한 결과를 반환한다."""
    token = os.getenv("VANGUARD_CCTV_CONTROL_TOKEN")
    if not token:
        raise HTTPException(status_code=503, detail="CCTV 종료 요청용 토큰이 설정되지 않았습니다.")
    if credentials is None or not compare_digest(credentials.credentials.encode(), token.encode()):
        raise HTTPException(status_code=401, detail="CCTV 종료 요청 인증에 실패했습니다.",
                            headers={"WWW-Authenticate": "Bearer"})

    monitor = request.app.state.monitor
    if monitor is None or monitor.cctv_client is None:
        raise HTTPException(status_code=503, detail="ROS 실시간 관제가 실행 중이 아닙니다.")

    # ROS 관제를 끈 환경에서도 FastAPI의 조회 경로를 시작할 수 있도록 요청 시 가져온다.
    from vanguard_interface.cctv_client import EndSituationPendingError

    try:
        return await monitor.cctv_client.end_situation(body.situation_id, request_id=body.request_id)
    except EndSituationPendingError as error:
        raise HTTPException(status_code=409, detail=str(error)) from error
    except ConnectionError as error:
        raise HTTPException(status_code=503, detail=str(error)) from error
    except TimeoutError as error:
        # 재시도 시 같은 요청 ID를 보낼 수 있게 돌려준다. 실제 처리 여부는 CCTV 응답으로 확인한다.
        raise HTTPException(status_code=504, detail={
            "request_id": str(body.request_id), "situation_id": body.situation_id,
            "message": "제한 시간 내 CCTV 종료 응답을 받지 못했습니다.",
        }) from error


@router.websocket("/api/monitor/live")
async def live_monitor(socket: WebSocket):
    if socket.headers.get("origin") not in socket.app.state.frontend_origins:
        await socket.close(code=1008)
        return
    await socket.accept()
    monitor = socket.app.state.monitor
    if monitor is None:
        await socket.send_json({"type": "unavailable"})
        await socket.close(code=1013)
        return

    last_floor = None
    last_snapshot = None
    last_frames: dict[str, bytes] = {}
    disconnected = asyncio.create_task(socket.receive())
    try:
        while not disconnected.done():
            now = monotonic()
            floor = monitor.floor
            if floor is not last_floor:
                await socket.send_json({"type": "map", "map": floor})
                last_floor = floor
            snapshot = monitor.snapshot()
            if snapshot != last_snapshot:
                await socket.send_json({"type": "status", **jsonable_encoder(snapshot)})
                last_snapshot = snapshot
            for channel in VIDEO_IDS:
                # 화면이 느려도 중간 프레임을 쌓지 않고 채널별 최신 프레임만 보낸다.
                frame = monitor.frames.get(channel)
                if frame is None or now - frame[1] >= VIDEO_TIMEOUT or frame[2] is last_frames.get(channel):
                    continue
                await socket.send_bytes(frame[2])
                last_frames[channel] = frame[2]
            await asyncio.sleep(0.05)
    except WebSocketDisconnect:
        pass
    finally:
        disconnected.cancel()
        await asyncio.gather(disconnected, return_exceptions=True)
