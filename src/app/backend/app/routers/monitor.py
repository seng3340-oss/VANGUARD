import asyncio
from time import monotonic
from uuid import UUID, uuid4

from fastapi import APIRouter, Depends, HTTPException, Request, WebSocket, WebSocketDisconnect
from fastapi.encoders import jsonable_encoder
from pydantic import BaseModel, Field
from pymongo.errors import PyMongoError

from app.routers.auth import current_session, require_user
from app.services.monitor import VIDEO_TIMEOUT
from app.services.situations import SituationConflict


router = APIRouter()
LOCAL_FRONTENDS = ("http://localhost:3000", "http://127.0.0.1:3000")


class SituationRequest(BaseModel):
    situation_id: int = Field(strict=True, ge=0, lt=1 << 53)


class EndSituationRequest(SituationRequest):
    # 종료 명령은 기존 JSON 요청·응답 토픽을 사용하므로 별도 상관 ID가 필요하다.
    request_id: UUID = Field(default_factory=uuid4)


class EndSituationResponse(BaseModel):
    request_id: UUID
    situation_id: int
    success: bool
    message: str


class ObservationStamp(BaseModel):
    sec: int
    nanosec: int = Field(ge=0, lt=1_000_000_000)


class FinalPosition(BaseModel):
    # 지도 좌표계와 측정 시각은 좌표를 해석하는 데 필수라서 함께 응답한다.
    frame_id: str
    stamp: ObservationStamp
    x: float
    y: float
    z: float


class StartSituationResponse(BaseModel):
    situation_id: int
    success: bool
    message: str
    position: FinalPosition | None


def control_monitor(request: Request, _user=Depends(require_user)):
    """관제 수집기가 실행 중일 때만 발생·종료 요청을 기존 ROS 클라이언트에 전달한다."""
    monitor = request.app.state.monitor
    if monitor is None or monitor.cctv_client is None:
        raise HTTPException(status_code=503, detail="ROS 실시간 관제가 실행 중이 아닙니다.")
    return monitor


@router.post("/api/monitor/cctv/start-situation", response_model=StartSituationResponse)
async def start_cctv_situation(body: SituationRequest, monitor=Depends(control_monitor)):
    """화면의 상황 ID를 CCTV에 전달하고 발행 정지가 확인된 마지막 좌표를 반환한다."""
    try:
        # 버튼 요청은 DB가 REPORT_PENDING을 확인한 후에만 CCTV로 보낸다.
        # 좌표까지 저장되면 모든 관제 화면에 성공을 알리고 같은 좌표를 HTTP로 반환한다.
        result = await monitor.situations.control(monitor.cctv_client, body.situation_id)
    except SituationConflict as error:
        raise HTTPException(status_code=409, detail=str(error)) from error
    except PyMongoError as error:
        raise HTTPException(status_code=503, detail="상황을 DB에 기록하지 못했습니다. 같은 상황 ID로 재시도하세요.") from error
    except ValueError as error:
        raise HTTPException(status_code=502, detail=str(error)) from error
    except ConnectionError as error:
        raise HTTPException(status_code=503, detail=str(error)) from error
    except TimeoutError as error:
        # 응답만 유실됐을 수도 있으므로 여기서 발행 중단을 단정하지 않는다.
        # 관제 화면에서 같은 ID를 보내면 CCTV가 처음 확정한 좌표를 다시 돌려준다.
        raise HTTPException(status_code=504, detail="발생 응답 지연. 같은 상황 ID로 다시 확인하세요.") from error
    monitor.confirm_situation(result)
    return result


@router.post("/api/monitor/cctv/end-situation", response_model=EndSituationResponse)
async def end_cctv_situation(body: EndSituationRequest, monitor=Depends(control_monitor)):
    """기존 종료 토픽과 중복 요청 처리 규칙은 상황 발생 전후 모두 사용할 수 있다."""
    # ROS 관제를 끈 환경에서도 FastAPI의 조회 경로를 시작할 수 있도록 요청 시 가져온다.
    from vanguard_interface.cctv_client import EndSituationPendingError

    try:
        result = await monitor.situations.control(
            monitor.cctv_client, body.situation_id, end_request=body.request_id,
        )
        if result["success"]:
            monitor.clear_situation(body.situation_id)
        return result
    except EndSituationPendingError as error:
        raise HTTPException(status_code=409, detail=str(error)) from error
    except SituationConflict as error:
        raise HTTPException(status_code=409, detail=str(error)) from error
    except PyMongoError as error:
        raise HTTPException(status_code=503, detail="상황을 DB에 기록하지 못했습니다. 같은 상황 ID로 재시도하세요.") from error
    except ValueError as error:
        raise HTTPException(status_code=502, detail=str(error)) from error
    except ConnectionError as error:
        raise HTTPException(status_code=503, detail=str(error)) from error
    except TimeoutError as error:
        # 재시도 시 같은 요청 ID를 보낼 수 있게 돌려준다. 실제 처리 여부는 CCTV 응답으로 확인한다.
        raise HTTPException(status_code=504, detail={
            "request_id": str(monitor.situations.end_id or body.request_id), "situation_id": body.situation_id,
            "message": "제한 시간 내 CCTV 종료 응답을 받지 못했습니다.",
        }) from error


@router.websocket("/api/monitor/live")
async def live_monitor(socket: WebSocket):
    if socket.headers.get("origin") not in socket.app.state.frontend_origins:
        await socket.close(code=1008)
        return
    if not await current_session(socket):
        await socket.close(code=1008)
        return
    await socket.accept()
    monitor = socket.app.state.monitor
    if monitor is None:
        await socket.send_json({"type": "unavailable"})
        await socket.close(code=1013)
        return

    next_auth_check = monotonic() + 5
    last_floor = None
    last_snapshot = None
    last_frames: dict[str, bytes] = {}
    disconnected = asyncio.create_task(socket.receive())
    try:
        while not disconnected.done():
            now = monotonic()
            if now >= next_auth_check:
                if not await current_session(socket):
                    await socket.close(code=1008)
                    return
                next_auth_check = now + 5
            floor = monitor.floor
            if floor is not last_floor:
                await socket.send_json({"type": "map", "map": floor})
                last_floor = floor
            snapshot = monitor.snapshot()
            if snapshot != last_snapshot:
                await socket.send_json({"type": "status", **jsonable_encoder(snapshot)})
                last_snapshot = snapshot
            for channel in monitor.video_ids:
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
