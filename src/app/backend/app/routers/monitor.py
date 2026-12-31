import asyncio
from time import monotonic

from fastapi import APIRouter, WebSocket, WebSocketDisconnect
from fastapi.encoders import jsonable_encoder

from app.services.monitor import VIDEO_IDS, VIDEO_TIMEOUT


router = APIRouter()
LOCAL_FRONTENDS = ("http://localhost:3000", "http://127.0.0.1:3000")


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
