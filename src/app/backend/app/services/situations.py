"""CCTV 탐지 수신과 관제 버튼 처리 결과를 MongoDB의 같은 상황 문서에 기록한다."""

import asyncio
import logging
from contextlib import asynccontextmanager
from datetime import UTC, datetime
from math import isfinite
from uuid import UUID, uuid4

from bson import Int64
from pymongo import DESCENDING, ReturnDocument
from pymongo.errors import PyMongoError

LOGGER = logging.getLogger(__name__)
PENDING = ("REPORT_PENDING", "END_PENDING")
RECOVERABLE = (*PENDING, "CONFIRMED")


class SituationConflict(Exception):
    """화면이 오래됐거나 다른 관제 요청이 이미 해당 상황을 처리하고 있다."""


def final_position(response: dict) -> dict:
    """카메라가 실제로 발행을 중지하고 확인한 서비스 응답만 DB 좌표로 변환한다."""
    # /cam/detect의 빈 좌표와 실제 지도 원점은 값만 보면 구별할 수 없다.
    # 실패 응답은 이 함수에 들어오지 않는다. 성공했더라도 필드 유효성을 다시 확인한다.
    position = response.get("position")
    if not isinstance(position, dict):
        raise ValueError("최종 위치가 누락됐습니다.")
    frame = position.get("frame_id")
    stamp = position.get("stamp")
    coordinates = [position.get(axis) for axis in ("x", "y", "z")]
    if not isinstance(frame, str) or not frame.strip() or not isinstance(stamp, dict):
        raise ValueError("최종 위치의 좌표계 또는 시각이 없습니다.")
    sec, ns = stamp.get("sec"), stamp.get("nanosec")
    if (type(sec) is not int or not -(1 << 31) <= sec < (1 << 31)
            or type(ns) is not int or not 0 <= ns < 1_000_000_000):
        raise ValueError("CCTV 최종 관측 시각이 올바르지 않습니다.")
    if not all(type(v) in (int, float) and isfinite(v) for v in coordinates):
        raise ValueError("CCTV 최종 위치가 유한한 좌표가 아닙니다.")
    x, y, z = coordinates
    return {
        "frameId": frame, "stamp": {"sec": sec, "nanosec": ns},
        "x": float(x), "y": float(y), "z": float(z),
    }


def confirmed_response(row: dict) -> dict:
    """재시도·재시작 시 장비의 현재 위치를 다시 측정하지 않고 최초 확정 위치를 반환한다."""
    point = row["finalPosition"]
    return {
        "success": True, "situation_id": int(row["rosSituationId"]), "message": "이미 확정된 상황입니다.",
        "position": {
            "frame_id": point["frameId"], "stamp": point["stamp"],
            "x": point["x"], "y": point["y"], "z": point["z"],
        },
    }


class SituationHistory:
    """같은 관제 노드가 받은 탐지와 두 제어 요청의 순서를 관리한다."""

    def __init__(self, archive, camera: str | None):
        self.archive = archive
        self.camera = camera
        self.collection = archive.db.situations
        # 한 발행기가 한 상황을 주기적으로 보내는 현재 통신 규약에 맞춰 각 상황의 최초
        # 시각과 최신 수신 시각만 유지한다. 좌표는 ROS 서비스의 성공 응답에서만 꺼낸다.
        self.active: dict[int, dict] = {}
        self.dirty: dict[int, dict] = {}
        self.changed = asyncio.Event()
        self.writing = asyncio.Lock()
        self.commands = asyncio.Lock()
        self.end_id: UUID | None = None
        # 빈 탐지 배열은 종료 응답보다 먼저 도착할 수 있다. 응답이 유실돼도 화면에서
        # 바로 같은 ID로 재시도할 수 있도록 처리 중인 종료의 대상 번호를 기억한다.
        self.ending: int | None = None
        self.recovered: dict | None = None
        self.stopping = False
        # ROS에서 응답은 받았지만 MongoDB 응답만 끊긴 경우, 이미 확보한 좌표를 잃거나
        # CCTV로 다시 명령하지 않도록 같은 문서의 미완료 갱신을 우선 전송한다.
        self.uncommitted: dict[str, tuple[dict, dict]] = {}

    def observe(self, ids: set[int], now: datetime) -> None:
        """ROS 수신 콜백에서 네트워크 응답을 기다리지 않고 변경 사항만 표시한다."""
        # 같은 화면에 두 카메라가 보이더라도 frame_id=map으로는 발행기를 구분할 수 없다.
        # 통합 탐지 노드에 설정된 카메라와 그 수신 시점에 열린 녹화만 참조한다.
        recording = self.archive.recordings.get(self.camera)
        # 재시작 후에도 CCTV가 여전히 같은 탐지를 발행한다면 기존 미확정 요청을
        # 새 세션의 독립된 문서로 복제하지 않는다. 최초 세션이 종료됐어도 이력은 이어진다.
        if ids and self.ending not in ids:
            self.ending = None
        if self.recovered and ids and self.recovered["rosSituationId"] not in ids:
            self.recovered = None
        self.active = {sid: self.active[sid] for sid in ids if sid in self.active}
        for sid in ids:
            if self.recovered and self.recovered["rosSituationId"] == sid:
                self.active[sid] = self.recovered
                continue
            if sid not in self.active:
                observation = {
                    "_id": str(uuid4()), "dataId": self.archive.data_id, "cameraId": self.camera,
                    "rosSituationId": Int64(sid), "detectedAt": now,
                }
                self.active[sid] = observation
            latest = {**self.active[sid], "lastDetectionReceivedAt": now,
                      "recordingId": recording.id if recording else None}
            self.active[sid] = self.dirty[sid] = latest
        if self.dirty:
            self.changed.set()

    async def save_detections(self) -> None:
        """초당 여러 번 수신한 같은 ID는 한 문서에서 최초·최종 수신 시각만 갱신한다."""
        async with self.writing:
            for sid, observation in list(self.dirty.items()):
                # 같은 세션에서 별도 노드가 재사용한 번호도 장비 ID로 구별한다. 유효한
                # 위치가 없는 첫 탐지라도 시간·ID는 실제로 수신했으므로 DETECTED로 기록한다.
                key = {k: observation[k] for k in ("dataId", "cameraId", "rosSituationId")}
                received = observation["lastDetectionReceivedAt"]
                await self.collection.update_one(key, {
                    "$setOnInsert": {
                        "_id": observation["_id"], "detectedAt": observation["detectedAt"],
                        "status": "DETECTED", "requestedAt": None, "confirmedAt": None,
                        "endedAt": None, "finalPosition": None, "endRequestId": None,
                        "lastError": None, "updatedAt": observation["detectedAt"],
                    },
                    "$max": {"lastDetectionReceivedAt": received},
                    "$set": {"recordingId": observation["recordingId"]},
                }, upsert=True)
                # DB를 기다리는 동안 다음 탐지가 오면 더 최근 값은 다음 회차로 넘긴다.
                if self.dirty.get(sid) is observation:
                    del self.dirty[sid]
            if not self.dirty and not self.uncommitted:
                self.changed.clear()

    async def _writer(self) -> None:
        while True:
            await self.changed.wait()
            try:
                if self.uncommitted:
                    async with self.commands:
                        await self._retry_results()
                await self.save_detections()
            except SituationConflict as error:
                LOGGER.warning("저장 중 상태가 갱신됐습니다: %s", error)
            except PyMongoError as error:
                LOGGER.warning("상황 이력 저장 재시도: %s", type(error).__name__)
            if self.stopping and not self.dirty and not self.uncommitted:
                return
            # 한 상황에 대해 매 프레임마다 같은 부모를 쓰지 않는다. 버튼은 이 대기
            # 주기와 별개로 마지막 탐지 정보를 먼저 비우고 제어 상태를 즉시 기록한다.
            await asyncio.sleep(0.5)

    @asynccontextmanager
    async def session(self):
        """기록 세션을 생성하고 ROS 수신을 시작하기 전에 중단된 작업의 ID를 복구한다."""
        if "situations" not in await self.archive.db.list_collection_names():
            raise RuntimeError("상황 컬렉션 설정이 필요합니다. python -m app.database.situations")
        self.recovered = await self.collection.find_one(
            {"cameraId": self.camera, "status": {"$in": list(RECOVERABLE)}},
            sort=[("updatedAt", DESCENDING)],
        )
        if self.recovered and self.recovered["status"] == "END_PENDING":
            self.ending = int(self.recovered["rosSituationId"])
        writer = asyncio.create_task(self._writer())
        try:
            yield self.recovered
        finally:
            self.stopping = True
            self.changed.set()
            try:
                # 프레임·좌표 저장 작업과 별도로 종료 직전의 탐지 수신 시각까지 기록한다.
                await asyncio.wait_for(writer, timeout=6)
            except TimeoutError:
                LOGGER.error("세션 %s의 미저장 탐지 %d건", self.archive.data_id, len(self.dirty))

    async def _find(self, sid: int) -> dict:
        # DB에 활성 상황을 기록하기 전에 화면의 버튼이 먼저 눌릴 수 있다.
        # 백그라운드 저장이 끝났어도 최신 탐지 시각이 남아 있으면 이 시점에 반영한다.
        await self.save_detections()
        if self.recovered and self.recovered["rosSituationId"] == sid:
            key = {"_id": self.recovered["_id"]}
        else:
            key = {"dataId": self.archive.data_id, "cameraId": self.camera, "rosSituationId": Int64(sid)}
        row = await self.collection.find_one(key)
        if not row:
            raise SituationConflict("현재 관제 세션에서 수신한 상황 ID를 확인하세요.")
        return row

    async def _change(self, row: dict, **values) -> dict:
        # 위치와 확정 시각, 상태는 한 문서의 단일 원자 연산으로 갱신한다. 다른 화면에서
        # 먼저 종료했거나 새 요청이 처리됐다면 늦게 온 응답이 과거 상태를 덮어쓰지 못한다.
        previous = {key: row[key] for key in ("_id", "status", "updatedAt", "endRequestId", "lastError")}
        changed = await self.collection.find_one_and_update(
            previous, {"$set": {"updatedAt": datetime.now(UTC), "lastError": None, **values}},
            return_document=ReturnDocument.AFTER,
        )
        if changed is None:
            raise SituationConflict("다른 요청이 상황을 갱신했습니다. 현재 상태를 확인하세요.")
        return changed

    async def _retry_results(self) -> None:
        """CCTV 응답 처리 중 DB 연결이 끊긴 경우 ROS 호출 없이 저장 결과를 확인한다."""
        for key, (previous, changes) in list(self.uncommitted.items()):
            row = await self.collection.find_one({"_id": key})
            if row and row["status"] == previous["status"] and row["updatedAt"] == previous["updatedAt"]:
                await self._change(previous, **changes)
            # 첫 시도에서 저장이 끝났거나 다른 화면이 이후 상태로 전환했다면 그대로 둔다.
            # 뒤늦은 성공 응답으로 이미 종료된 이력을 다시 활성화하면 안 된다.
            del self.uncommitted[key]

    async def _finish(self, pending: dict, **changes) -> None:
        """확정된 좌표와 시각은 재요청하거나 저장을 다시 시도해도 처음 값을 사용한다."""
        key = pending["_id"]
        self.uncommitted[key] = (pending, changes)
        try:
            await self._change(pending, **changes)
        finally:
            self.changed.set()
        del self.uncommitted[key]

    async def control(self, client, sid: int, *, end_request: UUID | None = None) -> dict:
        """발생·종료 명령은 영상/좌표 버퍼를 거치지 않고 CCTV 호출 전후에 즉시 기록한다."""
        if self.commands.locked():
            raise SituationConflict("다른 상황 요청을 처리 중입니다.")
        async with self.commands:
            await self._retry_results()
            row = await self._find(sid)
            if end_request is None:
                return await self._report(client, sid, row)
            return await self._end(client, sid, row, end_request)

    async def _report(self, client, sid: int, row: dict) -> dict:
        if row["status"] == "CONFIRMED":
            return confirmed_response(row)
        if row["status"] not in ("DETECTED", "REPORT_PENDING"):
            raise SituationConflict("종료됐거나 종료 처리 중인 상황입니다.")
        retry = row["status"] == "REPORT_PENDING"
        if not retry and sid not in self.active:
            raise SituationConflict("현재 탐지된 상황 ID와 요청이 일치하지 않습니다.")
        pending = await self._change(row, status="REPORT_PENDING",
                                     requestedAt=row["requestedAt"] or datetime.now(UTC))
        try:
            result = await client.start_situation(sid)
            if result["situation_id"] != sid:
                raise ValueError("CCTV 서비스의 응답 ID가 요청과 다릅니다.")
            if not result["success"]:
                # CCTV가 명시적으로 거절하면 발행 중인 원래 탐지 상태로 돌아간다.
                await self._finish(pending, status="DETECTED", lastError=result["message"] or "CCTV 요청 거절")
                return result
            point = final_position(result)
        except (TimeoutError, ConnectionError, ValueError) as error:
            # 호출 전에 서비스가 없었던 경우에만 처음 상태로 돌린다. 응답이 유실되거나
            # 형식이 잘못됐을 때는 이미 발행이 멈췄을 수 있어 같은 ID로 확인할 수 있게 한다.
            status = "DETECTED" if isinstance(error, ConnectionError) and not retry else "REPORT_PENDING"
            await self._finish(pending, status=status, lastError=str(error) or type(error).__name__)
            raise
        await self._finish(pending, status="CONFIRMED", confirmedAt=datetime.now(UTC), finalPosition=point)
        return result

    async def _end(self, client, sid: int, row: dict, request_id: UUID) -> dict:
        if row["status"] == "ENDED":
            if self.ending == sid:
                self.ending = None
            return {"success": True, "situation_id": sid, "request_id": row["endRequestId"],
                    "message": "이미 종료한 상황입니다."}
        if row["status"] not in ("DETECTED", "CONFIRMED", "END_PENDING"):
            raise SituationConflict("발생 응답 확인을 먼저 완료하세요.")
        if row["status"] == "DETECTED" and sid not in self.active:
            raise SituationConflict("현재 탐지된 상황 ID와 종료 요청이 일치하지 않습니다.")
        # 종료 응답이 유실되면 다음 클릭에서 프런트엔드가 새 UUID를 보내더라도 처음 전달한
        # 요청 번호를 재사용한다. CCTV의 응답 캐시에서 최초 처리 결과를 돌려받을 수 있다.
        retry = row["status"] == "END_PENDING"
        if retry:
            request_id = UUID(row["endRequestId"])
        self.end_id = request_id
        pending = await self._change(row, status="END_PENDING", endRequestId=str(request_id))
        self.ending = sid
        previous = "CONFIRMED" if row["confirmedAt"] else "DETECTED"
        try:
            result = await client.end_situation(sid, request_id=request_id)
            if result["situation_id"] != sid or str(result["request_id"]) != str(request_id):
                raise ValueError("CCTV 종료 응답의 상황 또는 요청 ID가 다릅니다.")
        except (TimeoutError, ConnectionError, ValueError) as error:
            changes = {}
            if isinstance(error, ConnectionError) and not retry:
                self.ending = None
                changes = {"status": previous, "endRequestId": None}
            await self._finish(pending, lastError=str(error) or type(error).__name__, **changes)
            raise
        if result["success"]:
            # 확정 위치와 원본 시각을 보존한다. 위치 무효로 바로 종료한 오탐은 null로 남는다.
            await self._finish(pending, status="ENDED", endedAt=datetime.now(UTC))
        else:
            await self._finish(pending, status=previous, endRequestId=None, lastError=result["message"] or "CCTV 요청 거절")
        self.ending = None
        return result
