"""관제 세션에 속하는 영상과 로봇 좌표를 두 개의 독립적인 비동기 경로로 저장한다."""

import asyncio
import logging
from collections.abc import AsyncIterator
from contextlib import asynccontextmanager
from dataclasses import dataclass
from datetime import UTC, datetime, timedelta
from math import isfinite
from uuid import uuid4

from bson import Int64
from pymongo import UpdateOne
from pymongo.asynchronous.collection import AsyncCollection
from pymongo.asynchronous.database import AsyncDatabase
from pymongo.errors import BulkWriteError, PyMongoError

from app.services.monitor_media import image_type

LOGGER = logging.getLogger(__name__)
BATCH_SIZE = 10
BATCH_SECONDS = 0.5
MAX_PENDING_BYTES = 64 * 1024 * 1024
MAX_PENDING = 2048
VIDEO_TIMEOUT = 3.0
MAX_IMAGE_BYTES = 8 * 1024 * 1024


def ros_time(stamp, received_at: datetime) -> datetime | None:
    """압축 영상의 ROS 객체와 작업 상태의 JSON 헤더를 모두 UTC 밀리초로 변환한다."""
    if isinstance(stamp, dict):
        sec, ns = stamp.get("sec"), stamp.get("nanosec")
    else:
        sec, ns = getattr(stamp, "sec", None), getattr(stamp, "nanosec", None)
    if type(sec) is not int or type(ns) is not int or not 0 <= ns < 1_000_000_000:
        return None
    # 시뮬레이터가 시작한 뒤 흐른 초를 1970년의 촬영 시각으로 해석하지 않는다.
    # 장비 시계가 서버와 하루 이상 어긋나도 수신 시각은 남겨 이력 재생에 사용한다.
    if sec <= 0 or abs(sec - received_at.timestamp()) > 86400:
        return None
    return datetime.fromtimestamp(sec, UTC).replace(microsecond=ns // 1000)


@dataclass
class Recording:
    id: str
    last_received: datetime
    timeout: asyncio.TimerHandle | None = None
    sequence: int = 0


@dataclass
class Task:
    id: str
    ros_id: int | None


class BatchBuffer:
    """한 종류의 센서 기록을 모은다. 수신 콜백과 타이머는 같은 이벤트 루프에서 실행한다."""

    def __init__(self, parents: AsyncCollection, samples: AsyncCollection) -> None:
        self.parents = parents
        self.samples = samples
        self.pending: list[dict] = []
        self.timer: asyncio.TimerHandle | None = None
        # 부모 변경 명령과 자식 문서 묶음을 한 큐에서 받은 순서대로 처리한다.
        # 새 녹화·작업 문서를 먼저 저장하면 이력 조회 도중 부모를 찾지 못하는 일이 없다.
        # None은 종료 표식이다. 작업할 컬렉션까지 함께 전달해 샘플과 부모 변경을 구별한다.
        # 큐 단위는 묶음이므로 문서 한도는 count로, 전환 명령 한도는 큐 크기로 따로 검사한다.
        self.queue: asyncio.Queue[tuple[AsyncCollection, list] | None] = asyncio.Queue()
        self.count = 0
        self.image_bytes = 0
        self.dropped = 0
        self.retrying = False

    def close_period(self, parent_id: str, ended_at: datetime) -> None:
        # 이미 등록한 녹화의 종료 명령은 버리지 않는다. 장비당 하나의 만료 타이머만
        # 허용하므로 DB 연결이 끊겨도 이 경로로 명령이 무한히 쌓이지 않는다.
        self.queue.put_nowait((self.parents, [
            UpdateOne({"_id": parent_id}, {"$set": {"endedAt": ended_at}}),
        ]))

    def transition(self, previous: str | None, document: dict) -> bool:
        """부모 변경은 샘플 10건에 포함하지 않는다. 유효 좌표가 없는 작업도 기록한다."""
        if self.queue.qsize() >= MAX_PENDING:
            self.drop()
            return False
        changes = []
        if previous:
            changes.append(UpdateOne({"_id": previous}, {"$set": {"endedAt": document["startedAt"]}}))
        changes.append(UpdateOne({"_id": document["_id"]}, {"$setOnInsert": document}, upsert=True))
        self.queue.put_nowait((self.parents, changes))
        return True

    def drop(self) -> None:
        self.dropped += 1
        if self.dropped == 1 or self.dropped % 100 == 0:
            LOGGER.warning("%s 저장 제외 누계 %d건", self.samples.name, self.dropped)

    def add(self, document: dict) -> None:
        """ROS 콜백은 큐 등록까지만 담당한다. 여기에서 await하면 영상과 지도 갱신도 같이 멈춘다."""
        # 메모리 한도에는 아직 10건을 채우지 못한 문서, 저장 대기 및 재시도 중인 묶음도 포함한다.
        size = len(document.get("image", b""))
        if self.count >= MAX_PENDING or self.image_bytes + size > MAX_PENDING_BYTES:
            self.drop()
            return
        # 이벤트 루프가 오래 멈췄다가 콜백과 타이머가 동시에 깨어나면 만료된 묶음부터 분리한다.
        loop = asyncio.get_running_loop()
        if self.timer and loop.time() >= self.timer.when():
            self.flush()
        if not self.pending:
            # 첫 건에서 한 번만 예약한다. 새 데이터가 올 때마다 시간을 다시 재면
            # 느리지만 꾸준한 토픽에서는 500ms를 넘겨도 저장이 시작되지 않는다.
            self.timer = loop.call_later(BATCH_SECONDS, self.flush)
        self.pending.append({"_id": str(uuid4()), **document})
        self.count += 1
        self.image_bytes += size
        if len(self.pending) == BATCH_SIZE:
            self.flush()

    def flush(self) -> None:
        # 이 함수는 await 없이 묶음을 교체한다. MongoDB가 느려도 다음 500ms 타이머가
        # 독립적으로 진행되며 이미 넘긴 묶음에 새 문서가 추가되지 않는다.
        if self.timer:
            self.timer.cancel()
            self.timer = None
        if self.pending:
            self.queue.put_nowait((self.samples, self.pending))
            self.pending = []

    async def write(self) -> None:
        """프레임과 좌표에서 하나씩 실행하는 전용 저장 작업이다.

        한 장비의 재연결이나 로봇의 작업 교체는 발생 즉시 큐에 넣는다.
        표본은 건수 또는 타이머로 확정한 묶음 단위로만 꺼낸다.
        """
        while True:
            item = await self.queue.get()
            if item is None:
                self.queue.task_done()
                return
            collection, batch = item
            operations = batch
            if collection is self.samples:
                # 재시도할 때도 같은 _id와 순번을 사용한다. 일부만 저장되고 연결이 끊겨도
                # 이미 존재하는 문서에는 $setOnInsert가 다시 적용되지 않는다.
                operations = [
                    UpdateOne({"_id": doc["_id"]}, {"$setOnInsert": doc}, upsert=True)
                    for doc in batch
                ]
            # 부모 쓰기는 앞 구간을 먼저 닫은 뒤 다음 구간을 연다. 독립된 자식은
            # 순서 제약이 없으므로 검증에 실패한 건 뒤의 정상 문서도 저장할 수 있다.
            while True:
                try:
                    await collection.bulk_write(operations, ordered=collection is self.parents)
                    break
                except BulkWriteError as error:
                    details = error.details or {}
                    errors = details.get("writeErrors", [])
                    # 잘못된 문서 한 건으로 같은 종류의 이후 기록까지 영구 정지하지 않게 한다.
                    # 서버가 나머지 쓰기를 확인한 경우에만 해당 검증 오류를 누락으로 집계한다.
                    if (collection is self.samples and errors and not details.get("writeConcernErrors")
                            and all(e["code"] == 121 for e in errors)):
                        for failure in errors:
                            self.drop()
                            LOGGER.error("문서 검증 실패: %s", batch[failure["index"]]["_id"])
                        break
                    # 서버가 응답을 확정하지 못한 묶음은 같은 ID로 다시 전달한다.
                    # 부모가 생성되지 않은 경우 그 뒤에 있는 자식을 먼저 기록하면 참조가 깨진다.
                    if not self.retrying:
                        LOGGER.error("%s 일괄 저장 실패: 오류 코드 %s", collection.name, [e["code"] for e in errors])
                except PyMongoError as error:
                    if not self.retrying:
                        LOGGER.warning("%s 저장 실패, 같은 묶음 재시도 (%s)", collection.name, type(error).__name__)
                self.retrying = True
                await asyncio.sleep(1)
            self.retrying = False
            if collection is self.samples:
                self.count -= len(batch)
                self.image_bytes -= sum(len(doc.get("image", b"")) for doc in batch)
            self.queue.task_done()
            # 다음 메시지가 올 때까지 마지막 영상 묶음의 메모리가 불필요하게 남지 않게 한다.
            del item, batch, operations


class Archive:
    """관제 프로세스 한 번의 실행을 data 한 건으로 묶고 장비별 구간을 관리한다."""

    def __init__(self, database: AsyncDatabase) -> None:
        self.db = database
        # 한 세션의 부모 ID는 시작 시 한 번만 발급한다. ROS 발행 시각이나 DB에 도착한
        # 순서로 소속을 추측하면 지연된 프레임이 다음 세션의 기록으로 잘못 분류될 수 있다.
        self.data_id = str(uuid4())
        self.frames = BatchBuffer(database.cctv_recordings, database.cctv_frames)
        self.positions = BatchBuffer(database.robot_tasks, database.robot_positions)
        self.recordings: dict[str, Recording] = {}
        self.tasks: dict[str, Task] = {}

    def finish_recording(self, camera: str) -> None:
        """마지막 정상 수신부터 연결 유예 시간까지만 영상 구간으로 인정한다."""
        recording = self.recordings.pop(camera)
        if recording.timeout:
            recording.timeout.cancel()
        # 여러 카메라가 공유하는 프레임 버퍼의 마감 시각은 유지한다. 이미 수신한
        # 프레임은 recordingId를 보관하므로 녹화가 닫힌 뒤에도 같은 구간에 저장된다.
        end = recording.last_received + timedelta(seconds=VIDEO_TIMEOUT)
        self.frames.close_period(recording.id, end)

    def frame(self, camera: str, message, received_at: datetime, *, image: bytes | None = None) -> None:
        # 실시간 미리보기가 이미 변환한 프레임은 재사용한다. 단독 녹화에서는 여기서 한 번만 복사한다.
        if image is None:
            image = bytes(message.data)
        media = image_type(image)
        if media is None or len(image) > MAX_IMAGE_BYTES:
            self.frames.drop()
            return
        recording = self.recordings.get(camera)
        # 재연결 후에는 같은 카메라도 새 녹화 ID와 0번 순번으로 시작한다.
        # 미리 쌓인 프레임은 이미 이전 ID를 가지고 있으므로 다음 녹화로 섞이지 않는다.
        if recording and received_at - recording.last_received >= timedelta(seconds=VIDEO_TIMEOUT):
            # 이벤트 루프가 바빠 타이머보다 재연결 콜백이 먼저 실행돼도 녹화 구간을 구분한다.
            self.finish_recording(camera)
            recording = None
        if recording is None:
            new = Recording(str(uuid4()), received_at)
            if not self.frames.transition(None, {
                "_id": new.id, "dataId": self.data_id, "cameraId": camera,
                "startedAt": received_at, "endedAt": None,
            }):
                return
            self.recordings[camera] = recording = new
        # 버퍼의 500ms 타이머와 달리, 영상 끊김은 마지막 수신 시각을 기준으로 판단한다.
        if recording.timeout:
            recording.timeout.cancel()
        recording.timeout = asyncio.get_running_loop().call_later(VIDEO_TIMEOUT, self.finish_recording, camera)
        recording.last_received = received_at
        self.frames.add({
            "recordingId": recording.id, "receivedAt": received_at,
            "capturedAt": ros_time(getattr(getattr(message, "header", None), "stamp", None), received_at),
            "sequence": Int64(recording.sequence), "format": media.split("/")[1], "image": image,
        })
        recording.sequence += 1

    def status(self, status: dict, received_at: datetime) -> None:
        """작업 상태를 기록하고 유효한 위치만 별도 좌표 버퍼에 넘긴다.

        통합 지도를 사용하면 두 로봇이 같은 좌표계를 공유한다. 로봇별 지도에서는
        숫자가 같아도 위치가 다를 수 있으므로 반드시 로봇 ID와 frameId를 함께 읽는다.
        """
        robot, ros_id = status["robot"], status.get("task_id")
        if ros_id is not None and (type(ros_id) is not int or not -(1 << 63) <= ros_id < (1 << 63)):
            self.positions.drop()
            return
        current = self.tasks.get(robot)
        # ROS 작업 번호는 로봇별로 중복될 수 있고, 과거 번호가 나중에 재사용될 수도 있다.
        # 같은 로봇의 연속된 보고만 묶고, 구간이 바뀌면 DB용 ID를 새로 발급한다.
        if current is None or current.ros_id != ros_id:
            new = Task(str(uuid4()), ros_id)
            if not self.positions.transition(current.id if current else None, {
                "_id": new.id, "dataId": self.data_id, "robotId": robot,
                # Atlas 검증기가 long을 요구한다. 작은 Python int는 기본적으로 BSON int32다.
                "rosTaskId": Int64(ros_id) if ros_id is not None else None,
                "taskName": status.get("note") or "대기", "startedAt": received_at, "endedAt": None,
            }):
                return
            self.tasks[robot] = current = new
        # 위치가 무효인 작업도 시작·종료 이력은 남긴다. 좌표 0은 유효한 값이다.
        if status.get("position_valid") is not True:
            return
        # 검증된 작업 상태에서 site 좌표를 우선한다. 통합 좌표가 생략된 보고는
        # 개별 지도 좌표를 사용하고 좌표계 이름도 함께 바꿔 조회할 때 구분할 수 있게 한다.
        # 실시간 화면은 지도 전환에 따라 달라져도 같은 토픽은 항상 같은 방식으로 보관한다.
        header = status.get("header", {})
        site = header.get("frame_id", "").lstrip("/") == "site" and all(k in status for k in ("x", "y", "yaw"))
        prefix = "" if site else "map_"
        values = [status.get(prefix + k) for k in ("x", "y", "yaw")]
        if not all(type(v) in (int, float) and isfinite(v) for v in values):
            self.positions.drop()
            return
        # 지도 좌표가 정수로 발행돼도 Atlas의 세 필드는 모두 BSON double이다.
        # 거리에 미터, 각도에 라디안을 사용하고 원본 센서 시각은 서버 수신 시각과 구분한다.
        x, y, angle = values
        self.positions.add({
            "taskId": current.id, "receivedAt": received_at, "measuredAt": ros_time(header.get("stamp"), received_at),
            "frameId": "site" if site else "map", "x": float(x), "y": float(y), "yaw": float(angle),
        })

    @asynccontextmanager
    async def session(self, cameras: dict[str, str], robots: tuple[str, ...]) -> AsyncIterator[None]:
        """관제 세션 하나를 열고 생성된 녹화와 작업을 정상 종료까지 관리한다.

        cameras는 DB 카메라 ID와 실제 구독 토픽의 대응표다. 관제에서 로봇을 함께
        수집할 때만 robots를 지정한다. 조회 전용 API는 이 문맥에 들어오지 않는다.
        """
        # 장비의 이름과 위치는 운영자가 수정할 수 있다. 최초 등록 시에만 기본값을 채운다.
        # 세션을 열기 전에 부모 저장이 끝나야 첫 프레임부터 참조가 유효하다.
        if cameras:
            await self.db.cameras.bulk_write([
                UpdateOne({"_id": camera}, {
                    "$setOnInsert": {"name": camera, "location": ""}, "$set": {"topic": topic},
                }, upsert=True) for camera, topic in cameras.items()
            ], ordered=False)
        if robots:
            await self.db.robots.bulk_write([
                UpdateOne({"_id": robot}, {"$setOnInsert": {"name": robot, "model": "TurtleBot 4"}}, upsert=True)
                for robot in robots
            ], ordered=False)
        await self.db.data.insert_one({"_id": self.data_id, "startedAt": datetime.now(UTC), "endedAt": None})

        # 카메라끼리 영상 버퍼를, 로봇끼리 좌표 버퍼를 공유한다. 한쪽 쓰기가 지연돼도
        # 반대쪽 저장 작업은 자기 큐와 타이머를 사용해 별도로 진행한다.
        buffers = (self.frames, self.positions)
        writers = [asyncio.create_task(buffer.write()) for buffer in buffers]
        try:
            yield
        finally:
            # 호출자가 ROS 수신을 멈춘 뒤 이 블록에 진입한다. 동일한 마감 시각을 세 곳에 쓴다.
            # 종료 표식은 기존 묶음 뒤에 놓이므로 10건 미만의 마지막 묶음도 저장한 후 종료된다.
            ended = datetime.now(UTC)
            for recording in self.recordings.values():
                if recording.timeout:
                    recording.timeout.cancel()
            for buffer in buffers:
                buffer.flush()
                buffer.queue.put_nowait(None)
            try:
                # 종료 대기는 정상 수신 중의 500ms 묶음 기준과 별개다. 전송이 완료되지 않은
                # 세션에 정상 종료 시각을 남기지 않도록 두 작업이 성공한 다음에만 부모를 닫는다.
                async with asyncio.timeout(15):
                    await asyncio.gather(*writers)
                    # 종료 중 통신 오류도 동일한 시각으로 재시도한다. 이미 닫힌 작업은
                    # endedAt 조건에서 제외되므로 오랜 작업의 실제 종료 시각도 보존된다.
                    await self._close_session(ended)
            except (TimeoutError, PyMongoError):
                LOGGER.exception("관제 종료 저장 실패. 미처리 영상 %d건, 좌표 %d건. 세션 %s",
                                 self.frames.count, self.positions.count, self.data_id)
                raise
            finally:
                for writer in writers:
                    writer.cancel()
                await asyncio.gather(*writers, return_exceptions=True)

    async def _close_session(self, ended: datetime) -> None:
        while True:
            try:
                for collection in (self.db.cctv_recordings, self.db.robot_tasks):
                    await collection.update_many(
                        {"dataId": self.data_id, "endedAt": None}, {"$set": {"endedAt": ended}},
                    )
                await self.db.data.update_one({"_id": self.data_id}, {"$set": {"endedAt": ended}})
                return
            except PyMongoError as error:
                LOGGER.warning("세션 종료 저장 재시도: %s (%s)", self.data_id, type(error).__name__)
                await asyncio.sleep(1)
