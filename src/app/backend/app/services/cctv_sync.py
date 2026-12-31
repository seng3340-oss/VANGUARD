"""ROS 2에서 받은 CCTV의 최신 상태를 MongoDB에 반영한다."""

import asyncio
from datetime import UTC, datetime
from functools import partial
from time import monotonic

from pymongo import UpdateOne
from pymongo.errors import PyMongoError

from app.database.mongo import connect_mongo


FLUSH_INTERVAL = 1.0
VIDEO_TIMEOUT = 3.0


class CctvState:
    def __init__(self) -> None:
        self.latest_video: dict[str, tuple[datetime, float]] = {}
        self.saved_video: dict[str, tuple[datetime, bool]] = {}

    def receive_image(self, camera: str, _message: object) -> None:
        # 압축 이미지 본문은 건너뛰고 수신 시각과 연결 판정에 쓸 경과 시간만 기록한다.
        self.latest_video[camera] = (datetime.now(UTC), monotonic())

    async def flush(self, collection) -> None:
        now = monotonic()
        video = {
            camera: (received_at, now - received_tick < VIDEO_TIMEOUT)
            for camera, (received_at, received_tick) in self.latest_video.items()
        }
        fields: dict[str, dict[str, object]] = {
            camera: {"lastVideoReceivedAt": received_at, "videoConnected": connected}
            for camera, (received_at, connected) in video.items()
            if self.saved_video.get(camera) != (received_at, connected)
        }

        if not fields:
            return

        # 영상이 먼저 들어올 때도 필수 항목인 마지막 감지 값을 포함해 문서를 생성한다.
        # 기존 감지 값이 있으면 보존하고, 필드가 없으면 영상 상태와 같은 쓰기에서 null로 채운다.
        await collection.bulk_write([
            UpdateOne({"_id": camera}, [{"$set": {
                **values, "lastDetection": {"$ifNull": ["$lastDetection", None]},
            }}], upsert=True)
            for camera, values in fields.items()
        ], ordered=False)

        # 저장이 성공한 영상 상태만 기록한다. 새 프레임은 다음 주기에 반영한다.
        self.saved_video = video


async def sync_cctv() -> None:
    import rclpy
    from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
    from rclpy.signals import SignalHandlerOptions
    from vanguard_interface.cam_sub import WEBCAM_IMAGE_TOPICS, subscribe_webcam

    state = CctvState()
    async with connect_mongo() as client:
        database = client.get_default_database(default="vanguard")
        collection = database.cctv_states

        # ROS 콜백과 비동기 MongoDB 저장을 같은 이벤트 루프에서 진행한다.
        # 저장을 기다리는 동안에도 새 영상과 탐지 메시지를 받을 수 있다.
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        node = None
        executor = None
        try:
            node = rclpy.create_node("cctv_mongo_sync")
            for camera in WEBCAM_IMAGE_TOPICS:
                subscribe_webcam(node, camera, on_image=partial(state.receive_image, camera))

            executor = SingleThreadedExecutor()
            executor.add_node(node)

            async def receive_messages() -> None:
                try:
                    while rclpy.ok():
                        executor.spin_once(timeout_sec=0)
                        await asyncio.sleep(0.01)
                except ExternalShutdownException:
                    return

            async def store_states() -> None:
                while rclpy.ok():
                    await asyncio.sleep(FLUSH_INTERVAL)
                    try:
                        await state.flush(collection)
                    except PyMongoError as error:
                        node.get_logger().warning(f"CCTV 상태 저장 실패. 다음 주기에 재시도합니다 ({type(error).__name__}).")

            node.get_logger().info("CCTV 상태를 MongoDB에 저장합니다.")
            async with asyncio.TaskGroup() as tasks:
                tasks.create_task(receive_messages())
                tasks.create_task(store_states())
        finally:
            if executor is not None:
                executor.shutdown()
            if node is not None:
                node.destroy_node()
            rclpy.try_shutdown()


if __name__ == "__main__":
    try:
        asyncio.run(sync_cctv())
    except KeyboardInterrupt:
        pass
