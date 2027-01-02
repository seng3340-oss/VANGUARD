"""관제 화면 없이 CCTV 프레임만 수집하는 별도 ROS 2 실행 경로."""

import asyncio
from datetime import UTC, datetime
from functools import partial

from app.database.mongo import connect_mongo
from app.services.archive import Archive


async def sync_cctv() -> None:
    import rclpy
    from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
    from rclpy.signals import SignalHandlerOptions
    from vanguard_interface.cam_sub import WEBCAM_IMAGE_TOPICS, subscribe_webcam

    async with connect_mongo() as client:
        database = client.get_default_database(default="vanguard")
        # 카메라 번호와 DB 참조 규칙을 관제 노드와 맞춘다. 단독 수집기는 로봇을 구독하지 않는다.
        cameras = {"cctv" + key.removeprefix("cam"): topic for key, topic in WEBCAM_IMAGE_TOPICS.items()}
        archive = Archive(database)

        def receive_image(camera, message):
            archive.frame(camera, message, datetime.now(UTC))

        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        node = None
        executor = None
        try:
            node = rclpy.create_node("cctv_mongo_sync")
            for camera in WEBCAM_IMAGE_TOPICS:
                # cam10처럼 두 자리 번호도 보존한다. 영상 패킷의 채널 번호는 구독 대수에
                # 따라 바뀔 수 있으므로 DB에는 등록할 때 사용했던 고정 이름을 전달한다.
                camera_id = "cctv" + camera.removeprefix("cam")
                subscribe_webcam(node, camera, on_image=partial(receive_image, camera_id))

            executor = SingleThreadedExecutor()
            executor.add_node(node)

            async def receive_messages() -> None:
                try:
                    while rclpy.ok():
                        executor.spin_once(timeout_sec=0)
                        await asyncio.sleep(0.001)
                except ExternalShutdownException:
                    return

            # 일반 관제와 동일한 종료 절차로 큐에 남은 마지막 영상까지 저장한다.
            async with archive.session(cameras, ()):
                await receive_messages()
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
