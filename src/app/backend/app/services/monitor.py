"""ROS 2 데이터를 실시간 관제에 전달하고 기존 MongoDB 컬렉션에 저장한다."""

import asyncio
import logging
import os
from base64 import b64encode
from collections.abc import Callable
from contextlib import asynccontextmanager
from datetime import UTC, datetime
from functools import partial
from math import hypot, isfinite
from time import monotonic
from uuid import uuid4

from pymongo import UpdateOne
from pymongo.errors import PyMongoError

from app.database.events import insert_events
from app.services.cctv_sync import CctvState, VIDEO_TIMEOUT
from app.services.monitor_media import image_type, occupancy_map, yaw


LOGGER = logging.getLogger(__name__)
AMR_IDS = ("robot2", "robot8")
VIDEO_IDS = ("cctv1", "cctv2", *AMR_IDS)
POSE_TIMEOUT = 3.0
ROBOT_TIMEOUT = 5.0
BATTERY_TIMEOUT = 30.0
TASK_TIMEOUT = 30.0
MAX_IMAGE_BYTES = 8 * 1024 * 1024
MAX_PENDING_IMAGE_BYTES = 64 * 1024 * 1024


class Archive:
    """ROS 콜백을 막지 않고 이벤트를 모아 MongoDB에 기록한다."""

    def __init__(self, collection) -> None:
        self.collection = collection
        self.queue: asyncio.Queue[tuple[str, dict, bytes | None]] = asyncio.Queue(maxsize=2048)
        self.image_bytes = 0
        self.dropped = 0
        self.retrying = False

    def record(self, topic: str, message_type: str, received_at: datetime, payload: dict,
               image: bytes | None = None) -> None:
        if self.queue.full() or (image and self.image_bytes + len(image) > MAX_PENDING_IMAGE_BYTES):
            self.dropped += 1
            if self.dropped == 1 or self.dropped % 100 == 0:
                LOGGER.error("ROS archive buffer is full. Dropped %d events.", self.dropped)
            return
        self.queue.put_nowait((str(uuid4()), {
            "topic": topic, "messageType": message_type, "receivedAt": received_at, "payload": payload,
        }, image))
        if image:
            self.image_bytes += len(image)

    async def write(self) -> None:
        while True:
            batch = [await self.queue.get()]
            await asyncio.sleep(0.025)
            for _ in range(24):
                try:
                    batch.append(self.queue.get_nowait())
                except asyncio.QueueEmpty:
                    break
            documents = {}
            for event_id, document, image in batch:
                if image is not None:
                    document["payload"]["dataBase64"] = b64encode(image).decode("ascii")
                documents[event_id] = document

            while True:
                try:
                    await insert_events(self.collection, documents)
                except PyMongoError:
                    if not self.retrying:
                        LOGGER.warning("MongoDB ROS archive write failed. Retrying the same batch.", exc_info=True)
                    self.retrying = True
                    await asyncio.sleep(1.0)
                else:
                    self.retrying = False
                    break
            for _, _, image in batch:
                if image is not None:
                    self.image_bytes -= len(image)
                self.queue.task_done()


class Monitor:
    def __init__(self, database, payload: Callable[[object], dict]) -> None:
        self.database = database
        self.payload = payload
        self.archive = Archive(database.events)
        self.cctv = CctvState()
        self.frames: dict[str, tuple[datetime, float, bytes]] = {}
        self.battery: dict[str, tuple[float, float | None]] = {}
        self.tasks: dict[str, tuple[float, str | None]] = {}
        self.motion: dict[str, tuple[float, dict]] = {}
        self.odometry_poses: dict[str, tuple[float, dict]] = {}
        self.poses: dict[str, tuple[float, dict]] = {}
        self.updated: dict[str, tuple[datetime, float]] = {}
        self.floor: dict | None = None
        self.detection: tuple[datetime, float, dict] | None = None
        self.saved: dict[str, dict] = {}

    def receive_image(self, channel: str, topic: str, message) -> None:
        data = bytes(message.data)
        if len(data) > MAX_IMAGE_BYTES or image_type(data) is None:
            if channel.startswith("cctv"):
                self.archive.dropped += 1
            return
        now, tick = datetime.now(UTC), monotonic()
        # 영상 패킷의 첫 바이트에 채널 번호를 넣고 원본 압축 프레임을 이어 붙인다.
        packet = bytes((VIDEO_IDS.index(channel),)) + data
        self.frames[channel] = (now, tick, packet)
        if channel.startswith("cctv"):
            self.cctv.receive_image("cam" + channel[-1], message)
            self.archive.record(topic, "sensor_msgs/msg/CompressedImage", now, {
                "header": self.payload(message.header), "format": message.format, "sizeBytes": len(data),
            }, data)
        else:
            self.updated[channel] = (now, tick)

    def receive_battery(self, robot: str, topic: str, message) -> None:
        now, tick = datetime.now(UTC), monotonic()
        value = float(message.percentage)
        self.battery[robot] = (tick, round(value * 100, 1) if 0 <= value <= 1 else None)
        self.updated[robot] = (now, tick)
        self.archive.record(topic, "sensor_msgs/msg/BatteryState", now, self.payload(message))

    def receive_task(self, robot: str, topic: str, message) -> None:
        now, tick = datetime.now(UTC), monotonic()
        self.tasks[robot] = (tick, message.data.strip()[:256] or None)
        self.updated[robot] = (now, tick)
        self.archive.record(topic, "std_msgs/msg/String", now, {"data": message.data})

    def receive_odometry(self, robot: str, topic: str, message) -> None:
        now, tick = datetime.now(UTC), monotonic()
        self.updated[robot] = (now, tick)
        twist = message.twist.twist
        speed, rotation = hypot(twist.linear.x, twist.linear.y), twist.angular.z
        if isfinite(speed) and isfinite(rotation):
            self.motion[robot] = (tick, {"speed": speed, "angularSpeed": rotation})
        else:
            self.motion.pop(robot, None)
        self._record_pose(self.odometry_poses, robot, tick, message)
        self.archive.record(topic, "nav_msgs/msg/Odometry", now, self.payload(message))

    def receive_pose(self, robot: str, topic: str, message) -> None:
        now, tick = datetime.now(UTC), monotonic()
        self.updated[robot] = (now, tick)
        self._record_pose(self.poses, robot, tick, message)
        self.archive.record(topic, "geometry_msgs/msg/PoseWithCovarianceStamped", now, self.payload(message))

    @staticmethod
    def _record_pose(poses: dict, robot: str, tick: float, message) -> None:
        # AMCL과 오도메트리의 좌표계를 각각 보존한다. 프레임이 다른 위치는 지도에 합치지 않는다.
        position = message.pose.pose.position
        angle = yaw(message.pose.pose.orientation)
        frame = message.header.frame_id.lstrip("/")
        if frame and angle is not None and isfinite(position.x) and isfinite(position.y):
            poses[robot] = (tick, {
                "x": position.x, "y": position.y, "yaw": angle, "frame": frame,
            })
        else:
            poses.pop(robot, None)

    def receive_detection(self, topic: str, snapshot: dict) -> None:
        now = datetime.now(UTC)
        self.cctv.receive_detection(snapshot)
        self.detection = (now, monotonic(), snapshot)
        self.archive.record(topic, "std_msgs/msg/String", now, snapshot)

    @staticmethod
    def _recent(values: dict, key: str, now: float, timeout: float):
        item = values.get(key)
        return item[1] if item is not None and now - item[0] < timeout else None

    def robot_status(self, robot: str, now: float) -> dict:
        video = self.frames.get(robot)
        updated = self.updated.get(robot)
        pose = self._recent(self.poses, robot, now, POSE_TIMEOUT)
        odometry = self._recent(self.odometry_poses, robot, now, POSE_TIMEOUT)
        if odometry and self.floor and odometry["frame"] == self.floor["frame"]:
            pose = odometry
        return {
            "robot": robot,
            "connected": updated is not None and now - updated[1] < ROBOT_TIMEOUT,
            "task": self._recent(self.tasks, robot, now, TASK_TIMEOUT),
            "batteryPct": self._recent(self.battery, robot, now, BATTERY_TIMEOUT),
            "updatedAt": updated[0] if updated else None,
            "videoConnected": now - video[1] < VIDEO_TIMEOUT if video else None,
            "motion": self._recent(self.motion, robot, now, ROBOT_TIMEOUT),
            "pose": pose,
        }

    def snapshot(self) -> dict:
        now = monotonic()
        detection = self.detection
        if detection is not None and now - detection[1] >= VIDEO_TIMEOUT:
            detection = None
        return {
            "robots": [self.robot_status(robot, now) for robot in AMR_IDS],
            "videos": {
                channel: {
                    "connected": now - tick < VIDEO_TIMEOUT, "receivedAt": timestamp,
                }
                for channel, (timestamp, tick, _) in self.frames.items()
            },
            "detection": {"receivedAt": detection[0], **detection[2]} if detection else None,
            "archive": {"retrying": self.archive.retrying, "dropped": self.archive.dropped},
        }

    async def flush(self) -> None:
        now = monotonic()
        states = {}
        for robot in self.updated:
            status = self.robot_status(robot, now)
            fields = {key: status[key] for key in ("batteryPct", "updatedAt", "videoConnected")}
            # 임무 토픽을 받기 전에는 다른 프로세스가 기록한 임무 값을 덮어쓰지 않는다.
            if robot in self.tasks:
                fields["task"] = status["task"]
            if fields != self.saved.get(robot):
                states[robot] = fields
        if states:
            await self.database.amr_states.bulk_write([
                UpdateOne({"_id": robot}, {"$set": fields}, upsert=True)
                for robot, fields in states.items()
            ], ordered=False)
            self.saved.update(states)
        await self.cctv.flush(self.database.cctv_states)


@asynccontextmanager
async def run_monitor(database):
    import rclpy
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from nav_msgs.msg import OccupancyGrid
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from rclpy.signals import SignalHandlerOptions
    from rosidl_runtime_py.convert import message_to_ordereddict
    from std_msgs.msg import String

    from vanguard_interface.amr_sub import ROBOT_TOPICS, subscribe_robot
    from vanguard_interface.cam_sub import DETECTION_TOPIC, WEBCAM_IMAGE_TOPICS, subscribe_detection, subscribe_webcam
    from vanguard_interface.events import _normalize

    monitor = Monitor(database, lambda message: _normalize(message_to_ordereddict(message)))
    context = Context()
    rclpy.init(context=context, signal_handler_options=SignalHandlerOptions.NO)
    node = None
    executor = None
    tasks: list[asyncio.Task] = []
    try:
        node = rclpy.create_node("vanguard_web_monitor", context=context)
        for camera, topic in WEBCAM_IMAGE_TOPICS.items():
            subscribe_webcam(node, camera, on_image=partial(monitor.receive_image, "cctv" + camera[-1], topic))
        subscribe_detection(node, on_detection=partial(monitor.receive_detection, DETECTION_TOPIC))

        for robot, topics in ROBOT_TOPICS.items():
            subscribe_robot(
                node, robot,
                on_image=partial(monitor.receive_image, robot, topics.image),
                on_battery=partial(monitor.receive_battery, robot, topics.battery),
                on_odometry=partial(monitor.receive_odometry, robot, topics.odometry),
            )
            prefix = f"VANGUARD_{robot.upper()}"
            pose_topic = os.getenv(f"{prefix}_POSE_TOPIC", f"/{robot}/amcl_pose")
            task_topic = os.getenv(f"{prefix}_TASK_TOPIC")
            node.create_subscription(PoseWithCovarianceStamped, pose_topic,
                                     partial(monitor.receive_pose, robot, pose_topic), qos_profile_sensor_data)
            if task_topic:
                node.create_subscription(String, task_topic, partial(monitor.receive_task, robot, task_topic),
                                         qos_profile_sensor_data)

        def receive_map(message) -> None:
            floor = occupancy_map(message)
            if floor is not None:
                monitor.floor = floor

        # 발행자보다 늦게 시작해도 지도 서버가 보관한 마지막 지도를 받는다.
        map_topic = os.getenv("VANGUARD_MAP_TOPIC", "/map")
        map_durability = (DurabilityPolicy.TRANSIENT_LOCAL if os.getenv("VANGUARD_MAP_TRANSIENT_LOCAL", "1") == "1"
                          else DurabilityPolicy.VOLATILE)
        node.create_subscription(OccupancyGrid, map_topic, receive_map,
                                 QoSProfile(depth=1, durability=map_durability))

        executor = SingleThreadedExecutor(context=context)
        executor.add_node(node)

        async def receive() -> None:
            while context.ok():
                executor.spin_once(timeout_sec=0)
                await asyncio.sleep(0.001)

        async def store_snapshots() -> None:
            while True:
                try:
                    await monitor.flush()
                except PyMongoError:
                    LOGGER.warning("MongoDB monitor status update failed.", exc_info=True)
                await asyncio.sleep(0.5)

        tasks = [
            asyncio.create_task(receive()),
            asyncio.create_task(store_snapshots()),
            asyncio.create_task(monitor.archive.write()),
        ]
        try:
            yield monitor
        finally:
            tasks[0].cancel()
            tasks[1].cancel()
            for result in await asyncio.gather(*tasks[:2], return_exceptions=True):
                if isinstance(result, Exception):
                    LOGGER.error("ROS 관제 수신 또는 상태 저장이 중단됐습니다.", exc_info=result)
            try:
                async with asyncio.timeout(5):
                    await monitor.archive.queue.join()
                    await monitor.flush()
            except (TimeoutError, PyMongoError):
                LOGGER.warning("The ROS monitor stopped before finishing its MongoDB writes.")
    finally:
        for task in tasks:
            task.cancel()
        if tasks:
            await asyncio.gather(*tasks, return_exceptions=True)
        if executor is not None:
            executor.shutdown()
        if node is not None:
            node.destroy_node()
        context.try_shutdown()
