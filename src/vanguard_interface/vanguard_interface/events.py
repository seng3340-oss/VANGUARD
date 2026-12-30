"""CCTV와 로봇의 ROS 메시지를 수신해 기존 FastAPI로 보낸다."""

from base64 import b64encode
from datetime import UTC, datetime
from functools import partial
import json
from math import isfinite
from time import monotonic
from urllib.parse import urlsplit
from uuid import uuid4

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosidl_runtime_py.convert import message_to_ordereddict
from rosidl_runtime_py.utilities import get_message
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String

from vanguard_interface.amr_sub import ROBOT_TOPICS, subscribe_robot
from vanguard_interface.cam_sub import (
    DETECTION_TOPIC,
    WEBCAM_IMAGE_TOPICS,
    subscribe_detection,
    subscribe_webcam,
)
from vanguard_interface.event_transport import EventTransport
from vanguard_interface.task_client import (
    END_SITUATION_QOS,
    END_SITUATION_REQUEST_TOPIC,
    END_SITUATION_RESPONSE_TOPIC,
)


def _normalize(value):
    """표준 JSON과 MongoDB에서 안전하게 보관할 수 있는 값으로 정리한다."""
    if isinstance(value, dict):
        return {key: _normalize(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [_normalize(item) for item in value]
    if type(value) is float and not isfinite(value):
        # 배터리 등 ROS 메시지에서 미측정 값을 나타내는 NaN은 저장 시 null을 사용한다.
        return None
    if type(value) is int and not -(1 << 63) <= value < (1 << 63):
        # BSON의 정수 범위를 넘어가는 ROS의 부호 없는 정수도 손실 없이 저장한다.
        return str(value)
    return value


class EventsNode(Node):
    """기존 CCTV·AMR 토픽을 구독해 이벤트 이력을 전송하는 노드다."""

    def __init__(self) -> None:
        super().__init__("events")
        api_url = self.declare_parameter("api_url", "http://127.0.0.1:8000/api/events").value
        address = urlsplit(api_url)
        if address.scheme not in ("http", "https") or not address.hostname:
            raise ValueError("api_url은 FastAPI의 전체 HTTP 주소여야 합니다.")

        self._video_interval = self.declare_parameter("video_interval_sec", 1.0).value
        self._telemetry_interval = self.declare_parameter("telemetry_interval_sec", 0.0).value
        if any(not isfinite(value) or value < 0 for value in (
            self._video_interval, self._telemetry_interval
        )):
            raise ValueError("수신 기록 간격은 0 이상의 유한한 초 단위 값이어야 합니다.")
        self._store_video = self.declare_parameter("store_video_bytes", False).value
        self._last_capture: dict[str, float] = {}

        known_topics = {DETECTION_TOPIC}
        for camera, topic in WEBCAM_IMAGE_TOPICS.items():
            subscribe_webcam(self, camera, on_image=partial(self._receive_image, topic))
            known_topics.add(topic)
        subscribe_detection(
            self, on_detection=partial(self._record, DETECTION_TOPIC, "std_msgs/msg/String")
        )

        for robot, topics in ROBOT_TOPICS.items():
            subscribe_robot(
                self,
                robot,
                on_image=partial(self._receive_image, topics.image),
                on_odometry=partial(self._receive_telemetry, topics.odometry, "nav_msgs/msg/Odometry"),
                on_battery=partial(self._receive_telemetry, topics.battery, "sensor_msgs/msg/BatteryState"),
            )
            known_topics.update((topics.image, topics.odometry, topics.battery))

        for topic in (END_SITUATION_REQUEST_TOPIC, END_SITUATION_RESPONSE_TOPIC):
            self.create_subscription(String, topic, partial(self._receive_json, topic), END_SITUATION_QOS)
            known_topics.add(topic)

        extra_topics = self.declare_parameter("extra_topics", "").value
        if extra_topics:
            self._register_extra_topics(extra_topics, known_topics)

        self._transport = EventTransport(api_url, self._warn)
        self.get_logger().info("ROS 이벤트를 기존 FastAPI 이벤트 저장 경로로 전송합니다.")

    def _register_extra_topics(self, specifications: str, known_topics: set[str]) -> None:
        # 발행자가 보내는 타입을 실행 인자로 명시해 불필요한 토픽까지 구독하지 않도록 한다.
        for item in specifications.split(","):
            topic, separator, type_name = map(str.strip, item.partition("="))
            if not separator or not topic.startswith("/") or not type_name:
                raise ValueError("추가 토픽은 /토픽=패키지/msg/타입 형식으로 지정합니다.")
            if topic in known_topics:
                raise ValueError(f"이미 설정된 토픽입니다: {topic}")
            message_type = get_message(type_name)
            if message_type is CompressedImage:
                callback = partial(self._receive_image, topic)
            else:
                callback = partial(self._receive_telemetry, topic, type_name)
            self.create_subscription(message_type, topic, callback, qos_profile_sensor_data)
            known_topics.add(topic)

    def _should_capture(self, topic: str, interval: float) -> bool:
        # 서버 시계가 조정돼도 수신 간격을 판단할 수 있도록 경과 시간을 사용한다.
        now = monotonic()
        last = self._last_capture.get(topic)
        if last is not None and now - last < interval:
            return False
        self._last_capture[topic] = now
        return True

    def _receive_image(self, topic: str, message: CompressedImage) -> None:
        if not self._should_capture(topic, self._video_interval):
            return
        payload = {
            "header": message_to_ordereddict(message.header),
            "format": message.format,
            "sizeBytes": len(message.data),
        }
        # 원본 보관이 필요한 환경에서만 실제 압축 데이터를 함께 전송한다.
        if self._store_video:
            payload["dataBase64"] = b64encode(bytes(message.data)).decode("ascii")
        self._record(topic, "sensor_msgs/msg/CompressedImage", payload)

    def _receive_telemetry(self, topic: str, type_name: str, message: object) -> None:
        if self._should_capture(topic, self._telemetry_interval):
            self._record(topic, type_name, message_to_ordereddict(message))

    def _receive_json(self, topic: str, message: String) -> None:
        try:
            data = json.loads(message.data)
        except (ValueError, RecursionError):
            data = None
        # 정상 요청과 응답은 검색에 사용할 수 있는 객체로 보관한다.
        payload = data if isinstance(data, dict) else {"data": message.data}
        self._record(topic, "std_msgs/msg/String", payload)

    def _record(self, topic: str, type_name: str, payload: dict) -> None:
        # 메시지에 들어 있는 ROS 시각은 보존하고 별도로 이 노드의 수신 시각을 붙인다.
        self._transport.enqueue({
            "eventId": str(uuid4()),
            "topic": topic,
            "messageType": type_name,
            "receivedAt": datetime.now(UTC).isoformat(),
            "payload": _normalize(payload),
        })

    def _warn(self, message: str) -> None:
        self.get_logger().warning(message, throttle_duration_sec=5.0)

    def close(self) -> None:
        """ROS 노드를 해제하기 전에 전송 작업을 정리한다."""
        self._transport.close()


def main(args: list[str] | None = None) -> None:
    """기존 ROS 환경에서 이벤트 구독 노드를 실행한다."""
    rclpy.init(args=args)
    node = None
    try:
        node = EventsNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.close()
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
