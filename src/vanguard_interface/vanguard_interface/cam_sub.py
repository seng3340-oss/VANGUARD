"""CCTV 영상과 탐지 토픽을 구독하고 탐지 수신에 따라 영상 구독을 전환한다."""

from collections.abc import Callable
from functools import partial
from math import isfinite
from time import monotonic
from types import MappingProxyType

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, qos_profile_sensor_data
from rclpy.subscription import Subscription
from rclpy.timer import Timer
from rosidl_runtime_py.utilities import get_message
from sensor_msgs.msg import CompressedImage


DETECTION_TOPIC = "/cam/detect"
DEFAULT_DETECTION_TIMEOUT_SEC = 2.0


# 회의에서 정한 웹캠 영상의 절대 토픽 이름이다.
WEBCAM_IMAGE_TOPICS = MappingProxyType({
    "cam1": "/cam1/rgb/compressed",
    "cam2": "/cam2/rgb/compressed",
})


def subscribe_webcam(
    node: Node,
    camera: str,
    *,
    on_image: Callable[[CompressedImage], None],
    image_qos: QoSProfile | int = qos_profile_sensor_data,
) -> Subscription:
    """기존 노드에 지정한 웹캠의 압축 영상 구독을 등록한다.

    camera에 cam1, cam2 또는 앞에 슬래시가 붙은 이름을 전달한다.
    on_image는 압축 영상 메시지를 하나씩 받는 콜백이다.
    image_qos의 기본값은 센서 데이터용 프로필이며, 웹캠 발행 설정에 맞춰
    통신 품질 프로필이나 메시지 보관 깊이를 지정할 수 있다.

    반환되는 객체는 구독을 관리하는 데 사용한다. 실제 영상은 기존 노드가
    실행되는 동안 on_image로 전달된다. 지원하지 않는 웹캠 이름에는
    ValueError가 발생한다.
    """
    # 슬래시 유무와 관계없이 같은 웹캠을 선택한다.
    topic = WEBCAM_IMAGE_TOPICS.get(camera.removeprefix("/"))
    if topic is None:
        raise ValueError(f"지원하지 않는 웹캠 이름입니다: {camera!r}. cam1 또는 cam2를 사용하세요.")
    return node.create_subscription(CompressedImage, topic, on_image, image_qos)


def subscribe_detection(
    node: Node,
    message_type: type,
    *,
    on_detection: Callable[[object], None],
    detection_qos: QoSProfile | int = qos_profile_sensor_data,
) -> Subscription:
    """기존 노드에서 CCTV가 발행하는 탐지 메시지를 직접 구독한다.

    발행자가 사용하는 메시지 클래스를 message_type에 전달한다.
    수신한 메시지 객체는 기존 타입과 내용 그대로 on_detection에 전달된다.
    이 함수는 AMR에서 탐지 메시지만 받을 때도 사용할 수 있다.
    """
    return node.create_subscription(message_type, DETECTION_TOPIC, on_detection, detection_qos)


def discover_detection_subscription(
    node: Node,
    *,
    on_detection: Callable[[object], None],
    detection_qos: QoSProfile | int = qos_profile_sensor_data,
) -> Subscription | None:
    """CCTV 발행자가 공개한 메시지 타입으로 탐지 구독을 등록한다."""
    topic = node.resolve_topic_name(DETECTION_TOPIC)
    types = {publisher.topic_type for publisher in node.get_publishers_info_by_topic(topic)}
    if not types:
        return None
    if len(types) != 1:
        node.get_logger().warning(
            f"{topic}에 서로 다른 메시지 타입이 발행되고 있습니다.",
            throttle_duration_sec=5.0,
        )
        return None

    type_name = next(iter(types))
    try:
        return subscribe_detection(
            node, get_message(type_name), on_detection=on_detection, detection_qos=detection_qos
        )
    except Exception as error:
        node.get_logger().warning(
            f"{topic}에서 {type_name} 구독을 등록할 수 없습니다: {error}",
            throttle_duration_sec=5.0,
        )
        return None


class DetectionAwareWebcams:
    """평상시 두 웹캠을 구독하고, 탐지 메시지를 수신하는 동안 영상 구독을 해제한다.

    전달받은 노드에 모든 구독을 등록한다. 탐지 메시지가 연속으로 들어오면
    마지막 수신 시각을 갱신하고, 지정한 시간 동안 메시지가 없으면 두 영상
    구독을 복구한다. 탐지 구독은 유지되어 다음 탐지도 같은 방식으로 처리한다.

    탐지 메시지의 타입을 지정하지 않으면 발행 노드가 알리는 타입을 사용한다.
    메시지 내용과 관계없이 수신 자체를 탐지 신호로 해석하므로 발행 측은
    탐지 상태를 유지하는 동안에만 메시지를 보내야 한다.

    on_detection을 등록하면 영상 구독을 해제한 뒤 수신한 탐지 메시지를
    같은 노드의 처리 함수에 그대로 전달한다.
    """

    def __init__(
        self,
        node: Node,
        *,
        on_cam1_image: Callable[[CompressedImage], None],
        on_cam2_image: Callable[[CompressedImage], None],
        on_detection: Callable[[object], None] | None = None,
        detection_timeout_sec: float = DEFAULT_DETECTION_TIMEOUT_SEC,
        detection_msg_type: type | None = None,
        image_qos: QoSProfile | int = qos_profile_sensor_data,
        detection_qos: QoSProfile | int = qos_profile_sensor_data,
    ) -> None:
        if not isfinite(detection_timeout_sec) or detection_timeout_sec <= 0:
            raise ValueError("탐지 수신 대기 시간은 유한한 양수여야 합니다.")

        self._node = node
        self._image_callbacks = {"cam1": on_cam1_image, "cam2": on_cam2_image}
        self._detection_callback = on_detection
        self._image_qos = image_qos
        self._detection_qos = detection_qos
        self._detection_timeout_sec = detection_timeout_sec
        self._last_detection: float | None = None
        self._webcams: list[Subscription] = []
        self._detection: Subscription | None = None
        self._timer: Timer | None = None
        self._closed = False

        try:
            self._subscribe_webcams()
            if detection_msg_type is not None:
                self._subscribe_detection(detection_msg_type)

            # 수신 중단 기준은 시뮬레이션 시간 대신 실제 경과 시간으로 확인한다.
            self._timer = node.create_timer(
                0.1, self._check_detection, clock=Clock(clock_type=ClockType.STEADY_TIME)
            )
        except Exception:
            self.close()
            raise

    def close(self) -> None:
        """이 객체가 등록한 타이머와 구독을 해제한다.

        외부 스레드에서 호출할 경우 노드의 콜백 실행을 먼저 멈춘다.
        """
        self._closed = True
        if self._timer is not None:
            self._node.destroy_timer(self._timer)
            self._timer = None
        if self._detection is not None:
            self._node.destroy_subscription(self._detection)
            self._detection = None
        self._unsubscribe_webcams()

    def _subscribe_webcams(self) -> None:
        # 영상 구독 둘 중 하나가 실패하면 먼저 등록한 구독도 정리한다.
        try:
            for camera, callback in self._image_callbacks.items():
                self._webcams.append(
                    subscribe_webcam(self._node, camera, on_image=callback, image_qos=self._image_qos)
                )
        except Exception:
            self._unsubscribe_webcams()
            raise

    def _unsubscribe_webcams(self) -> None:
        for subscription in self._webcams:
            self._node.destroy_subscription(subscription)
        self._webcams.clear()

    def _subscribe_detection(self, message_type: type) -> None:
        self._detection = subscribe_detection(
            self._node,
            message_type,
            on_detection=self._on_detection,
            detection_qos=self._detection_qos,
        )

    def _on_detection(self, message: object) -> None:
        if self._closed:
            return
        # 반복 탐지 메시지는 유효 시간을 연장한다. 이미 해제한 영상 구독은 목록이 비어 있다.
        self._last_detection = monotonic()
        self._unsubscribe_webcams()
        if self._detection_callback is not None:
            self._detection_callback(message)

    def _check_detection(self) -> None:
        if self._closed:
            return
        if self._detection is None:
            self._detection = discover_detection_subscription(
                self._node, on_detection=self._on_detection, detection_qos=self._detection_qos
            )
        if self._last_detection is None:
            return
        if monotonic() - self._last_detection < self._detection_timeout_sec:
            return

        # 두 영상 구독의 등록이 끝난 뒤 마지막 탐지 기록을 지워 중복 등록을 막는다.
        try:
            self._subscribe_webcams()
        except Exception as error:
            self._node.get_logger().warning(
                f"평상시 영상 구독을 다시 등록할 수 없습니다: {error}",
                throttle_duration_sec=5.0,
            )
        else:
            self._last_detection = None


class CameraSubscriber(Node):
    """두 CCTV 영상과 탐지 토픽을 독립 실행 노드에서 구독한다."""

    def __init__(self) -> None:
        super().__init__("cam_sub")
        self.latest_images: dict[str, CompressedImage] = {}
        self.latest_detection: object | None = None

        # 탐지 메시지 타입을 지정하면 발행자가 나타나기 전에 구독을 등록할 수 있다.
        timeout = self.declare_parameter("detection_timeout_sec", DEFAULT_DETECTION_TIMEOUT_SEC)
        message_type = self.declare_parameter("detection_msg_type", "").value
        self.webcams = DetectionAwareWebcams(
            self,
            on_cam1_image=partial(self.image_callback, "cam1"),
            on_cam2_image=partial(self.image_callback, "cam2"),
            on_detection=self.detection_callback,
            detection_timeout_sec=timeout.value,
            detection_msg_type=get_message(message_type) if message_type else None,
        )

    def image_callback(self, camera: str, message: CompressedImage) -> None:
        """카메라별로 최신 압축 영상을 보관한다."""
        if camera not in self.latest_images:
            self.get_logger().info(f"{WEBCAM_IMAGE_TOPICS[camera]} 첫 영상을 수신했습니다.")
        self.latest_images[camera] = message

    def detection_callback(self, message: object) -> None:
        """CCTV가 보낸 최신 탐지 메시지를 원래 타입 그대로 보관한다."""
        if self.latest_detection is None:
            self.get_logger().info(f"{DETECTION_TOPIC} 첫 탐지 메시지를 수신했습니다.")
        self.latest_detection = message


def main(args: list[str] | None = None) -> None:
    """ROS 2를 초기화하고 카메라 노드를 실행한 뒤 정리한다."""
    rclpy.init(args=args)
    node = None
    try:
        node = CameraSubscriber()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.webcams.close()
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
