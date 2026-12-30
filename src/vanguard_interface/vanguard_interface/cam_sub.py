"""CCTV 영상과 탐지 상태를 계속 구독한다."""

from collections.abc import Callable
from functools import partial
from types import MappingProxyType

import rclpy
from detecting_interfaces.msg import ThreatTrackArray
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.subscription import Subscription
from sensor_msgs.msg import CompressedImage


DETECTION_TOPIC = "/cam/detect"
WEBCAM_IMAGE_TOPICS = MappingProxyType({
    "cam1": "/cam1/rgb/compressed",
    "cam2": "/cam2/rgb/compressed",
})

# 영상은 최신 프레임만 보관하고, 탐지 상태는 신뢰성 전송으로 받는다.
WEBCAM_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.VOLATILE,
)
DETECTION_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.VOLATILE,
)


def subscribe_webcam(
    node: Node,
    camera: str,
    *,
    on_image: Callable[[CompressedImage], None],
    image_qos: QoSProfile | int = WEBCAM_QOS,
) -> Subscription:
    """지정한 카메라의 압축 영상 구독을 기존 노드에 등록한다."""
    # 이름 앞에 슬래시를 붙여도 같은 카메라 토픽을 선택한다.
    topic = WEBCAM_IMAGE_TOPICS.get(camera.removeprefix("/"))
    if topic is None:
        raise ValueError(f"지원하지 않는 웹캠 이름입니다: {camera!r}. cam1 또는 cam2를 사용하세요.")
    return node.create_subscription(CompressedImage, topic, on_image, image_qos)


def subscribe_detection(
    node: Node,
    message_type: type[ThreatTrackArray] = ThreatTrackArray,
    *,
    on_detection: Callable[[ThreatTrackArray], None],
    detection_qos: QoSProfile | int = DETECTION_QOS,
) -> Subscription:
    """CCTV의 탐지 배열을 기존 노드에서 직접 받도록 등록한다."""
    return node.create_subscription(message_type, DETECTION_TOPIC, on_detection, detection_qos)


class DetectionAwareWebcams:
    """두 영상 구독과 탐지 상태 구독을 기존 노드에 함께 등록한다.

    영상과 탐지 구독의 수명은 서로 독립적이다. 상황 중에도 영상 프레임을
    계속 받고, 상황 상태는 지정한 탐지 콜백에 별도로 전달한다.
    """

    def __init__(
        self,
        node: Node,
        *,
        on_cam1_image: Callable[[CompressedImage], None],
        on_cam2_image: Callable[[CompressedImage], None],
        on_detection: Callable[[ThreatTrackArray], None] | None = None,
        image_qos: QoSProfile | int = WEBCAM_QOS,
        detection_qos: QoSProfile | int = DETECTION_QOS,
    ) -> None:
        self._node = node
        self._subscriptions: list[Subscription] = []

        try:
            for camera, callback in (("cam1", on_cam1_image), ("cam2", on_cam2_image)):
                self._subscriptions.append(
                    subscribe_webcam(node, camera, on_image=callback, image_qos=image_qos)
                )
            if on_detection is not None:
                self._subscriptions.append(
                    subscribe_detection(node, on_detection=on_detection, detection_qos=detection_qos)
                )
        except Exception:
            # 일부 등록에 실패했을 때 이미 생성한 구독도 해제한다.
            self.close()
            raise

    def close(self) -> None:
        """이 객체가 등록한 구독을 기존 노드에서 해제한다."""
        for subscription in self._subscriptions:
            self._node.destroy_subscription(subscription)
        self._subscriptions.clear()


class CameraSubscriber(Node):
    """두 CCTV의 영상과 상황 상태를 받는 독립 실행 노드다."""

    def __init__(self) -> None:
        super().__init__("cam_sub")
        self.latest_images: dict[str, CompressedImage] = {}
        self.latest_detection: ThreatTrackArray | None = None
        self.webcams = DetectionAwareWebcams(
            self,
            on_cam1_image=partial(self.image_callback, "cam1"),
            on_cam2_image=partial(self.image_callback, "cam2"),
            on_detection=self.detection_callback,
        )

    def image_callback(self, camera: str, message: CompressedImage) -> None:
        """각 CCTV의 최신 압축 영상을 보관한다."""
        if camera not in self.latest_images:
            self.get_logger().info(f"{WEBCAM_IMAGE_TOPICS[camera]} 첫 영상을 수신했습니다.")
        self.latest_images[camera] = message

    def detection_callback(self, message: ThreatTrackArray) -> None:
        """상황 상태 원본을 보관하고 영상 콜백은 계속 실행한다."""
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
