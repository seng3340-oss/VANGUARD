"""설정된 CCTV의 압축 영상을 구독한다."""

import os
from collections.abc import Callable
from functools import partial
from types import MappingProxyType

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.subscription import Subscription
from sensor_msgs.msg import CompressedImage


def webcam_image_topics(count: int) -> dict[str, str]:
    """영상 패킷의 채널 번호 한 바이트 중 두 자리는 AMR 영상에 사용한다."""
    if not 0 <= count <= 254:
        raise ValueError("VANGUARD_CCTV_COUNT는 0부터 254 사이의 정수여야 합니다.")
    return {f"cam{i}": f"/cam{i}/rgb/compressed" for i in range(1, count + 1)}


WEBCAM_IMAGE_TOPICS = MappingProxyType(webcam_image_topics(int(os.getenv("VANGUARD_CCTV_COUNT", "2"))))

# CCTV 발행 규격에 맞춰 카메라별 최신 영상 한 건을 유지한다.
WEBCAM_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.VOLATILE,
)


def subscribe_webcam(
    node: Node,
    camera: str,
    *,
    on_image: Callable[[CompressedImage], None],
    image_qos: QoSProfile | int = WEBCAM_QOS,
) -> Subscription:
    """지정한 카메라의 압축 영상을 기존 노드에서 구독한다."""
    # 이름 앞에 슬래시를 붙여도 같은 카메라 토픽을 선택한다.
    topic = WEBCAM_IMAGE_TOPICS.get(camera.removeprefix("/"))
    if topic is None:
        raise ValueError(f"지원하지 않는 웹캠 이름입니다: {camera!r}. VANGUARD_CCTV_COUNT 설정을 확인하세요.")
    return node.create_subscription(CompressedImage, topic, on_image, image_qos)


class CameraSubscriber(Node):
    """설정된 CCTV의 최신 영상을 보관하는 독립 실행 노드다."""

    def __init__(self) -> None:
        super().__init__("cam_sub")
        self.latest_images: dict[str, CompressedImage] = {}
        for camera in WEBCAM_IMAGE_TOPICS:
            subscribe_webcam(self, camera, on_image=partial(self.image_callback, camera))

    def image_callback(self, camera: str, message: CompressedImage) -> None:
        """카메라별 압축 영상을 분리해서 보관한다."""
        if camera not in self.latest_images:
            self.get_logger().info(f"{WEBCAM_IMAGE_TOPICS[camera]} 첫 영상을 수신했습니다.")
        self.latest_images[camera] = message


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
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
