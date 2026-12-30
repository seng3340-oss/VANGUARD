"""두 터틀봇의 장비 데이터와 CCTV 탐지 메시지를 구독한다."""

from collections.abc import Callable
from dataclasses import dataclass
from functools import partial
from types import MappingProxyType

import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, qos_profile_sensor_data
from rclpy.subscription import Subscription
from sensor_msgs.msg import BatteryState, CompressedImage

from vanguard_interface.cam_sub import DETECTION_TOPIC, subscribe_detection
from vanguard_interface.cctv_protocol import LOST, DetectionSnapshot, DetectionTrack
from vanguard_interface.task_client import EndSituationClient, PendingEndSituation


@dataclass(frozen=True)
class RobotTopics:
    """실기기 목록에서 확인한 로봇 한 대의 절대 토픽 이름을 보관한다."""

    # 관제나 수신 확인에 사용할 압축 컬러 영상 토픽이다.
    image: str
    # 위치와 속도를 담는 오도메트리 토픽이다. 위치의 기준은 메시지의 좌표계에서 확인한다.
    odometry: str
    # 배터리 상태 토픽이다. 잔량 값은 0부터 1까지이며 측정되지 않으면 NaN일 수 있다.
    battery: str


# 노드의 네임스페이스와 관계없이 실제 장비 토픽을 찾도록 절대 이름을 사용한다.
# 공유 목록이 실행 중에 실수로 바뀌지 않도록 읽기 전용으로 공개한다.
ROBOT_TOPICS = MappingProxyType({
    "robot2": RobotTopics(
        image="/robot2/oakd/rgb/image_raw/compressed",
        odometry="/robot2/odom",
        battery="/robot2/battery_state",
    ),
    "robot8": RobotTopics(
        image="/robot8/oakd/rgb/image_raw/compressed",
        odometry="/robot8/odom",
        battery="/robot8/battery_state",
    ),
})


def subscribe_robot(
    node: Node,
    robot: str,
    *,
    on_image: Callable[[CompressedImage], None] | None = None,
    on_odometry: Callable[[Odometry], None] | None = None,
    on_battery: Callable[[BatteryState], None] | None = None,
    image_qos: QoSProfile | int = qos_profile_sensor_data,
    odometry_qos: QoSProfile | int = qos_profile_sensor_data,
    battery_qos: QoSProfile | int = qos_profile_sensor_data,
) -> tuple[Subscription, ...]:
    """지정한 로봇에서 콜백이 전달된 데이터만 구독한다.

    인자
        node는 구독을 소유하는 기존 ROS 2 노드이다. 이 노드가 실행 중일 때
        수신된 메시지가 콜백으로 전달된다.
        robot에는 robot2, robot8 또는 앞에 슬래시가 붙은 이름을 전달한다.
        on_image, on_odometry, on_battery는 각 메시지를 하나씩 받는 함수이다.
        인자를 생략하거나 None을 전달하면 해당 데이터의 구독은 등록되지 않는다.
        각 QoS 인자로는 통신 품질 프로필이나 메시지 보관 깊이를 전달할 수 있다.
        기본값은 센서 데이터용 프로필이며 실기기의 발행 설정에 맞춰 조정할 수 있다.

    반환값
        생성된 구독 객체를 영상, 오도메트리, 배터리 순서로 반환한다.
        생략된 항목은 포함하지 않으며, 모두 생략하면 빈 튜플을 반환한다.
        구독을 개별 해제하려면 반환된 객체를 기존 노드에 전달한다.

    예외
        지원하지 않는 로봇 이름에는 ValueError가 발생한다.
        등록 도중 오류가 나면 이 호출에서 이미 등록한 구독을 해제하고 오류를 전달한다.
    """
    # 두 표기 방식이 같은 로봇 목록 항목을 가리키도록 선행 슬래시를 제거한다.
    robot_name = robot.removeprefix("/")
    if robot_name not in ROBOT_TOPICS:
        raise ValueError(f"Unknown robot {robot!r}. Expected robot2 or robot8.")
    topics = ROBOT_TOPICS[robot_name]

    # 메시지 타입, 토픽 이름, 콜백, 통신 품질 설정을 데이터 종류별로 묶어 등록한다.
    subscriptions: list[Subscription] = []
    try:
        for message_type, topic, callback, qos in (
            (CompressedImage, topics.image, on_image, image_qos),
            (Odometry, topics.odometry, on_odometry, odometry_qos),
            (BatteryState, topics.battery, on_battery, battery_qos),
        ):
            if callback is not None:
                subscriptions.append(node.create_subscription(message_type, topic, callback, qos))
    except Exception:
        # 일부 구독만 남으면 재시도할 때 같은 데이터를 중복 수신할 수 있다.
        for subscription in subscriptions:
            node.destroy_subscription(subscription)
        raise

    return tuple(subscriptions)


class AmrSubscriber(Node):
    """두 로봇의 최신 데이터와 CCTV 탐지 원본을 받는 독립 실행 노드다."""

    def __init__(self) -> None:
        super().__init__("amr_sub")
        self.latest_images: dict[str, CompressedImage] = {}
        self.latest_odometry: dict[str, Odometry] = {}
        self.latest_battery: dict[str, BatteryState] = {}
        self.latest_detection: DetectionSnapshot | None = None
        self._end_situation_client = EndSituationClient(self)

        # 각 콜백에 로봇 이름을 연결해서 robot2와 robot8의 값을 따로 보관한다.
        for robot in ROBOT_TOPICS:
            subscribe_robot(
                self,
                robot,
                on_image=partial(self.image_callback, robot),
                on_odometry=partial(self.odometry_callback, robot),
                on_battery=partial(self.battery_callback, robot),
            )

        subscribe_detection(self, on_detection=self.detection_callback)

    def end_situation(
        self, situation_id: int, *, request_id: str | None = None
    ) -> PendingEndSituation:
        """상황 종료 요청을 발행하고 두 식별자가 일치하는 응답을 기다린다."""
        return self._end_situation_client.request_end(situation_id, request_id=request_id)

    @property
    def valid_tracks(self) -> tuple[DetectionTrack, ...]:
        """최신 배열에서 유효한 현재 위치를 가진 항목을 반환한다."""
        if self.latest_detection is None:
            return ()
        # 추적 상실이나 위치 미확인 항목의 상태는 원본 배열에서 계속 확인할 수 있다.
        return tuple(
            track for track in self.latest_detection["tracks"]
            if track["position_valid"] and track["tracking_state"] != LOST
        )

    def image_callback(self, robot: str, message: CompressedImage) -> None:
        """로봇별 최신 압축 영상을 저장한다."""
        if robot not in self.latest_images:
            self.get_logger().info(f"{ROBOT_TOPICS[robot].image} 첫 영상을 수신했습니다.")
        self.latest_images[robot] = message

    def odometry_callback(self, robot: str, message: Odometry) -> None:
        """로봇별 최신 오도메트리 메시지를 원래 좌표계 정보와 함께 저장한다."""
        if robot not in self.latest_odometry:
            self.get_logger().info(f"{ROBOT_TOPICS[robot].odometry} 첫 메시지를 수신했습니다.")
        self.latest_odometry[robot] = message

    def battery_callback(self, robot: str, message: BatteryState) -> None:
        """로봇별 최신 배터리 상태를 저장한다."""
        if robot not in self.latest_battery:
            self.get_logger().info(f"{ROBOT_TOPICS[robot].battery} 첫 메시지를 수신했습니다.")
        self.latest_battery[robot] = message

    def detection_callback(self, message: DetectionSnapshot) -> None:
        """검증된 탐지 상태를 저장한다. 미수신을 종료로 처리하지 않는다."""
        if self.latest_detection is None:
            self.get_logger().info(f"{DETECTION_TOPIC} 첫 탐지 메시지를 수신했습니다.")
        self.latest_detection = message


def main(args: list[str] | None = None) -> None:
    """ROS 2를 초기화하고 AMR 구독 노드를 실행한 뒤 정리한다."""
    rclpy.init(args=args)
    node = None
    try:
        node = AmrSubscriber()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
