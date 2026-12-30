"""터틀봇 데이터와 웹캠 영상을 기존 ROS 2 노드에서 구독한다.

호출하는 코드가 노드를 생성하고 실행 및 종료를 담당한다. 이 모듈은 전달받은
노드에 구독만 등록하므로 기존 장비 노드의 발행 설정을 바꿀 필요가 없다.
"""

from collections.abc import Callable
from dataclasses import dataclass
from types import MappingProxyType

from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, qos_profile_sensor_data
from rclpy.subscription import Subscription
from sensor_msgs.msg import BatteryState, CompressedImage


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
