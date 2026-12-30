"""기존 ROS 2 노드에서 상황 상태를 발행하고 탐지 알림에 응답한다.

상황 시작과 종료를 판단하는 코드는 발행 객체를 명시적으로 호출한다.
탐지 알림 서비스는 요청이 도착했다는 응답을 보내는 역할을 한다.
"""


from rclpy.node import Node
from rclpy.qos import QoSProfile
from rclpy.service import Service
from std_msgs.msg import Bool
from std_srvs.srv import Trigger


# 호출하는 노드의 네임스페이스와 관계없이 팀에서 같은 이름으로 연결할 수 있다.
SITUATION_ACTIVE_TOPIC = "/situation/active"
DETECTION_ACK_SERVICE = "/situation/detection_ack"


class SituationPublisher:
    """상황 시작과 종료를 공용 토픽에 발행한다.

    호출부가 이미 생성한 노드를 전달한다. 발행자는 그 노드에 등록되고,
    노드의 실행 및 종료는 호출부가 관리한다. 기본 통신 품질 설정은
    메시지 보관 깊이 10이며 AMR 구독 설정에 맞춰 변경할 수 있다.
    """

    def __init__(self, node: Node, *, qos: QoSProfile | int = 10) -> None:
        # 발행자를 한 번 등록하고 이후 시작과 종료 메시지에 함께 사용한다.
        self._publisher = node.create_publisher(Bool, SITUATION_ACTIVE_TOPIC, qos)

    def start(self) -> None:
        """호출부에서 상황 시작을 결정한 시점에 참 값을 보낸다."""
        self._publisher.publish(Bool(data=True))

    def end(self) -> None:
        """호출부에서 상황 종료를 결정한 시점에 거짓 값을 보낸다."""
        self._publisher.publish(Bool(data=False))


def create_detection_ack_service(
    node: Node,
    *,
    service_name: str = DETECTION_ACK_SERVICE,
) -> Service:
    """탐지 알림을 받으면 같은 요청에 수신 확인을 돌려주는 서비스를 등록한다.

    요청 데이터가 비어 있는 표준 호출 형식을 사용한다. 탐지 코드가 서비스를
    호출하면 성공 여부와 수신 확인 문구가 응답으로 돌아간다. 호출부는
    반환된 서비스 객체를 보관해 필요한 경우 기존 노드에서 등록을 해제할 수 있다.
    """

    def acknowledge_detection(
        _request: Trigger.Request,
        response: Trigger.Response,
    ) -> Trigger.Response:
        # 성공 응답은 이 노드가 서비스 요청을 수신했다는 뜻이다.
        response.success = True
        response.message = "탐지 알림을 수신했습니다."
        return response

    return node.create_service(Trigger, service_name, acknowledge_detection)
