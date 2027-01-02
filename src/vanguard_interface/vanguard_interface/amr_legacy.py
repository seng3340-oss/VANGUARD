"""String 토픽으로만 명령을 받는 구형 관제 장비용 클라이언트."""

import json

from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String


# 구형 장비가 요청 번호를 응답에 그대로 돌려주므로 장비가 갱신되는 동안에도
# 같은 화면에서 온 두 요청의 결과가 섞이지 않게 콜백을 분리할 수 있다.
COMMAND_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST, depth=10,
    reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE,
)


class LegacyCommandClient:
    """구형 순찰·정지 명령에서만 쓰는 기존 UUID 요청·응답 토픽 한 쌍이다."""

    def __init__(self, node, topic):
        self.wait = {}
        self.sub = node.create_subscription(String, topic + "/response", self.receive, COMMAND_QOS)
        self.pub = node.create_publisher(String, topic, COMMAND_QOS)

    def ready(self):
        return self.pub.get_subscription_count() > 0 and self.sub.get_publisher_count() > 0

    def send(self, callback, request_id):
        self.wait[request_id] = callback
        self.pub.publish(String(data=json.dumps({"request_id": request_id})))

    def receive(self, message):
        try:
            data = json.loads(message.data)
        except (ValueError, RecursionError):
            return
        if not isinstance(data, dict) or type(data.get("success")) is not bool:
            return
        identifier = data.get("request_id")
        if isinstance(identifier, str) and identifier in self.wait:
            self.wait.pop(identifier)(data["success"], str(data.get("message", "")))
