"""CCTV의 JSON 토픽으로 상황 종료를 요청하고 처리 결과를 받는다."""

import asyncio
import json
from typing import TypedDict
from uuid import UUID

from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String


END_SITUATION_TOPIC = "/detecting/end_situation"
END_SITUATION_RESPONSE_TOPIC = "/detecting/end_situation/response"
MAX_SITUATION_ID = (1 << 53) - 1
END_SITUATION_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=10,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.VOLATILE,
)


class EndSituationResult(TypedDict):
    request_id: str
    situation_id: int
    success: bool
    message: str


class EndSituationPendingError(Exception):
    """같은 요청 ID로 이미 CCTV 응답을 기다리는 중이다."""


class CctvClient:
    """ROS 실행기와 같은 비동기 이벤트 루프에서 요청과 응답을 연결한다."""

    def __init__(self, node: Node) -> None:
        self.pending: dict[str, tuple[int, asyncio.Future[EndSituationResult]]] = {}
        # 발행기와 응답 구독을 한 번만 등록해 요청이 들어올 때마다 재사용한다.
        self.publisher = node.create_publisher(String, END_SITUATION_TOPIC, END_SITUATION_QOS)
        self.response = node.create_subscription(
            String, END_SITUATION_RESPONSE_TOPIC, self.receive_response, END_SITUATION_QOS,
        )

    async def end_situation(
        self, situation_id: int, *, request_id: UUID, timeout: float = 3.0,
    ) -> EndSituationResult:
        """한 상황의 종료를 요청하며 제한 시간 동안 CCTV의 응답을 기다린다."""
        if type(situation_id) is not int or not 0 <= situation_id <= MAX_SITUATION_ID:
            raise ValueError("상황 ID가 CCTV JSON 규격의 정수 범위를 벗어났습니다.")
        request_key = str(request_id)
        if request_key in self.pending:
            raise EndSituationPendingError("같은 요청 ID의 종료 응답을 기다리는 중입니다.")
        if not self.publisher.get_subscription_count() or not self.response.get_publisher_count():
            raise ConnectionError("CCTV 종료 요청 및 응답 토픽이 연결되지 않았습니다.")

        # CCTV가 바로 응답해도 받을 수 있게 발행 전에 대기 항목을 등록한다.
        future = asyncio.get_running_loop().create_future()
        self.pending[request_key] = (situation_id, future)
        try:
            request_data = {"request_id": request_key, "situation_id": situation_id}
            self.publisher.publish(String(data=json.dumps(request_data)))
            return await asyncio.wait_for(future, timeout)
        finally:
            # 시간 초과나 호출 취소 뒤에 도착한 응답은 대기 중인 호출에 전달하지 않는다.
            self.pending.pop(request_key)

    def receive_response(self, message: String) -> None:
        """대기 중인 요청의 두 식별자가 모두 일치하는 응답만 전달한다."""
        try:
            data = json.loads(message.data)
        except (ValueError, RecursionError):
            return
        if not isinstance(data, dict):
            return
        request_id, situation_id = data.get("request_id"), data.get("situation_id")
        success, result_message = data.get("success"), data.get("message")
        if (
            not isinstance(request_id, str) or type(situation_id) is not int
            or type(success) is not bool or not isinstance(result_message, str)
        ):
            return
        pending = self.pending.get(request_id)
        if pending is None:
            return
        expected_id, future = pending
        if situation_id == expected_id and not future.done():
            future.set_result({
                "request_id": request_id, "situation_id": situation_id,
                "success": success, "message": result_message,
            })
