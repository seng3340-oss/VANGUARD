"""문자열 토픽으로 CCTV에 종료를 요청하고 대응하는 응답을 받는다."""

from concurrent.futures import Future, InvalidStateError
from dataclasses import dataclass
from functools import partial
import json
from threading import Lock
from uuid import uuid4

from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from .cctv_protocol import (
    EndSituationResponse,
    decode_end_response,
    validate_request_id,
    validate_situation_id,
)


END_SITUATION_REQUEST_TOPIC = "/detecting/end_situation"
END_SITUATION_RESPONSE_TOPIC = "/detecting/end_situation/response"

# 요청과 응답은 둘 다 최신 10건을 유지하는 신뢰성 전송을 사용한다.
END_SITUATION_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=10,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.VOLATILE,
)


@dataclass(frozen=True)
class PendingEndSituation:
    """한 종료 요청의 식별자와 응답을 기다리는 객체를 담는다."""

    request_id: str
    situation_id: int
    future: Future[EndSituationResponse]


class EndSituationClient:
    """기존 노드에 종료 요청 발행자와 응답 구독자를 등록한다."""

    def __init__(self, node: Node) -> None:
        self._node = node
        self._pending: dict[str, PendingEndSituation] = {}
        self._lock = Lock()

        # 요청을 보낼 수 있게 하기 전에 응답을 받는 구독부터 등록한다.
        self._response_subscription = node.create_subscription(
            String, END_SITUATION_RESPONSE_TOPIC, self._handle_response, END_SITUATION_QOS
        )
        try:
            self._request_publisher = node.create_publisher(
                String, END_SITUATION_REQUEST_TOPIC, END_SITUATION_QOS
            )
        except Exception:
            node.destroy_subscription(self._response_subscription)
            raise

    def request_end(
        self, situation_id: int, *, request_id: str | None = None
    ) -> PendingEndSituation:
        """종료 요청을 발행하고 일치하는 응답을 기다릴 객체를 반환한다.

        최초 호출에는 새 UUID를 사용한다. 응답 대기가 끝나도 응답을 받지
        못했다면 같은 상황 ID와 반환된 요청 ID로 다시 호출할 수 있다.
        대기가 끝났다는 이유로 성공 결과를 만들지 않는다.
        """
        situation_id = validate_situation_id(situation_id)
        request_id = str(uuid4()) if request_id is None else validate_request_id(request_id)
        payload = json.dumps(
            {"request_id": request_id, "situation_id": situation_id},
            ensure_ascii=False,
            allow_nan=False,
        )

        # 요청을 먼저 등록해 응답이 빠르게 도착해도 두 식별자를 대조할 수 있게 한다.
        with self._lock:
            pending = self._pending.get(request_id)
            if pending is not None and pending.situation_id != situation_id:
                raise ValueError("같은 request_id를 다른 situation_id에 사용할 수 없습니다.")
            is_new = pending is None or pending.future.cancelled()
            if is_new:
                pending = PendingEndSituation(request_id, situation_id, Future())
                self._pending[request_id] = pending
            try:
                self._request_publisher.publish(String(data=payload))
            except Exception:
                if is_new:
                    del self._pending[request_id]
                raise

        if is_new:
            # 호출자가 대기를 취소하면 해당 요청만 대기 목록에서 제거한다.
            pending.future.add_done_callback(partial(self._forget, pending))
        return pending

    def _forget(self, pending: PendingEndSituation, _future: Future) -> None:
        with self._lock:
            if self._pending.get(pending.request_id) is pending:
                del self._pending[pending.request_id]

    def _handle_response(self, message: String) -> None:
        """요청 ID와 상황 ID가 모두 일치할 때만 응답을 전달한다."""
        try:
            response = decode_end_response(message.data)
        except ValueError as error:
            self._node.get_logger().warning(f"잘못된 종료 응답을 건너뜁니다: {error}")
            return

        with self._lock:
            pending = self._pending.get(response["request_id"])
            if pending is None or pending.situation_id != response["situation_id"]:
                return
            del self._pending[pending.request_id]

        # 응답에 적힌 성공 또는 실패를 그대로 돌려주고 중복 응답은 건너뛴다.
        try:
            pending.future.set_result(response)
        except InvalidStateError:
            # 응답을 처리하는 사이 호출자가 대기를 취소할 수 있다.
            pass
