"""관제 노드에서 CCTV 상황 발생 서비스와 기존 JSON 상황 종료 명령을 호출한다."""
import asyncio
import json
from typing import TypedDict
from uuid import UUID

from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from vanguard_interface.srv import StartSituation


START_SITUATION_SERVICE = "/detecting/start_situation"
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
        # ROS 2 서비스의 요청·응답은 DDS가 자체적으로 연결한다. 기존 JSON 종료 명령은
        # 같은 토픽으로 여러 클라이언트가 응답을 받아야 하므로 아래 pending 표를 그대로 쓴다.
        self.start_client = node.create_client(StartSituation, START_SITUATION_SERVICE)
        self.pending: dict[str, tuple[int, asyncio.Future[EndSituationResult]]] = {}
        # 발행기와 응답 구독을 한 번만 등록해 요청이 들어올 때마다 재사용한다.
        self.publisher = node.create_publisher(String, END_SITUATION_TOPIC, END_SITUATION_QOS)
        self.response = node.create_subscription(
            String, END_SITUATION_RESPONSE_TOPIC, self.receive_response, END_SITUATION_QOS,
        )

    async def start_situation(self, situation_id: int, *, timeout: float = 3.0) -> dict:
        """CCTV에 상황 발생을 요청하고 발행 정지 시점의 지도 좌표를 반환한다."""
        if type(situation_id) is not int or not 0 <= situation_id <= MAX_SITUATION_ID:
            raise ValueError("상황 ID가 CCTV JSON 규격의 정수 범위를 벗어났습니다.")
        if not self.start_client.service_is_ready():
            raise ConnectionError("CCTV 상황 발생 서비스를 찾을 수 없습니다.")

        # FastAPI와 ROS 실행기가 같은 스레드를 사용한다. 동기 호출로 기다리면 서비스의
        # 응답 콜백이 실행될 수 없으므로 rclpy Future를 asyncio Future로 연결한다.
        loop = asyncio.get_running_loop()
        future = loop.create_future()
        pending = self.start_client.call_async(StartSituation.Request(situation_id=situation_id))

        def complete(done):
            # 제한 시간을 넘긴 응답은 다음 클릭에 전달하지 않는다. 타임아웃 직전에
            # CCTV가 이미 처리했다면 같은 상황 ID로 다시 호출해 최초 응답을 복구할 수 있다.
            if future.done():
                return
            try:
                response = done.result()
            except Exception as error:
                future.set_exception(ConnectionError(f"CCTV 서비스 응답 오류 ({type(error).__name__})"))
            else:
                future.set_result(response)

        # 다른 노드가 별도 ROS 스레드에서 이 클라이언트를 재사용할 때도 asyncio Future는
        # 생성한 이벤트 루프에서만 변경한다. 취소·시간 초과 확인도 같은 루프 안에서 수행한다.
        pending.add_done_callback(lambda done: loop.call_soon_threadsafe(complete, done))
        try:
            response = await asyncio.wait_for(future, timeout)
        finally:
            if not pending.done():
                pending.cancel()
        # StartSituation 응답의 situation은 관제와 CCTV가 공유하는 Situation.msg다.
        # DB와 HTTP에서는 기존 필드 구조를 사용하므로 ROS 메시지는 여기서 한 번만 풀어 준다.
        situation = response.situation
        if situation.situation_id != situation_id:
            raise ConnectionError("CCTV 응답의 상황 ID가 요청과 다릅니다.")

        # 실패한 서비스의 PointStamped 기본값도 (0, 0, 0)이다. 좌표가 원점인 성공
        # 응답과 구분하기 위해 실패하면 위치 객체 자체를 null로 전달한다.
        position = None
        if response.success:
            point = situation.position.point
            header = situation.position.header
            position = {
                "frame_id": header.frame_id,
                "stamp": {"sec": header.stamp.sec, "nanosec": header.stamp.nanosec},
                "x": point.x, "y": point.y, "z": point.z,
            }
        return {
            "situation_id": situation_id, "success": response.success,
            "message": response.message, "position": position,
        }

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
