"""Task 노드에서 CCTV 쪽으로 상황 종료를 요청한다."""

from detecting_interfaces.srv import EndSituation
from rclpy.node import Node
from rclpy.task import Future


END_SITUATION_SERVICE = "/detecting/end_situation"


class EndSituationClient:
    """넘겨받은 노드에 상황 종료 서비스 클라이언트를 등록한다."""

    def __init__(self, node: Node) -> None:
        # 절대 서비스 이름과 표준 서비스 통신 설정을 사용한다.
        self._client = node.create_client(EndSituation, END_SITUATION_SERVICE)

    def request_end(self, situation_id: int) -> Future:
        """호출자가 선택한 상황 ID를 비동기로 보내고 응답 객체를 반환한다.

        호출 노드가 실행 중이면 나중에 응답이 도착한다. 호출하는 코드는
        응답의 success와 message를 읽어 종료 성공 여부와 사유를 확인한다.
        """
        if not self._client.service_is_ready():
            raise RuntimeError(f"서비스 서버를 찾을 수 없습니다: {END_SITUATION_SERVICE}")

        # 탐지 메시지의 상황 ID를 요청에 그대로 사용한다.
        return self._client.call_async(EndSituation.Request(situation_id=situation_id))
