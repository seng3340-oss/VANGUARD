"""AMR 명령에 사용하는 ROS 2 서비스 이름, 자료형, 비동기 호출을 관리한다."""

from collections import OrderedDict
from math import isfinite
from uuid import uuid4

from std_srvs.srv import Trigger

from swat_interfaces.srv import DeclareEmergency


# 서버의 create_service와 이름과 타입이 모두 일치해야 DDS가 같은 서비스로 연결한다.
# 순찰과 정지는 좌표가 없는 Trigger다. 좌표 명령만 원본 DeclareEmergency를 사용한다.
START_PATROL = "/swat/start_patrol"
DECLARE_EMERGENCY = "/swat/declare_emergency"
STOP = "/swat/stop"
SERVICES = {START_PATROL: Trigger, DECLARE_EMERGENCY: DeclareEmergency, STOP: Trigger}
FIELDS = {name: tuple(kind.Request.get_fields_and_field_types()) for name, kind in SERVICES.items()}


class CommandClient:
    """시뮬레이터, 터미널과 관제가 같은 rclpy 서비스 호출 규칙을 사용한다."""

    def __init__(self, node, topic):
        self.topic = topic
        self.kind = SERVICES[topic]
        self.client = node.create_client(self.kind, topic)
        # 응답 대기 중인 콜백과 ROS Future를 분리한다. HTTP 응답 대기 시간이 지나도
        # 장비가 이미 처리했을 수 있으므로 같은 UUID로 재요청하면 기존 Future를 따른다.
        self.wait = {}
        self.pending = {}
        self.completed = OrderedDict()

    def ready(self):
        return self.client.service_is_ready()

    def send(self, callback=None, request_id=None, **values):
        """ROS 요청 객체를 그대로 전달하고 기존 호출부에 success, message를 돌려준다."""
        # ROS 서비스 자체가 요청과 응답을 연결한다. 관제의 UUID는 HTTP 재시도 때문에
        # 로컬에서만 사용하며, ROS 서비스의 원본 필드나 좌표에 번호를 끼워 넣지 않는다.
        identifier = str(request_id or uuid4())
        fields = FIELDS[self.topic]
        if set(values) != set(fields):
            raise ValueError(f"{self.topic} 요청 필드가 맞지 않습니다. 필요한 필드: {fields}")
        # 필드 이름을 먼저 검사한 뒤 IDL에 선언된 순서대로 좌표를 준비한다.
        # 키워드 인자 전달 순서가 달라도 x와 y가 뒤바뀌지 않는다.
        coordinates = []
        for key in fields:
            value = values[key]
            if type(value) not in (int, float) or not isfinite(value):
                raise ValueError(f"{key}에는 유한한 숫자를 넣어 주세요.")
            coordinates.append(float(value))
        args = tuple(coordinates)
        # 시뮬레이터의 1초 타이머가 이전 응답보다 먼저 돌아오면 같은 명령을 다시
        # 보내지 않고 처리 중인 호출에 연결한다. 별도 번호를 준 관제 요청은 구분한다.
        if request_id is None:
            for active, (previous, _) in self.pending.items():
                if previous == args:
                    identifier = active
                    break

        # 완료 결과를 캐시하고 호출 중인 번호도 검사한다. 같은 번호로 다른 좌표가 들어오면
        # 이전 좌표의 응답을 새 좌표에 대한 성공으로 오인하지 않도록 요청을 거절한다.
        if identifier in self.completed:
            previous, ok, message = self.completed[identifier]
            if previous != args:
                raise ValueError("같은 요청 번호에 다른 좌표를 사용할 수 없습니다.")
            if callback:
                callback(ok, message)
            return identifier
        if identifier in self.pending:
            if self.pending[identifier][0] != args:
                raise ValueError("처리 중인 요청의 좌표를 변경할 수 없습니다.")
            if callback:
                self.wait[identifier] = callback
            return identifier

        # 관제에서 호출한 서비스에 응답이 오기 전까지는 ROS 실행기에서 콜백을 처리한다.
        # spin_until_future_complete를 여기서 다시 실행하면 현재 노드의 구독이 막힐 수 있다.
        # 요청에 좌표가 없는 Trigger는 빈 Request, 좌표가 있는 경우는 명세의 x, y가 된다.
        request = self.kind.Request(**dict(zip(fields, args)))
        future = self.client.call_async(request)
        self.pending[identifier] = (args, future)
        if callback:
            self.wait[identifier] = callback
        future.add_done_callback(lambda done: self._receive(identifier, done))
        return identifier

    def _receive(self, identifier, future):
        args, _ = self.pending.pop(identifier)
        callback = self.wait.pop(identifier, None)
        try:
            response = future.result()
            ok, message = response.success, response.message
        except Exception as error:
            # 전송 오류와 장비가 돌려준 실패 응답은 구분한다. 전송 오류는 저장하지 않아
            # 서비스가 다시 준비된 뒤 같은 요청 번호로 통신을 재시도할 수 있다.
            ok, message = False, f"AMR 서비스 응답 오류: {error}"
        else:
            self.completed[identifier] = (args, ok, message)
            if len(self.completed) > 100:
                self.completed.popitem(last=False)
        if callback is not None:
            callback(ok, message)
