"""JSON 메시지를 ROS 토픽(std_msgs/String)으로 주고받는 부분. 통신 방식을 바꿀 때는 이 파일과 msg.py 만 고친다."""
from collections import OrderedDict
from types import SimpleNamespace
from uuid import UUID, uuid4
import json

from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from .msg import from_json, load, number, to_json

# 명령과 응답. 팀의 /detecting/end_situation 과 같은 통신 설정
COMMAND_QOS = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE)
START_PATROL, DECLARE_EMERGENCY, STOP = '/swat/start_patrol', '/swat/declare_emergency', '/swat/stop'
FIELDS = {START_PATROL: (), DECLARE_EMERGENCY: ('x', 'y'), STOP: ()}       # 명령마다 함께 보낼 숫자


class JsonPublisher:
    def __init__(self, node, kind, topic, qos):
        self.kind, self.pub = kind, node.create_publisher(String, topic, qos)

    def publish(self, m):
        if type(m) is not self.kind:
            raise TypeError(f'{self.kind.__name__} 이 아닙니다: {type(m).__name__}')
        self.pub.publish(String(data=to_json(m)))


def json_publisher(node, kind, topic, qos):
    """node.create_publisher(kind, topic, qos) 대신 쓴다."""
    return JsonPublisher(node, kind, topic, qos)


def json_subscription(node, kind, topic, callback, qos):
    """node.create_subscription(kind, topic, callback, qos) 대신 쓴다. 형식이 틀린 메시지는 알리고 버린다."""
    def receive(m):
        try:
            value = from_json(kind, m.data)
        except ValueError as e:
            node.get_logger().warning(f'[통신] {topic} 의 형식이 틀림 -> 버림: {e}', throttle_duration_sec=5.)
            return
        callback(value)
    return node.create_subscription(String, topic, receive, qos)


class CommandServer:
    """명령 토픽을 받아 handler(req, res) 를 부르고 <토픽>/response 로 답한다. handler 는 ROS 서비스의 것과 같은 모양이다.

    요청 {"request_id": UUID, ...}  응답 {"request_id", "success", "message"}
    같은 request_id 가 다시 오면 또 하지 않고 처음 답을 다시 보낸다(관제가 답을 못 받아 다시 보낸 경우).
    """

    def __init__(self, node, topic, handler):
        self.node, self.topic, self.handler, self.done = node, topic, handler, OrderedDict()
        self.pub = node.create_publisher(String, topic + '/response', COMMAND_QOS)
        self.sub = node.create_subscription(String, topic, self.receive, COMMAND_QOS)

    def receive(self, m):
        ident, req, error = None, SimpleNamespace(), None
        try:
            d = load(m.data)
            if not isinstance(d.get('request_id'), str):
                raise ValueError('request_id 는 UUID 문자열이어야 합니다')
            UUID(d['request_id'])
            ident = d['request_id']
            if d.get('frame_id', 'map') != 'map':
                raise ValueError('좌표는 맵 좌표(frame_id=map)여야 합니다')
            for k in FIELDS[self.topic]:
                setattr(req, k, number(d.get(k), k))
        except ValueError as e:
            error = str(e)
        if ident in self.done:
            return self.pub.publish(self.done[ident])
        res = SimpleNamespace(success=False, message=error or '')
        if error is None or self.topic == STOP:          # 정지는 형식이 틀려도 한다. 멈추지 못하는 쪽이 더 위험하다
            res = self.handler(req, res)
        else:
            self.node.get_logger().warning(f'[통신] {self.topic} 명령을 하지 않음: {error}')
        if ident is not None:
            out = String(data=json.dumps(dict(request_id=ident, success=bool(res.success), message=res.message), ensure_ascii=False))
            self.done[ident] = out
            if len(self.done) > 100:
                self.done.popitem(last=False)
            self.pub.publish(out)


class CommandClient:
    """명령을 보내고 답을 callback(success, message) 로 받는다."""

    def __init__(self, node, topic):
        self.topic, self.wait = topic, {}
        self.sub = node.create_subscription(String, topic + '/response', self.receive, COMMAND_QOS)
        self.pub = node.create_publisher(String, topic, COMMAND_QOS)

    def ready(self):
        """받는 쪽이 있고 답이 올 길도 이어졌는지."""
        return self.pub.get_subscription_count() > 0 and self.sub.get_publisher_count() > 0

    def send(self, callback=None, request_id=None, **values):
        ident = request_id or str(uuid4())
        self.wait[ident] = callback or (lambda ok, text: None)
        self.pub.publish(String(data=json.dumps(dict(request_id=ident, **values), allow_nan=False)))
        return ident

    def receive(self, m):
        try:
            d = load(m.data)
        except ValueError:
            return
        if d.get('request_id') in self.wait and type(d.get('success')) is bool:
            self.wait.pop(d['request_id'])(d['success'], str(d.get('message', '')))
