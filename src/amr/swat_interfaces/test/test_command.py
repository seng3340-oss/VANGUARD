"""관제 쪽은 이 패키지를 쓰지 않는다고 보고, String 만으로 명령을 보내 본다."""
import json
import time
from uuid import uuid4

import pytest

rclpy = pytest.importorskip('rclpy')
from std_msgs.msg import String  # noqa: E402
from swat_interfaces.ros import COMMAND_QOS, DECLARE_EMERGENCY, STOP, CommandClient, CommandServer  # noqa: E402


@pytest.fixture
def net():
    rclpy.init(domain_id=93)
    n = rclpy.create_node('command_test')
    n.calls, n.got = [], []

    def handler(req, res):
        n.calls.append(req)
        res.success, res.message = True, '두 대가 출동합니다.'
        return res
    n.servers = [CommandServer(n, t, handler) for t in (DECLARE_EMERGENCY, STOP)]
    n.pubs = {t: n.create_publisher(String, t, COMMAND_QOS) for t in (DECLARE_EMERGENCY, STOP)}
    for t in n.pubs:
        n.create_subscription(String, t + '/response', lambda m: n.got.append(json.loads(m.data)), COMMAND_QOS)
    n.spin = lambda s=.4: _spin(n, s)
    n.spin(.5)
    yield n
    n.destroy_node()
    rclpy.shutdown()


def _spin(n, s):
    end = time.time() + s
    while time.time() < end:
        rclpy.spin_once(n, timeout_sec=.02)


def send(n, topic, data):
    n.pubs[topic].publish(String(data=data if isinstance(data, str) else json.dumps(data)))
    n.spin()


def test_선포하면_좌표를_넘기고_같은_번호로_답한다(net):
    i = str(uuid4())
    send(net, DECLARE_EMERGENCY, dict(request_id=i, x=2.46, y=0))
    assert [(c.x, c.y) for c in net.calls] == [(2.46, 0.)]
    assert net.got == [dict(request_id=i, success=True, message='두 대가 출동합니다.')]


def test_같은_요청이_다시_오면_한_번만_하고_답은_다시_보낸다(net):
    d = dict(request_id=str(uuid4()), x=1., y=1.)
    send(net, DECLARE_EMERGENCY, d)
    send(net, DECLARE_EMERGENCY, d)
    assert len(net.calls) == 1 and len(net.got) == 2 and net.got[0] == net.got[1]


@pytest.mark.parametrize('bad', [dict(x=1.), dict(x='1', y=2.), dict(x=1., y=float('nan')), dict(x=1., y=1., frame_id='odom')])
def test_좌표가_틀리면_출동하지_않고_실패로_답한다(net, bad):
    send(net, DECLARE_EMERGENCY, dict(bad, request_id=str(uuid4())))
    assert not net.calls and net.got[0]['success'] is False and net.got[0]['message']


@pytest.mark.parametrize('bad', ['', '[]', '{"x": 1, "y": 1}', '{"request_id": "abc", "x": 1, "y": 1}'])
def test_요청_번호가_없으면_출동하지_않는다(net, bad):
    send(net, DECLARE_EMERGENCY, bad)
    assert not net.calls and not net.got


@pytest.mark.parametrize('data', ['', '{}', '{"request_id": "abc"}'])
def test_정지는_형식이_틀려도_한다(net, data):
    send(net, STOP, data)
    assert len(net.calls) == 1


def test_우리_쪽_보내는_코드(net):
    c, out = CommandClient(net, DECLARE_EMERGENCY), []
    net.spin()
    assert c.ready()
    c.send(lambda ok, text: out.append(ok), x=1., y=2.)
    net.spin()
    assert out == [True]
