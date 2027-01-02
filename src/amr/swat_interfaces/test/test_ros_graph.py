"""임시 ROS 도메인과 고유 이름으로 시험 노드 사이의 실제 통신을 확인한다."""

from time import monotonic
from uuid import uuid4

import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from std_srvs.srv import Trigger

from swat_interfaces import msg
from swat_interfaces.ros import CommandClient, DECLARE_EMERGENCY, START_PATROL, STOP
from swat_interfaces.srv import DeclareEmergency


def test_local_ros_messages_and_services():
    # 로봇의 서비스와 연결되지 않도록 임의의 시험 경로만 사용한다. 별도 ROS Context에
    # 명령과 응답을 처리할 가짜 노드 두 개만 넣고 모든 이름을 로컬 시험용으로 바꾼다.
    prefix = "/test_" + uuid4().hex
    context = Context()
    rclpy.init(context=context, args=[], domain_id=165)
    executor = SingleThreadedExecutor(context=context)
    sender = rclpy.create_node("test_sender", context=context, namespace=prefix)
    receiver = rclpy.create_node(
        "test_receiver", context=context, namespace=prefix,
        cli_args=["--ros-args", "-r", START_PATROL + ":=" + prefix + "/start",
                  "-r", STOP + ":=" + prefix + "/stop",
                  "-r", DECLARE_EMERGENCY + ":=" + prefix + "/declare"],
    )
    executor.add_node(sender)
    executor.add_node(receiver)

    def spin_until(condition):
        deadline = monotonic() + 6
        while not condition() and monotonic() < deadline:
            executor.spin_once(timeout_sec=0.02)
        assert condition(), "가상 노드 간 ROS 2 메시지 또는 서비스 응답이 도착하지 않았습니다."

    try:
        calls, replies, messages = [], [], {}

        def reply(req, res):
            # 요청 필드와 실제 수신 횟수만 검사한다. AMR의 동작 처리 코드를 실행하지 않는다.
            calls.append(req)
            res.success, res.message = True, "응답 확인"
            return res

        clients = []
        for topic, alias, kind in ((START_PATROL, "start", Trigger), (STOP, "stop", Trigger),
                                   (DECLARE_EMERGENCY, "declare", DeclareEmergency)):
            sender.create_service(kind, alias, reply)
            clients.append(CommandClient(receiver, topic))
        spin_until(lambda: all(c.ready() for c in clients))
        for client in clients:
            values = {"x": 0.25, "y": -1.5} if client.kind is DeclareEmergency else {}
            identifier = client.send(lambda ok, text: replies.append((ok, text)), **values)
            spin_until(lambda: identifier in client.completed)
            # 이미 수신한 요청과 동일한 번호를 다시 보내도 서버가 한 번만 호출돼야 한다.
            client.send(lambda ok, text: replies.append((ok, text)), request_id=identifier, **values)
        assert len(calls) == 3
        assert all(isinstance(req, Trigger.Request) for req in calls[:2])
        assert calls[-1] == DeclareEmergency.Request(x=0.25, y=-1.5)
        assert replies == [(True, "응답 확인")] * 6

        # ROS 메시지를 직접 전달한다. String으로 감싸면 타입 검사 또는 필드 비교가 실패한다.
        outgoing = [
            msg.MissionState(state="STANDBY", targets=[msg.Target(id=4)]),
            msg.TacticalStatus(robot="robot2", task_id=12),
            msg.TacticalTask(task_id=12), msg.MapObjects(objects=[msg.MapObject(id=8)]),
            msg.Detection(label="box", x=0.25, y=-1.0),
        ]
        publishers = []
        for value in outgoing:
            kind = type(value)
            topic = "test_" + kind.__name__
            receiver.create_subscription(kind, topic, lambda item, key=topic: messages.update({key: item}), 10)
            publishers.append(sender.create_publisher(kind, topic, 10))
        spin_until(lambda: all(pub.get_subscription_count() for pub in publishers))
        for publisher, value in zip(publishers, outgoing):
            publisher.publish(value)
        spin_until(lambda: len(messages) == len(outgoing))
        for value in outgoing:
            assert messages["test_" + type(value).__name__] == value
    finally:
        executor.shutdown()
        sender.destroy_node()
        receiver.destroy_node()
        context.try_shutdown()
