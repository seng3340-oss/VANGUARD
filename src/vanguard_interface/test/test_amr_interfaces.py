"""관제에서 ROS 2 원본 타입과 이전 관제 콜백의 계약이 유지되는지 검사한다."""

import asyncio
import json
from math import pi, sqrt
from time import monotonic
from uuid import uuid4

import pytest
from geometry_msgs.msg import TransformStamped
from std_msgs.msg import String
from swat_interfaces import msg, srv

from vanguard_interface import DeclareEmergency, MissionState, TacticalStatus
from vanguard_interface.amr_status import MISSION_STATE_TOPIC, _decode_status


def test_ros_identity_and_mission():
    # 같은 필드를 가진 별도 타입도 DDS에서는 이름이 달라진다. 객체 자체가 같은지 확인한다.
    assert MissionState is msg.MissionState
    assert TacticalStatus is msg.TacticalStatus
    assert DeclareEmergency is srv.DeclareEmergency
    mission = MissionState(state="PATROL", mode=1, robots=["robot2", "robot8"])
    assert _decode_status(MISSION_STATE_TOPIC, mission)["robots"] == ["robot2", "robot8"]


def test_status_transform_and_legacy_payload():
    # 로봇 좌표계가 현장 좌표계에서 시계 반대 방향으로 90도 회전한 상황을 만든다.
    # 같은 위치를 site와 map의 다른 값으로 보내 화면 표시와 DB 기록이 섞이는 것을 막는다.
    topic = "/robot2/tactical_status"
    status = TacticalStatus(robot="robot2", ready=True, task_id=42, x=3.0, y=5.0, yaw=pi / 2)
    status.header.frame_id = "site"
    status.header.stamp.nanosec = 123456789
    frame = TransformStamped()
    frame.header.frame_id = "site"
    frame.child_frame_id = "robot2/map"
    frame.transform.translation.x = 1.0
    frame.transform.translation.y = 2.0
    frame.transform.rotation.z = frame.transform.rotation.w = sqrt(0.5)
    assert not _decode_status(topic, status)["position_valid"]
    result = _decode_status(topic, status, frame)
    assert result["position_valid"] and result["header"]["stamp"]["nanosec"] == 123456789
    assert (result["map_x"], result["map_y"], result["map_yaw"]) == pytest.approx((3., -2., 0.))
    assert (result["x"], result["y"]) == (3., 5.)
    with pytest.raises(ValueError):
        _decode_status("/robot8/tactical_status", status, frame)

    # 구형 장비가 지도 좌표를 직접 제공할 때는 지도 변환을 재적용하지 않는다.
    assert _decode_status(topic, String(data=json.dumps(result)), frame) == result


def test_vanguard_status_subscription_and_trigger(monkeypatch):
    """관제 노드의 실제 구독 타입과 Web API용 비동기 명령의 ROS 경로를 확인한다."""
    # 시험 노드는 임의의 로컬 경로로 이름을 바꾼다. 실제 로봇의 토픽과 서비스에 연결하지 않는다.
    import rclpy
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from std_srvs.srv import Trigger

    from vanguard_interface.amr_pub import AmrPublisher
    from vanguard_interface.amr_status import ROBOT_STATUS_TOPICS, subscribe_amr_status

    monkeypatch.delenv("VANGUARD_AMR_INTERFACE", raising=False)
    context = Context()
    rclpy.init(context=context, args=[], domain_id=166)
    executor = SingleThreadedExecutor(context=context)
    namespace = "/check_" + uuid4().hex
    rule = f"{namespace}/stop"
    remaps = ["--ros-args", "-r", f"/swat/stop:={rule}"]
    for topic in (*ROBOT_STATUS_TOPICS, MISSION_STATE_TOPIC):
        remaps += ["-r", f"{topic}:={namespace}{topic}"]
    for robot in ROBOT_STATUS_TOPICS.values():
        remaps += ["-r", f"/{robot}/site_transform:={namespace}/{robot}/site_transform"]
    client = rclpy.create_node("local_panel", context=context, cli_args=remaps)
    robot = rclpy.create_node("mock_amr", context=context, namespace=namespace)
    executor.add_node(client)
    executor.add_node(robot)
    try:
        received, requests = {}, []

        def respond(request, response):
            # 실제 AMR 정지 함수를 호출하지 않고 수신한 빈 Trigger 요청만 기록한다.
            requests.append(request)
            response.success = True
            response.message = "가상 응답"
            return response

        robot.create_service(Trigger, "stop", respond)
        subscriptions = subscribe_amr_status(client, on_status=lambda topic, value: received.update({topic: value}))
        assert sum(sub.msg_type is TacticalStatus for sub in subscriptions) == len(ROBOT_STATUS_TOPICS)
        assert sum(sub.msg_type is MissionState for sub in subscriptions) == 1
        assert not any(sub.msg_type is String for sub in subscriptions)

        mission = robot.create_publisher(MissionState, "swat/mission_state", 10)
        status = robot.create_publisher(TacticalStatus, "robot2/tactical_status", 10)
        deadline = monotonic() + 4
        while (not mission.get_subscription_count() or not status.get_subscription_count()) and monotonic() < deadline:
            executor.spin_once(timeout_sec=0.02)
        mission.publish(MissionState(state="STANDBY", robots=["robot2", "robot8"]))
        status.publish(TacticalStatus(robot="robot2", task_id=37, note="통신 시험"))

        async def send_once():
            sender = AmrPublisher(client, "stop")
            identifier = uuid4()
            task = asyncio.create_task(sender.send(request_id=identifier))
            while not task.done() or len(received) < 2:
                executor.spin_once(timeout_sec=0.01)
                await asyncio.sleep(0)
            result = await task
            assert result == {"request_id": str(identifier), "success": True, "message": "가상 응답"}

        asyncio.run(asyncio.wait_for(send_once(), timeout=5))
        assert requests == [Trigger.Request()]
        assert received["/robot2/tactical_status"]["task_id"] == 37
        assert received[MISSION_STATE_TOPIC]["state"] == "STANDBY"
    finally:
        executor.shutdown()
        robot.destroy_node()
        client.destroy_node()
        context.try_shutdown()
