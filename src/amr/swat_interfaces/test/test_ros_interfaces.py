"""설치 공간의 정식 ROS 메시지 및 서비스를 검사한다. 장비나 실행 중인 제어 노드는 쓰지 않는다."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from rclpy.serialization import deserialize_message, serialize_message
from rclpy.type_support import check_for_type_support
from rosidl_runtime_py.utilities import get_message, get_service
from std_msgs.msg import Header
from std_srvs.srv import Trigger

from swat_interfaces.msg import (
    Detection, MapObject, MapObjects, MissionState, TacticalStatus, TacticalTask, Target,
)
from swat_interfaces.ros import DECLARE_EMERGENCY, SERVICES, START_PATROL, STOP
from swat_interfaces.srv import DeclareEmergency


def test_native_types_and_nested_payloads():
    """명세 검색, 클래스 등록, 중첩 배열, 상수, ROS 타임스탬프, 서비스 타입을 함께 확인한다."""
    root = Path(get_package_share_directory("swat_interfaces"))
    for kind in (Detection, MapObject, MapObjects, MissionState, TacticalStatus, TacticalTask, Target):
        # Python 경로만 맞고 DDS 타입명이 바뀌면 기존 ROS 노드와 연결되지 않는다.
        assert get_message(f"swat_interfaces/msg/{kind.__name__}") is kind
        for suffix in ("msg", "idl", "json"):
            assert (root / "msg" / f"{kind.__name__}.{suffix}").is_file()
    assert get_service("swat_interfaces/srv/DeclareEmergency") is DeclareEmergency
    assert (root / "srv" / "DeclareEmergency.srv").is_file()
    assert SERVICES == {START_PATROL: Trigger, STOP: Trigger, DECLARE_EMERGENCY: DeclareEmergency}
    check_for_type_support(DeclareEmergency)

    header = Header(frame_id="site")
    header.stamp.sec, header.stamp.nanosec = 42, 123456789
    target = Target(id=14, label="box", hits=2, confirmed=True, x=0.25, y=0.5)
    obj = MapObject(id=37, x=-0.125, y=1.25, size=0.5)
    # ROS 기본값만 왕복시키면 좌표가 누락돼도 시험이 통과할 수 있다.
    # 범위 안의 음수와 양수, 여러 항목을 가진 배열과 한글 응답도 실제 전송 형식으로 비교한다.
    messages = [
        Detection(header=header, label="box", confidence=0.75, x=1.0, y=-2.0),
        obj, MapObjects(header=header, objects=[obj, MapObject(id=38)]),
        MissionState(header=header, state="STANDBY", robots=["robot2", "robot8"], targets=[target]),
        TacticalTask(header=header, task_id=5, type=TacticalTask.HOLD, room="A"),
        TacticalStatus(header=header, robot="robot2", task_id=5, state=TacticalStatus.DONE, ready=True),
        target, DeclareEmergency.Request(x=-2.5, y=0.25),
        DeclareEmergency.Response(success=True, message="시험 응답"),
    ]
    for message in messages:
        encoded = serialize_message(message)
        assert deserialize_message(encoded, type(message)) == message
