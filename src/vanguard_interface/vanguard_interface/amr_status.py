"""AMR 팀이 발행하는 로봇별 작업 상태와 전체 임무 상태를 구독한다."""

from collections.abc import Callable
from functools import partial
import json
from math import atan2, cos, isfinite, sin
import os
from types import MappingProxyType

from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.subscription import Subscription
from rosidl_runtime_py import message_to_ordereddict
from std_msgs.msg import String
from swat_interfaces.msg import MissionState, TacticalStatus


ROBOT_STATUS_TOPICS = MappingProxyType({
    "/robot2/tactical_status": "robot2",
    "/robot8/tactical_status": "robot8",
})
MISSION_STATE_TOPIC = "/swat/mission_state"
AMR_STATUS_TOPICS = (*ROBOT_STATUS_TOPICS, MISSION_STATE_TOPIC)

# AMR 팀의 상태 발행 설정과 같은 통신 방식 및 보관 깊이를 사용한다.
AMR_STATUS_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=10,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.VOLATILE,
)


def use_legacy_amr() -> bool:
    """상태 구독과 명령 전송에 동일한 AMR 통신 규격을 적용한다."""
    format_name = os.getenv("VANGUARD_AMR_INTERFACE", "ros2").lower()
    if format_name not in ("ros2", "json"):
        raise ValueError("VANGUARD_AMR_INTERFACE 값은 ros2 또는 json이어야 합니다.")
    return format_name == "json"


def _status_header(data: dict) -> dict:
    header = data.get("header")
    if not isinstance(header, dict) or not isinstance(header.get("frame_id"), str):
        raise ValueError("상태 메시지의 헤더 또는 좌표계 이름을 확인할 수 없습니다.")
    stamp = header.get("stamp")
    if not isinstance(stamp, dict):
        raise ValueError("상태 메시지의 ROS 시각이 없습니다.")
    sec, nanosec = stamp.get("sec"), stamp.get("nanosec")
    if type(sec) is not int or type(nanosec) is not int or not 0 <= nanosec < 1_000_000_000:
        raise ValueError("ROS 시각의 초 또는 나노초 값이 올바르지 않습니다.")
    return {"stamp": {"sec": sec, "nanosec": nanosec}, "frame_id": header["frame_id"]}


def _map_position(data: dict, transform: TransformStamped | None) -> None:
    """공통 site 좌표를 로봇의 map 좌표로 바꿔 기존 관제·좌표 이력의 필드를 채운다."""
    # 좌표가 준비되지 않은 로봇은 위치 필드를 기본값으로 전송한다. 변환이 아직 없거나
    # 작업 상태가 준비 전이면 이 0, 0을 관제 화면이나 좌표 이력에 저장하지 않는다.
    if not data["ready"]:
        return
    if data["header"]["frame_id"].lstrip("/") in ("map", data["robot"] + "/map"):
        # 지도 좌표를 직접 발행하는 상태의 경우 같은 변환을 두 번 적용하지 않는다.
        data.update(position_valid=True, map_x=data["x"], map_y=data["y"], map_yaw=data["yaw"])
        return
    if transform is None:
        return
    if data["header"]["frame_id"].lstrip("/") != transform.header.frame_id.lstrip("/"):
        return
    if transform.child_frame_id.lstrip("/") != data["robot"] + "/map":
        return

    # site_transform은 map 원점을 site에서 본 자세다. 평행 이동을 먼저 빼고
    # 반대 각도로 돌려야 site에 있는 점을 각 로봇의 map에서 읽을 수 있다.
    offset = transform.transform.translation
    q = transform.transform.rotation
    # 유효한 회전을 받기 전에는 기본 쿼터니언 (0,0,0,0)을 지도 변환으로 쓰지 않는다.
    if not all(isfinite(v) for v in (q.w, q.x, q.y, q.z, offset.x, offset.y)):
        return
    if not 0.999 <= q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z <= 1.001:
        return
    angle = atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    x, y = data["x"] - offset.x, data["y"] - offset.y
    yaw = data["yaw"] - angle
    if not all(isfinite(v) for v in (x, y, yaw)):
        return
    data.update(
        position_valid=True,
        map_x=cos(angle) * x + sin(angle) * y,
        map_y=-sin(angle) * x + cos(angle) * y,
        map_yaw=atan2(sin(yaw), cos(yaw)),
    )


def _decode_status(topic: str, message, transform: TransformStamped | None = None) -> dict:
    # Jazzy의 메시지 인스턴스를 직접 읽는다. 이전 AMR 프로그램을 사용하는 설치 환경에서는
    # String의 기존 JSON 필드를 받아 같은 형식 검사와 화면·이력 저장 콜백을 거친다.
    if isinstance(message, String):
        data = json.loads(message.data)
    else:
        data = message_to_ordereddict(message)
        if topic != MISSION_STATE_TOPIC:
            _map_position(data, transform)
    if not isinstance(data, dict):
        raise ValueError("AMR 상태는 JSON 객체여야 합니다.")
    header = _status_header(data)
    state = data.get("state")

    # 관제와 이력 저장에서 사용하는 상태 필드를 명시해 두 소비자가 같은 값을 받도록 한다.
    if topic == MISSION_STATE_TOPIC:
        mode, robots = data.get("mode"), data.get("robots")
        if not isinstance(state, str) or not state or type(mode) is not int:
            raise ValueError("전체 임무 상태 또는 모드의 형식이 올바르지 않습니다.")
        if not isinstance(robots, list) or not all(isinstance(robot, str) for robot in robots):
            raise ValueError("전체 임무 상태의 로봇 목록 형식이 올바르지 않습니다.")
        return {"header": header, "state": state, "mode": mode, "robots": robots}

    # 두 로봇의 작업 상태가 섞이지 않도록 토픽의 로봇 이름을 메시지와 대조한다.
    robot = ROBOT_STATUS_TOPICS[topic]
    if data.get("robot") != robot:
        raise ValueError(f"상태 메시지의 로봇 이름이 토픽에 지정된 이름과 일치하지 않습니다 ({robot}).")
    task_id, ready, note = data.get("task_id"), data.get("ready"), data.get("note")
    if type(task_id) is not int or type(state) is not int or not 0 <= state <= 3:
        raise ValueError("로봇의 작업 ID 또는 진행 상태 값이 올바르지 않습니다.")
    if type(ready) is not bool or not isinstance(note, str):
        raise ValueError("로봇의 준비 여부 또는 작업 설명 형식이 올바르지 않습니다.")
    position_valid = data.get("position_valid", False)
    if type(position_valid) is not bool:
        raise ValueError("로봇 위치의 유효 여부는 불리언이어야 합니다.")
    status = {
        "header": header,
        "robot": robot,
        "task_id": task_id,
        "state": state,
        "ready": ready,
        "note": note,
        "position_valid": position_valid,
    }
    if position_valid:
        # 통합 지도(site)와 개별 지도(map)에 맞는 두 좌표를 각각 검증한다.
        fields = ("map_x", "map_y", "map_yaw")
        if header["frame_id"].lstrip("/") == "site" and all(key in data for key in ("x", "y", "yaw")):
            fields += ("x", "y", "yaw")
        for field in fields:
            value = data.get(field)
            try:
                valid = type(value) in (int, float) and isfinite(value)
            except OverflowError:
                valid = False
            if not valid:
                raise ValueError(f"{field}는 유한한 지도 위치 값이어야 합니다.")
            status[field] = value
    return status


def subscribe_amr_status(
    node: Node, *, on_status: Callable[[str, dict], None]
) -> tuple[Subscription, ...]:
    """임무·로봇 상태와 로봇별 지도 변환을 받고 관제에 기존 딕셔너리 형식으로 전달한다."""
    # 한 DDS 참가자는 같은 토픽 이름에 서로 다른 타입을 동시에 등록할 수 없다.
    # 이전 String 장비와 쓸 때만 관제 프로세스 시작 전에 JSON 방식을 지정한다.
    legacy = use_legacy_amr()
    transforms = {}

    def receive_status(topic: str, message) -> None:
        # 잘못된 메시지는 최신 정상 상태를 덮어쓰거나 DB 이벤트가 되지 않도록 건너뛴다.
        try:
            status = _decode_status(topic, message, transforms.get(topic))
        except (ValueError, RecursionError) as error:
            node.get_logger().warning(
                f"{topic} 상태 메시지를 건너뜁니다: {error}", throttle_duration_sec=5.0
            )
            return
        on_status(topic, status)

    subscriptions = []
    try:
        for topic in AMR_STATUS_TOPICS:
            kind = MissionState if topic == MISSION_STATE_TOPIC else TacticalStatus
            if legacy:
                kind = String
            elif topic in ROBOT_STATUS_TOPICS:
                # 변환은 지도 준비 시 한 번만 발행될 수 있어 늦게 접속하는 관제도 받도록
                # AMR의 TRANSIENT_LOCAL 설정과 같은 깊이 1의 QoS로 구독한다.
                robot = ROBOT_STATUS_TOPICS[topic]
                subscriptions.append(node.create_subscription(
                    TransformStamped, f"/{robot}/site_transform",
                    lambda msg, key=topic: transforms.update({key: msg}),
                    QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
                ))
            subscriptions.append(
                node.create_subscription(kind, topic, partial(receive_status, topic), AMR_STATUS_QOS)
            )
    except Exception:
        # 여러 토픽 중 하나라도 등록에 실패하면 앞서 만든 구독도 함께 정리한다.
        for subscription in subscriptions:
            node.destroy_subscription(subscription)
        raise
    return tuple(subscriptions)
