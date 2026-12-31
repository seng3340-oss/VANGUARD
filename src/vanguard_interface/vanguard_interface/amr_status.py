"""AMR 팀이 발행하는 로봇별 작업 상태와 전체 임무 상태를 구독한다."""

from collections.abc import Callable
from functools import partial
import json
from math import isfinite
from types import MappingProxyType

from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.subscription import Subscription
from std_msgs.msg import String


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


def _decode_status(topic: str, message: String) -> dict:
    data = json.loads(message.data)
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
    """세 상태 토픽을 등록하고 검증된 관제 상태를 콜백으로 보낸다."""

    def receive_status(topic: str, message: String) -> None:
        # 잘못된 메시지는 최신 정상 상태를 덮어쓰거나 DB 이벤트가 되지 않도록 건너뛴다.
        try:
            status = _decode_status(topic, message)
        except (ValueError, RecursionError) as error:
            node.get_logger().warning(
                f"{topic} 상태 메시지를 건너뜁니다: {error}", throttle_duration_sec=5.0
            )
            return
        on_status(topic, status)

    subscriptions = []
    try:
        for topic in AMR_STATUS_TOPICS:
            subscriptions.append(
                node.create_subscription(String, topic, partial(receive_status, topic), AMR_STATUS_QOS)
            )
    except Exception:
        # 여러 토픽 중 하나라도 등록에 실패하면 앞서 만든 구독도 함께 정리한다.
        for subscription in subscriptions:
            node.destroy_subscription(subscription)
        raise
    return tuple(subscriptions)
