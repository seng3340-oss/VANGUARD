"""ROS 2 데이터를 실시간 관제에 전달하고 영상과 위치 이력을 별도로 저장한다."""

import asyncio
import json
import logging
import os
from contextlib import asynccontextmanager
from datetime import UTC, datetime
from functools import partial
from math import hypot, isfinite
from time import monotonic
from typing import TYPE_CHECKING

from app.services.archive import Archive, MAX_IMAGE_BYTES, VIDEO_TIMEOUT
from app.services.situations import SituationHistory, confirmed_response
from app.services.monitor_media import image_type, occupancy_map, yaw

if TYPE_CHECKING:
    from vanguard_interface.cctv_client import CctvClient


LOGGER = logging.getLogger(__name__)
AMR_IDS = ("robot2", "robot8")
CCTV_DETECTION_TOPIC = "/cam/detect"
CCTV_DETECTION_TIMEOUT = 2.0
CCTV_TRACKING_STATES = ("tracking", "occluded", "lost")
POSE_TIMEOUT = 3.0
ROBOT_TIMEOUT = 5.0
AMR_STATUS_TIMEOUT = 2.0
BATTERY_TIMEOUT = 30.0
TASK_TIMEOUT = 30.0


class Monitor:
    def __init__(self, database, *, camera_count: int = 2) -> None:
        self.video_ids = tuple(f"cctv{i}" for i in range(1, camera_count + 1)) + AMR_IDS
        # 모든 수신 콜백은 같은 executor에서 호출된다. 배터리·탐지 상태 등은 이 객체가
        # 화면 표시용으로 보관하고, 영상과 작업·좌표 이력은 Archive가 세션별로 관리한다.
        self.archive = Archive(database)
        # 현재 detecting 노드는 /cam1/rgb/compressed와 /cam/detect를 같이 발행한다.
        # 다른 장비의 영상도 구독할 수 있어 수신 순서나 tracks의 지도 이름으로 장비를
        # 결정하지 않는다. 발행기가 바뀌면 부모 카메라 ID를 운영 환경에서 지정할 수 있다.
        camera = os.getenv("VANGUARD_DETECTION_CAMERA_ID", "cctv1").strip()
        self.situations = SituationHistory(self.archive, camera if camera in self.video_ids[:camera_count] else None)
        self.frames: dict[str, tuple[datetime, float, bytes]] = {}
        self.battery: dict[str, tuple[float, float | None]] = {}
        self.tasks: dict[str, tuple[float, str | None]] = {}
        self.motion: dict[str, tuple[float, dict]] = {}
        self.odometry_poses: dict[str, tuple[float, dict]] = {}
        self.poses: dict[str, tuple[float, dict]] = {}
        self.updated: dict[str, tuple[datetime, float]] = {}
        self.floor: dict | None = None
        # DB에 확정된 좌표의 화면용 복사본이다. WebSocket 접속 수에 비례해서
        # DB를 반복 조회하지 않도록, 관제 프로세스 한 곳에서 상태를 관리한다.
        self.reported_situation: dict | None = None
        self.cctv_detection: tuple[datetime, float, dict] | None = None
        self.cctv_client: CctvClient | None = None
        self.amr_reports: dict[str, tuple[float, datetime, dict]] = {}
        self.mission_report: tuple[float, dict] | None = None

    def receive_image(self, channel: str, topic: str, message) -> None:
        data = bytes(message.data)
        # 구독 시 실시간 영상과 이력에 허용할 입력 형식을 함께 검사한다.
        # 로봇 영상은 미리보기 전용이므로 그 오류를 CCTV 저장 누락으로 세지 않는다.
        if len(data) > MAX_IMAGE_BYTES or image_type(data) is None:
            if channel.startswith("cctv"):
                self.archive.frames.drop()
            return
        now, tick = datetime.now(UTC), monotonic()
        # 영상 패킷의 첫 바이트에 채널 번호를 넣고 원본 압축 프레임을 이어 붙인다.
        packet = bytes((self.video_ids.index(channel),)) + data
        self.frames[channel] = (now, tick, packet)
        if channel.startswith("cctv"):
            # 실시간 화면에 채널 번호를 붙이기 전의 원본 이미지만 이력으로 남긴다.
            # DB 저장이 지연되어도 위에서 갱신한 최신 화면은 바로 전송할 수 있다.
            self.archive.frame(channel, message, now, image=data)
        else:
            self.updated[channel] = (now, tick)

    def receive_battery(self, robot: str, topic: str, message) -> None:
        now, tick = datetime.now(UTC), monotonic()
        value = float(message.percentage)
        self.battery[robot] = (tick, round(value * 100, 1) if 0 <= value <= 1 else None)
        self.updated[robot] = (now, tick)

    def receive_task(self, robot: str, topic: str, message) -> None:
        now, tick = datetime.now(UTC), monotonic()
        self.tasks[robot] = (tick, message.data.strip()[:256] or None)
        self.updated[robot] = (now, tick)

    def receive_odometry(self, robot: str, topic: str, message) -> None:
        now, tick = datetime.now(UTC), monotonic()
        self.updated[robot] = (now, tick)
        twist = message.twist.twist
        speed, rotation = hypot(twist.linear.x, twist.linear.y), twist.angular.z
        if isfinite(speed) and isfinite(rotation):
            self.motion[robot] = (tick, {"speed": speed, "angularSpeed": rotation})
        else:
            self.motion.pop(robot, None)
        self._record_pose(self.odometry_poses, robot, tick, message)

    def receive_pose(self, robot: str, topic: str, message) -> None:
        now, tick = datetime.now(UTC), monotonic()
        self.updated[robot] = (now, tick)
        self._record_pose(self.poses, robot, tick, message)

    @staticmethod
    def _record_pose(poses: dict, robot: str, tick: float, message) -> None:
        # AMCL과 오도메트리의 좌표계를 각각 보존한다. 프레임이 다른 위치는 지도에 합치지 않는다.
        position = message.pose.pose.position
        angle = yaw(message.pose.pose.orientation)
        frame = message.header.frame_id.lstrip("/")
        if frame and angle is not None and isfinite(position.x) and isfinite(position.y):
            poses[robot] = (tick, {
                "x": position.x, "y": position.y, "yaw": angle, "frame": frame,
            })
        else:
            poses.pop(robot, None)

    def receive_amr_status(self, topic: str, status: dict) -> None:
        """검증된 AMR 상태를 화면에 반영하고 같은 내용을 이력에 기록한다."""
        # 서버 UTC는 이력 조회용이다. 장비 연결 판정은 시스템 시각 보정의 영향을 받지
        # 않도록 같은 순간에 읽은 단조 시계를 이용한다. 센서 자체 시각은 헤더에서 추출한다.
        now, tick = datetime.now(UTC), monotonic()
        robot = status.get("robot")
        if robot is None:
            self.mission_report = (tick, status)
        else:
            # 장비 영상과 배터리 수신은 작업 상태 토픽의 마지막 수신 시각을 바꾸지 않는다.
            # 전체 임무 보고에는 개별 로봇 좌표가 없다. 작업별 좌표의 출처는
            # 검증된 tactical_status로 한정하여 AMCL·오도메트리와 중복 기록하지 않는다.
            self.archive.status(status, now)
            self.amr_reports[robot] = (tick, now, status)
            self.updated[robot] = (now, tick)

    def receive_cctv_detection(self, message) -> None:
        """CCTV의 탐지 배열을 관제 화면에서 사용할 관측 요약으로 바꾼다."""
        try:
            payload = json.loads(message.data)
        except (ValueError, RecursionError):
            LOGGER.debug("CCTV 탐지 메시지가 올바른 JSON이 아닙니다.")
            return
        tracks = payload.get("tracks") if isinstance(payload, dict) else None
        if not isinstance(tracks, list):
            LOGGER.debug("CCTV 탐지 메시지의 tracks 필드가 배열이 아닙니다.")
            return

        # 화면에는 탐지 건수와 관측 상태를 전달한다. 배열이 비면 활성 탐지가 없음을 표시한다.
        counts = dict.fromkeys(CCTV_TRACKING_STATES, 0)
        situation_ids: set[int] = set()
        for track in tracks:
            if not isinstance(track, dict):
                return
            situation_id, state = track.get("situation_id"), track.get("tracking_state")
            if (
                type(situation_id) is not int or not 0 <= situation_id < (1 << 53)
                or type(state) is not int or not 0 <= state < len(CCTV_TRACKING_STATES)
            ):
                return
            situation_ids.add(situation_id)
            counts[CCTV_TRACKING_STATES[state]] += 1

        # 모든 항목을 검사한 뒤에만 초당 여러 차례 반복되는 탐지 ID를 넘긴다.
        # 같은 메시지 안에서 전역 추적 ID와 상황 ID가 같아도 상황은 한 건이다.
        received_at = datetime.now(UTC)
        # 종료 요청 직후에는 CCTV가 먼저 빈 배열을 보내고 종료 응답을 나중에 보낼 수 있다.
        # 그 사이에 화면을 지우면 응답 지연 시 같은 버튼으로 재시도할 방법이 사라진다.
        # 새 ID가 오면 즉시 새 탐지로 바꾸고, 정상 종료는 DB 저장 후 clear_situation이 처리한다.
        if not situation_ids and self.situations.ending is not None:
            return
        self.situations.observe(situation_ids, received_at)

        # 서비스 응답과 마지막 탐지 메시지가 서로 다른 DDS 경로로 도착할 수 있다.
        # 같은 ID의 늦은 메시지는 확정 상태를 유지하고, 종료(빈 배열)나 새 ID만 해제한다.
        if self.reported_situation and self.reported_situation["situation_id"] not in situation_ids:
            self.reported_situation = None
        self.cctv_detection = (received_at, monotonic(), {
            "trackCount": len(tracks),
            "situationIds": sorted(situation_ids),
            **counts,
        })

    def restore_situation(self, row: dict) -> None:
        """관제 재시작 때 동일 발행기에서 마지막으로 처리하던 상황을 복구한다."""
        # 확정된 상황은 CCTV가 주기 발행을 멈춰 새 탐지로 복구할 수 없다. 서버 재시작
        # 시각을 관측 시각으로 채우지 않고 DB의 마지막 탐지와 확정 위치를 그대로 표시한다.
        sid = int(row["rosSituationId"])
        self.cctv_detection = (row["lastDetectionReceivedAt"], monotonic() - CCTV_DETECTION_TIMEOUT, {
            "trackCount": 1, "situationIds": [sid], **dict.fromkeys(CCTV_TRACKING_STATES, 0),
        })
        if row["finalPosition"] is not None:
            self.reported_situation = confirmed_response(row)

    def confirm_situation(self, result: dict) -> None:
        """서비스 응답을 모든 WebSocket의 공통 상태에 반영한다."""
        # 서비스 처리 중에 이전 상황이 종료되고 새 탐지가 시작됐다면 늦은 성공 응답이
        # 방금 표시된 새 상황을 덮어쓸 수 있다. 이 경우 HTTP 호출자에게만 결과를 전달한다.
        if not result["success"] or not self.cctv_detection:
            return
        if self.cctv_detection[2]["situationIds"] == [result["situation_id"]]:
            self.reported_situation = result

    def clear_situation(self, situation_id: int) -> None:
        """CCTV의 종료 성공 응답과 빈 tracks 중 어느 것이 먼저 도착해도 같은 상태가 된다."""
        if self.cctv_detection and self.cctv_detection[2]["situationIds"] == [situation_id]:
            # 종료 응답만 수신된 경우에도 빈 탐지와 같은 상태를 표시한다. 종료 이후 새
            # 상황이 이미 시작됐다면 그 상황 ID는 다르므로 이 분기에 들어오지 않는다.
            self.situations.active.pop(situation_id, None)
            self.reported_situation = None
            self.cctv_detection = (datetime.now(UTC), monotonic(), {
                "trackCount": 0, "situationIds": [], **dict.fromkeys(CCTV_TRACKING_STATES, 0),
            })

    @staticmethod
    def _recent(values: dict, key: str, now: float, timeout: float):
        item = values.get(key)
        return item[1] if item is not None and now - item[0] < timeout else None

    def robot_status(self, robot: str, now: float) -> dict:
        video = self.frames.get(robot)
        updated = self.updated.get(robot)
        report = self.amr_reports.get(robot)
        status = report[2] if report and now - report[0] < AMR_STATUS_TIMEOUT else None
        pose = self._recent(self.poses, robot, now, POSE_TIMEOUT)
        odometry = self._recent(self.odometry_poses, robot, now, POSE_TIMEOUT)
        if odometry and self.floor and odometry["frame"] == self.floor["frame"]:
            pose = odometry
        if status is not None and status["position_valid"]:
            # 통합 지도는 site 좌표를, 개별 지도는 map 좌표를 사용한다.
            frame = self.floor["frame"] if self.floor else "map"
            if frame == "site" and all(key in status for key in ("x", "y", "yaw")):
                pose = {"x": status["x"], "y": status["y"], "yaw": status["yaw"], "frame": "site"}
            elif frame == "map":
                pose = {
                    "x": status["map_x"], "y": status["map_y"],
                    "yaw": status["map_yaw"], "frame": "map",
                }
        if report is None:
            connected = updated is not None and now - updated[1] < ROBOT_TIMEOUT
            task = self._recent(self.tasks, robot, now, TASK_TIMEOUT)
        else:
            connected = status is not None
            task = (status["note"] or None) if status is not None else None
        return {
            "robot": robot,
            "connected": connected,
            "task": task,
            "ready": status["ready"] if status is not None else None,
            "batteryPct": self._recent(self.battery, robot, now, BATTERY_TIMEOUT),
            "updatedAt": report[1] if report is not None else (updated[0] if updated else None),
            "videoConnected": now - video[1] < VIDEO_TIMEOUT if video else None,
            "motion": self._recent(self.motion, robot, now, ROBOT_TIMEOUT),
            "pose": pose,
        }

    def snapshot(self) -> dict:
        now = monotonic()
        mission = self.mission_report
        detection = self.cctv_detection
        cctv_status = None
        if detection is not None:
            received_at, tick, summary = detection
            # 활성 배열을 받다가 끊긴 경우에만 미수신으로 표시한다. 빈 배열은 그대로 유지한다.
            # 관제에서 발행을 정지한 뒤에는 메시지가 없는 것이 정상이다.
            # 응답을 받기 전의 단순 통신 장애는 예전처럼 별도로 표시한다.
            stale = not self.reported_situation and summary["trackCount"] > 0 and now - tick >= CCTV_DETECTION_TIMEOUT
            cctv_status = {"receivedAt": received_at, **summary, "stale": stale}
            if self.reported_situation:
                cctv_status["reported"] = self.reported_situation
        return {
            "robots": [self.robot_status(robot, now) for robot in AMR_IDS],
            "videoIds": self.video_ids,
            "videos": {
                channel: {
                    "connected": now - tick < VIDEO_TIMEOUT, "receivedAt": timestamp,
                }
                for channel, (timestamp, tick, _) in self.frames.items()
            },
            "mission": mission[1] if mission and now - mission[0] < AMR_STATUS_TIMEOUT else None,
            "cctvDetection": cctv_status,
            "archive": {
                "dataId": self.archive.data_id,
                "retrying": self.archive.frames.retrying or self.archive.positions.retrying,
                "dropped": self.archive.frames.dropped + self.archive.positions.dropped,
                # 화면의 기존 누계와 별도로 어느 저장 경로가 밀리는지 확인할 수 있다.
                "frames": {"pending": self.archive.frames.count, "dropped": self.archive.frames.dropped},
                "positions": {"pending": self.archive.positions.count, "dropped": self.archive.positions.dropped},
            },
        }


@asynccontextmanager
async def run_monitor(database):
    import rclpy
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from nav_msgs.msg import OccupancyGrid
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from rclpy.signals import SignalHandlerOptions
    from std_msgs.msg import String

    from vanguard_interface.amr_status import AMR_STATUS_TOPICS, subscribe_amr_status
    from vanguard_interface.amr_sub import ROBOT_TOPICS, subscribe_robot
    from vanguard_interface.cam_sub import WEBCAM_IMAGE_TOPICS, subscribe_webcam
    from vanguard_interface.cctv_client import CctvClient

    cameras = {"cctv" + key.removeprefix("cam"): topic for key, topic in WEBCAM_IMAGE_TOPICS.items()}
    monitor = Monitor(database, camera_count=len(cameras))
    context = Context()
    rclpy.init(context=context, domain_id=8, signal_handler_options=SignalHandlerOptions.NO)
    node = None
    executor = None
    try:
        node = rclpy.create_node("vanguard_web_monitor", context=context)
        # ROS 관제 노드를 재사용한다. 상황 발생은 서비스, 종료는 기존 JSON 토픽을 사용한다.
        monitor.cctv_client = CctvClient(node)
        for camera, topic in WEBCAM_IMAGE_TOPICS.items():
            channel = "cctv" + camera.removeprefix("cam")
            subscribe_webcam(node, camera, on_image=partial(monitor.receive_image, channel, topic))
        # CCTV 최신 JSON 발행 규격에 맞춰 신뢰성 전송으로 마지막 메시지 한 건을 유지한다.
        node.create_subscription(
            String, CCTV_DETECTION_TOPIC, monitor.receive_cctv_detection,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE),
        )
        subscribe_amr_status(node, on_status=monitor.receive_amr_status)

        for robot, topics in ROBOT_TOPICS.items():
            subscribe_robot(
                node, robot,
                on_image=partial(monitor.receive_image, robot, topics.image),
                on_battery=partial(monitor.receive_battery, robot, topics.battery),
                on_odometry=partial(monitor.receive_odometry, robot, topics.odometry),
            )
            prefix = f"VANGUARD_{robot.upper()}"
            pose_topic = os.getenv(f"{prefix}_POSE_TOPIC", f"/{robot}/amcl_pose")
            task_topic = os.getenv(f"{prefix}_TASK_TOPIC")
            node.create_subscription(PoseWithCovarianceStamped, pose_topic,
                                     partial(monitor.receive_pose, robot, pose_topic), qos_profile_sensor_data)
            if task_topic and task_topic not in AMR_STATUS_TOPICS:
                node.create_subscription(String, task_topic, partial(monitor.receive_task, robot, task_topic),
                                         qos_profile_sensor_data)

        def receive_map(message) -> None:
            floor = occupancy_map(message)
            if floor is not None:
                monitor.floor = floor

        # 발행자보다 늦게 시작해도 지도 서버가 보관한 마지막 지도를 받는다.
        map_topic = os.getenv("VANGUARD_MAP_TOPIC", "/swat/map")
        map_durability = (DurabilityPolicy.TRANSIENT_LOCAL if os.getenv("VANGUARD_MAP_TRANSIENT_LOCAL", "1") == "1"
                          else DurabilityPolicy.VOLATILE)
        node.create_subscription(OccupancyGrid, map_topic, receive_map,
                                 QoSProfile(depth=1, durability=map_durability))

        executor = SingleThreadedExecutor(context=context)
        executor.add_node(node)

        async def receive() -> None:
            # spin_once는 최대 한 콜백만 실행한다. 프레임이 계속 쏟아져도 다음 이벤트 루프
            # 순회에서 두 저장 작업과 타이머, WebSocket이 CPU를 넘겨받을 기회를 만든다.
            while context.ok():
                executor.spin_once(timeout_sec=0)
                await asyncio.sleep(0.001)

        # data를 먼저 생성하고, 수신을 멈춘 뒤에는 상황 이력부터 저장한다. 이후 녹화와
        # 관제 세션을 닫으므로 마지막 위치와 녹화가 같은 세션을 참조한다.
        async with monitor.archive.session(cameras, AMR_IDS), monitor.situations.session() as recovered:
            if recovered is not None:
                monitor.restore_situation(recovered)
            receiver = asyncio.create_task(receive())
            try:
                yield monitor
            finally:
                # 수신을 먼저 멈춰야 마지막 프레임이 버퍼를 비운 뒤에 들어오는 경쟁을 피할 수 있다.
                receiver.cancel()
                result, = await asyncio.gather(receiver, return_exceptions=True)
                if isinstance(result, Exception):
                    LOGGER.error("ROS 관제 수신이 중단됐습니다.", exc_info=result)
    finally:
        if executor is not None:
            executor.shutdown()
        if node is not None:
            node.destroy_node()
        context.try_shutdown()
