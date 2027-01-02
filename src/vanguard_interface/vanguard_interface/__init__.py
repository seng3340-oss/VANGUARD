"""터틀봇과 AMR 상태 구독, CCTV 영상 구독과 상황 발생·종료 요청을 제공한다."""

from .amr_sub import ROBOT_TOPICS, RobotTopics, subscribe_robot
from .amr_status import subscribe_amr_status
from .cam_sub import WEBCAM_IMAGE_TOPICS, subscribe_webcam
from .cctv_client import CctvClient

# 다른 패키지에서 사용할 토픽 이름, 자료형, 구독과 요청 기능을 공개한다.
__all__ = [
    "ROBOT_TOPICS",
    "RobotTopics",
    "subscribe_robot",
    "subscribe_amr_status",
    "WEBCAM_IMAGE_TOPICS",
    "subscribe_webcam",
    "CctvClient",
]
