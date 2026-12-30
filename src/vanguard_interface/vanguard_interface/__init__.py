"""터틀봇과 CCTV 데이터 구독 및 상황 종료 요청을 제공한다."""

from .amr_sub import ROBOT_TOPICS, RobotTopics, subscribe_robot
from .cam_sub import (
    DETECTION_TOPIC,
    WEBCAM_IMAGE_TOPICS,
    DetectionAwareWebcams,
    subscribe_detection,
    subscribe_webcam,
)
from .task_client import (
    END_SITUATION_REQUEST_TOPIC,
    END_SITUATION_RESPONSE_TOPIC,
    EndSituationClient,
    PendingEndSituation,
)

# 다른 패키지에서 사용할 토픽 이름, 자료형, 구독 기능을 공개한다.
__all__ = [
    "ROBOT_TOPICS",
    "RobotTopics",
    "subscribe_robot",
    "DETECTION_TOPIC",
    "WEBCAM_IMAGE_TOPICS",
    "DetectionAwareWebcams",
    "subscribe_detection",
    "subscribe_webcam",
    "END_SITUATION_REQUEST_TOPIC",
    "END_SITUATION_RESPONSE_TOPIC",
    "EndSituationClient",
    "PendingEndSituation",
]
