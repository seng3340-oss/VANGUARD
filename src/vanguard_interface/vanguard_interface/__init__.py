"""터틀봇과 웹캠 데이터 구독 및 탐지에 따른 영상 전환을 제공한다."""

from .amr_sub import ROBOT_TOPICS, RobotTopics, subscribe_robot
from .cam_sub import (
    DETECTION_TOPIC,
    WEBCAM_IMAGE_TOPICS,
    DetectionAwareWebcams,
    subscribe_detection,
    subscribe_webcam,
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
]
