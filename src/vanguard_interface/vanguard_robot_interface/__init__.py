"""터틀봇과 웹캠 데이터 구독, 상황 상태 발행, 탐지 알림 수신 확인을 제공한다."""

from .service import (
    DETECTION_ACK_SERVICE,
    SITUATION_ACTIVE_TOPIC,
    SituationPublisher,
    create_detection_ack_service,
)
from .subscriptions import (
    ROBOT_TOPICS,
    WEBCAM_IMAGE_TOPICS,
    RobotTopics,
    subscribe_robot,
    subscribe_webcam,
)

# 다른 패키지에서 사용할 토픽과 서비스 이름, 자료형과 등록 함수를 공개한다.
__all__ = [
    "DETECTION_ACK_SERVICE",
    "SITUATION_ACTIVE_TOPIC",
    "SituationPublisher",
    "create_detection_ack_service",
    "ROBOT_TOPICS",
    "WEBCAM_IMAGE_TOPICS",
    "RobotTopics",
    "subscribe_robot",
    "subscribe_webcam",
]
