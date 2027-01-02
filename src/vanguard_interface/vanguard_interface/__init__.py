"""터틀봇과 AMR 상태 구독, CCTV 영상 구독과 상황 발생·종료 요청을 제공한다."""

from pkgutil import extend_path

# --symlink-install에서는 구독기 소스와 빌드 시 생성한 msg/srv가 서로 다른 경로에 있다.
# 한 패키지 이름으로 두 경로를 탐색하면 생성 코드를 소스 트리에 복사할 필요가 없다.
__path__ = extend_path(__path__, __name__)

# AMR 타입을 관제에서도 바로 가져올 수 있도록 원래 클래스 자체를 공개한다. ROS 타입 이름과
# 해시는 swat_interfaces 그대로이므로 다른 로봇과 통신할 때 새 타입이 생기지 않는다.
from swat_interfaces.msg import (
    Detection, MapObject, MapObjects, MissionState, TacticalStatus, TacticalTask, Target,
)
from swat_interfaces.srv import DeclareEmergency

from .amr_sub import ROBOT_TOPICS, RobotTopics, subscribe_robot
from .amr_status import subscribe_amr_status
from .cam_sub import WEBCAM_IMAGE_TOPICS, subscribe_webcam
from .cctv_client import CctvClient

# 다른 패키지에서 사용할 토픽 이름, 자료형, 구독과 요청 기능을 공개한다.
__all__ = [
    "Detection",
    "MapObject",
    "MapObjects",
    "MissionState",
    "TacticalStatus",
    "TacticalTask",
    "Target",
    "DeclareEmergency",
    "ROBOT_TOPICS",
    "RobotTopics",
    "subscribe_robot",
    "subscribe_amr_status",
    "WEBCAM_IMAGE_TOPICS",
    "subscribe_webcam",
    "CctvClient",
]
