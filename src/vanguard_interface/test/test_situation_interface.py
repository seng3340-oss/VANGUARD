"""설치된 ROS 타입의 직렬화와 역직렬화를 확인한다. 외부 CCTV에 명령을 보내지 않는다."""

from rclpy.serialization import deserialize_message, serialize_message
from rclpy.type_support import check_for_type_support

from vanguard_interface.msg import Situation
from vanguard_interface.srv import StartSituation


def test_start_situation_round_trip():
    # 명세 파일이 설치되면 ros2 interface show는 성공한다. 실제 통신에는 생성된
    # Python 바인딩과 DDS 직렬화 라이브러리까지 필요하므로 바이트 단위로 왕복시킨다.
    check_for_type_support(StartSituation)
    request = StartSituation.Request(situation_id=(1 << 53) - 1)
    situation = Situation(situation_id=request.situation_id)
    situation.position.header.frame_id = "map"
    situation.position.header.stamp.sec = 1798868162
    situation.position.header.stamp.nanosec = 465095560
    situation.position.point.x = 1.25
    situation.position.point.y = -2.75

    # 성공과 거절 응답 모두 요청 번호를 보존한다. 문자열은 실제 사용 언어로 검사한다.
    success = StartSituation.Response(success=True, message="좌표 확정", situation=situation)
    failure = StartSituation.Response(success=False, message="좌표 무효")
    failure.situation.situation_id = request.situation_id
    for message in (request, situation, success, failure):
        encoded = serialize_message(message)
        assert deserialize_message(encoded, type(message)) == message
