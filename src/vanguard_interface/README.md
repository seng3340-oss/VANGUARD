# VANGUARD TurtleBot ROS 2 인터페이스

기존 `rclpy.Node`에서 `robot2`, `robot8`의 장비 데이터와 `cam1`, `cam2`의 압축 영상을 읽는 ROS 2 Jazzy용 `ament_python` 라이브러리입니다. 호출부가 노드 생성, 실행, 종료를 담당합니다.

## 연결한 토픽

| 데이터 | robot2 | robot8 | 구독 타입 |
|---|---|---|---|
| 압축 RGB | `/robot2/oakd/rgb/image_raw/compressed` | `/robot8/oakd/rgb/image_raw/compressed` | `sensor_msgs/msg/CompressedImage` |
| 오도메트리 | `/robot2/odom` | `/robot8/odom` | `nav_msgs/msg/Odometry` |
| 배터리 | `/robot2/battery_state` | `/robot8/battery_state` | `sensor_msgs/msg/BatteryState` |

위 로봇 토픽 이름은 제공된 실기기 목록과 일치합니다. 타입은 표준 메시지를 적용했으며, 실제 발행자와 타입·QoS는 로봇이 연결된 환경에서 `ros2 topic info -v <토픽>`으로 확인합니다. 기본 구독 QoS는 Sensor Data이고, 장비 설정에 맞춰 스트림별로 바꿀 수 있습니다.

`Odometry` 위치를 읽을 때 `header.frame_id`를 함께 사용하세요. 두 로봇의 값을 지도 위에 합치려면 공통 지도 프레임 기준의 변환이 확인돼야 합니다. `BatteryState.percentage`는 0~1 범위이며, 미측정 값은 NaN일 수 있습니다.

### 웹캠 압축 영상

| 카메라 | 구독 토픽 | 구독 타입 |
|---|---|---|
| `cam1` | `/cam1/rgb/compressed` | `sensor_msgs/msg/CompressedImage` |
| `cam2` | `/cam2/rgb/compressed` | `sensor_msgs/msg/CompressedImage` |

웹캠 토픽 이름은 회의에서 정한 이름을 사용합니다. 실제 발행자와 메시지 타입·QoS는 웹캠이 연결된 환경에서 확인합니다.

## 기존 노드에서 사용

빌드 후 호출하는 ROS 패키지에서 `vanguard_robot_interface`를 실행 의존성으로 선언합니다. 아래는 호출부가 이미 보유한 `node`와 콜백을 사용하는 예시입니다. 필요한 데이터의 콜백만 넘겨도 됩니다.

```python
from vanguard_robot_interface import subscribe_robot, subscribe_webcam

robot2_subscriptions = subscribe_robot(
    node,
    "robot2",
    on_image=handle_robot2_image,
    on_odometry=handle_robot2_odometry,
    on_battery=handle_robot2_battery,
)
robot8_subscriptions = subscribe_robot(
    node,
    "robot8",
    on_battery=handle_robot8_battery,
)
cam1_subscription = subscribe_webcam(node, "cam1", on_image=handle_cam1_image)
cam2_subscription = subscribe_webcam(node, "cam2", on_image=handle_cam2_image)
```

## 상황 상태 발행과 탐지 알림 수신 확인

| 이름 | 메시지 또는 서비스 타입 | 역할 |
|---|---|---|
| `/situation/active` | `std_msgs/msg/Bool` | 상황을 시작할 때 `true`, 종료할 때 `false`를 발행합니다. |
| `/situation/detection_ack` | `std_srvs/srv/Trigger` | 탐지 알림 요청에 `success: true`와 “탐지 알림을 수신했습니다.”로 응답합니다. |

기존 노드에서 발행 객체와 서비스 서버를 한 번 등록합니다. 시작과 종료는 각각 상태를 결정하는 위치에서 호출합니다.

```python
from vanguard_robot_interface import SituationPublisher, create_detection_ack_service

situation = SituationPublisher(node)
detection_ack_service = create_detection_ack_service(node)

# 상황을 시작하기로 결정한 코드에서 호출한다.
situation.start()

# 이후 상황을 종료하기로 결정한 코드에서 호출한다.
situation.end()
```

탐지 코드는 아래 서비스와 같은 이름·타입으로 호출합니다. 서비스 이름은 등록할 때 `service_name` 인자로 바꿀 수 있습니다.

```bash
ros2 service call /situation/detection_ack std_srvs/srv/Trigger "{}"
```

응답은 탐지 알림 요청의 수신 확인입니다. 탐지 대상 정보가 필요하면 요청 필드를 가진 서비스 타입을 합의해야 합니다. 상황 상태는 호출부가 `start()` 또는 `end()`를 호출할 때 바뀝니다.

## 실기기 목록에서 확인되지 않은 항목

| 회의 메모의 항목 | 확인할 내용 |
|---|---|
| `/{cam}/link` | 현장 상태와 상황 해제 기준을 합의합니다. |
| `/map` | 지도 발행자와 지도 용도를 확인합니다. RViz는 제공되는 지도 데이터를 표시하는 데 사용할 수 있습니다. |
| `/robot2/plan`, `/robot8/plan` | 두 로봇의 내비게이션을 실행한 환경에서 계획 경로 토픽의 실제 이름과 타입을 확인합니다. |
| `/events` | 이벤트 생산자와 저장 책임을 합의합니다. 이벤트를 만드는 코드가 DB에 직접 기록할 수 있습니다. |
| 배터리 10% 시 처리 | 배터리 읽기는 기존 토픽으로 가능합니다. 저전력 시 동작은 담당 팀의 정책이 필요합니다. |
