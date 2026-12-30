# VANGUARD TurtleBot ROS 2 인터페이스

`robot2`, `robot8`의 장비 데이터와 `cam1`, `cam2`의 압축 영상을 읽는 ROS 2 Jazzy용 `ament_python` 패키지입니다.

## 코드 위치

| 파일 | 역할 |
|---|---|
| `vanguard_interface/amr_sub.py` | 터틀봇 데이터와 CCTV 탐지를 받는 `AmrSubscriber(Node)`와 `main()` |
| `vanguard_interface/cam_sub.py` | CCTV 영상 구독을 전환하는 `CameraSubscriber(Node)`와 `main()` |

## 실행

저장소 루트에서 ROS 2 Jazzy 환경을 불러오고 패키지를 빌드합니다.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select vanguard_interface
source install/setup.bash
```

두 명령은 별도 터미널에서 실행합니다. 같은 빌드 환경을 각 터미널에 불러옵니다.

```bash
ros2 run vanguard_interface cam_sub
ros2 run vanguard_interface amr_sub
```

`cam_sub`는 CCTV 영상과 탐지에 따른 영상 구독 전환을 담당합니다. `amr_sub`는 두 로봇의 영상·오도메트리·배터리와 `/cam/detect` 원본 메시지를 받습니다. 두 노드는 처음 수신한 메시지를 로그로 알리고 최신 메시지를 보관합니다.

탐지 메시지 타입은 기본적으로 발행자가 공개한 타입을 사용합니다. CCTV 팀에서 타입을 확인한 뒤에는 두 실행 명령에 `--ros-args -p detection_msg_type:=<패키지>/msg/<이름>`을 추가해 시작과 동시에 구독을 등록할 수 있습니다.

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

빌드 후 호출하는 ROS 패키지에서 `vanguard_interface`를 실행 의존성으로 선언합니다. 아래는 호출부가 이미 보유한 `node`와 콜백을 사용하는 예시입니다. 필요한 데이터의 콜백만 넘겨도 됩니다.

```python
from vanguard_interface.amr_sub import subscribe_robot
from vanguard_interface.cam_sub import DetectionAwareWebcams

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
webcams = DetectionAwareWebcams(
    node,
    on_cam1_image=handle_cam1_image,
    on_cam2_image=handle_cam2_image,
    on_detection=handle_detection,
    detection_timeout_sec=2.0,
)
```

### 탐지에 따른 영상 구독 전환

1. 시작할 때 `/cam1/rgb/compressed`와 `/cam2/rgb/compressed`를 구독합니다.
2. CCTV가 발행하는 `/cam/detect` 메시지가 들어오면 이 객체가 등록한 영상 구독 두 개를 해제합니다.
3. 마지막 탐지 메시지 이후 `detection_timeout_sec` 동안 새 메시지가 없으면 두 영상 구독을 다시 등록합니다. 기본값은 2초입니다.

`/cam/detect`의 메시지 타입은 발행자가 ROS 그래프에 알린 타입을 사용합니다. 커스텀 타입이면 구독하는 환경에도 같은 메시지 패키지가 설치되어 있어야 합니다. 타입이 정해져 있으면 `detection_msg_type` 인자로 해당 메시지 클래스를 전달할 수 있습니다.

탐지 메시지가 한 번만 들어오면 기본 2초 뒤에 영상이 복구됩니다. 영상 구독을 계속 해제하려면 탐지 중에만 대기 시간보다 짧은 간격으로 탐지 메시지를 발행해야 합니다. 이 객체를 사용하면 두 영상에 대해 별도로 `subscribe_webcam()`을 호출할 필요가 없습니다. 필요할 때 `webcams.close()`로 이 객체가 등록한 타이머와 구독을 정리합니다.

## AMR에서 탐지 메시지 받기

AMR 노드는 CCTV가 발행하는 `/cam/detect`를 같은 이름과 타입으로 직접 구독합니다. `detection_msg_type`에는 CCTV에서 사용하는 실제 메시지 클래스를 전달합니다.

```python
from vanguard_interface.cam_sub import subscribe_detection

detection_subscription = subscribe_detection(
    amr_node,
    detection_msg_type,
    on_detection=handle_detection,
)
```

같은 AMR 노드에서 `DetectionAwareWebcams`로 영상 구독 전환도 처리한다면, 그 객체의 `on_detection`에 AMR 처리 함수를 등록하면 됩니다. 두 방식 모두 CCTV가 보낸 메시지를 원래 타입과 내용으로 처리 함수에 전달합니다.

## 실기기 목록에서 확인되지 않은 항목

| 회의 메모의 항목 | 확인할 내용 |
|---|---|
| `/{cam}/link` | 현장 상태와 상황 해제 기준을 합의합니다. |
| `/map` | 지도 발행자와 지도 용도를 확인합니다. RViz는 제공되는 지도 데이터를 표시하는 데 사용할 수 있습니다. |
| `/robot2/plan`, `/robot8/plan` | 두 로봇의 내비게이션을 실행한 환경에서 계획 경로 토픽의 실제 이름과 타입을 확인합니다. |
| `/events` | 이벤트 생산자와 저장 책임을 합의합니다. 이벤트를 만드는 코드가 DB에 직접 기록할 수 있습니다. |
| 배터리 10% 시 처리 | 배터리 읽기는 기존 토픽으로 가능합니다. 저전력 시 동작은 담당 팀의 정책이 필요합니다. |
