# AMR ROS 2 인터페이스

Jazzy에서 `ament_python`으로 빌드한다. ROS 패키지 이름은 `swat_interfaces`이다. 관제는 동일한 클래스를 직접 가져오며 토픽의 타입 이름과 서비스 요청 형식을 유지한다.

## 원본 타입

| 경로 | ROS 2 타입 |
|---|---|
| [Detection.msg](msg/Detection.msg) | `swat_interfaces/msg/Detection` |
| [MapObject.msg](msg/MapObject.msg) | `swat_interfaces/msg/MapObject` |
| [MapObjects.msg](msg/MapObjects.msg) | `swat_interfaces/msg/MapObjects` |
| [MissionState.msg](msg/MissionState.msg) | `swat_interfaces/msg/MissionState` |
| [TacticalStatus.msg](msg/TacticalStatus.msg) | `swat_interfaces/msg/TacticalStatus` |
| [TacticalTask.msg](msg/TacticalTask.msg) | `swat_interfaces/msg/TacticalTask` |
| [Target.msg](msg/Target.msg) | `swat_interfaces/msg/Target` |
| [DeclareEmergency.srv](srv/DeclareEmergency.srv) | `swat_interfaces/srv/DeclareEmergency` |

## 빌드와 확인

저장소 최상위에서 일반 빌드 또는 `--symlink-install`을 사용한다. 메시지 명세를 변경하면 관제와 AMR 모두 같은 명세로 다시 빌드한다.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to vanguard_interface
source install/setup.bash
ros2 interface package swat_interfaces
ros2 interface show swat_interfaces/msg/MissionState
ros2 interface show swat_interfaces/srv/DeclareEmergency
ros2 run swat_interfaces command --help
```

## 빌드 과정

1. `setup.py`는 `resource/rosidl_interfaces/swat_interfaces`에 적힌 원본 명세와 ROS 2 검색 인덱스를 설치한다.
2. `rosidl_build.py`가 Jazzy의 ROSIDL 생성기에 패키지 이름과 명세를 넘긴다. 중첩된 메시지와 서비스 요청·응답은 동일한 정의를 참조한다.
3. `setuptools`가 Python 클래스와 `rclpy` 통신에 필요한 타입 지원 라이브러리를 설치한다. Jazzy의 개발 패키지, Python 개발 헤더, NumPy, C·C++ 컴파일러가 필요하다. 소스에 생성물이나 사전 빌드된 바이너리를 보관하지 않는다.
4. 관제 패키지는 빌드할 때 이 패키지의 생성 규칙을 사용한다. 기존 `from swat_interfaces.msg import TacticalStatus`와 `from vanguard_interface import TacticalStatus`는 같은 클래스다.

## 통신과 시험

- 상태 토픽에는 `MissionState`와 `TacticalStatus`를 직접 발행한다. `/swat/start_patrol`과 `/swat/stop`의 기본 타입은 `std_srvs/srv/Trigger`다. 순찰 시작 서비스는 `enable_patrol=true`일 때만 등록된다.
- 좌표 서비스 `/swat/declare_emergency`는 기존 `float64 x, y`를 받고 `bool success, string message`를 돌려준다. 관제의 요청 번호는 로컬에서 응답을 대조하는 데 사용한다.
- `python3 -m pytest -q src/amr/swat_interfaces/test src/vanguard_interface/test`로 설치한 클래스, 중첩 배열, 서비스 요청·응답과 관제 구독을 시험한다. 시험용 서비스는 고유한 임시 이름으로 등록한다.
- 구버전 관제 장비를 연결하는 설정과 토픽 표는 [관제 인터페이스](../../vanguard_interface/README.md)에 있다.
