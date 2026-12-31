# TurtleBot 4 두 대의 ROS 2 토픽과 노드

팀에서 공유한 `ros2 topic list`와 `ros2 node list` 출력 기준이다. 두 로봇 모두 같은 종류의 토픽 43개와 노드 10개를 사용한다. 아래 표에서 담당 로봇의 열을 골라 전체 경로를 복사하면 된다.

| 구분 | `/robot2` | `/robot8` | 네임스페이스 밖 | 합계 |
| --- | ---: | ---: | ---: | ---: |
| 토픽 | 43 | 43 | 3 | **89** |
| 노드 | 10 | 10 | 2 | **22** |

## 자주 찾는 토픽

| 확인할 항목 | robot2 | robot8 |
| --- | --- | --- |
| 주행 속도 명령 | `/robot2/cmd_vel` | `/robot8/cmd_vel` |
| 위치와 속도 추정값 | `/robot2/odom` | `/robot8/odom` |
| LiDAR 거리 데이터 | `/robot2/scan` | `/robot8/scan` |
| RGB 영상 | `/robot2/oakd/rgb/image_raw` | `/robot8/oakd/rgb/image_raw` |
| RGB 미리보기 | `/robot2/oakd/rgb/preview/image_raw` | `/robot8/oakd/rgb/preview/image_raw` |
| 스테레오 영상 | `/robot2/oakd/stereo/image_raw` | `/robot8/oakd/stereo/image_raw` |

## 전체 토픽 목록

표의 용도는 이름을 기준으로 정리했다. 실제 메시지 타입과 발행·구독 노드는 문서 하단의 명령으로 확인할 수 있다.

### 주행 명령과 로봇 상태 (6개씩)

| 용도 | robot2 | robot8 |
| --- | --- | --- |
| 주행 속도 명령 | `/robot2/cmd_vel` | `/robot8/cmd_vel` |
| 타임스탬프가 없는 속도 명령 | `/robot2/cmd_vel_unstamped` | `/robot8/cmd_vel_unstamped` |
| 오도메트리로 추정한 위치, 자세, 속도 | `/robot2/odom` | `/robot8/odom` |
| 바퀴 상태 | `/robot2/wheel_status` | `/robot8/wheel_status` |
| 배터리 잔량과 전원 상태 | `/robot2/battery_state` | `/robot8/battery_state` |
| 도킹 상태 | `/robot2/dock_status` | `/robot8/dock_status` |

### 거리·관성 센서 (3개씩)

| 용도 | robot2 | robot8 |
| --- | --- | --- |
| LiDAR의 각도별 거리 측정값 | `/robot2/scan` | `/robot8/scan` |
| 로봇 본체의 관성 측정값 | `/robot2/imu` | `/robot8/imu` |
| OAK-D 카메라의 관성 측정값 | `/robot2/oakd/imu/data` | `/robot8/oakd/imu/data` |

### 로봇 모델과 좌표계 (4개씩)

| 용도 | robot2 | robot8 |
| --- | --- | --- |
| 로봇의 링크와 관절 구조를 정의한 모델 | `/robot2/robot_description` | `/robot8/robot_description` |
| 관절별 위치와 속도 등 현재 상태 | `/robot2/joint_states` | `/robot8/joint_states` |
| 시간에 따라 변하는 좌표계 간 변환 | `/robot2/tf` | `/robot8/tf` |
| 고정된 좌표계 간 변환 | `/robot2/tf_static` | `/robot8/tf_static` |

### 조이스틱과 본체 버튼 (4개씩)

| 용도 | robot2 | robot8 |
| --- | --- | --- |
| 조이스틱 축과 버튼 입력 | `/robot2/joy` | `/robot8/joy` |
| 조이스틱 피드백 제어 | `/robot2/joy/set_feedback` | `/robot8/joy/set_feedback` |
| 로봇 베이스의 버튼 상태 | `/robot2/interface_buttons` | `/robot8/interface_buttons` |
| 조작 패널의 버튼 입력 | `/robot2/hmi/buttons` | `/robot8/hmi/buttons` |

### 표시 장치와 소리 (5개씩)

| 용도 | robot2 | robot8 |
| --- | --- | --- |
| 오디오 재생 명령 | `/robot2/cmd_audio` | `/robot8/cmd_audio` |
| 라이트 링 제어 명령 | `/robot2/cmd_lightring` | `/robot8/cmd_lightring` |
| 조작 패널의 화면 표시 데이터 | `/robot2/hmi/display` | `/robot8/hmi/display` |
| 화면에 표시할 메시지 | `/robot2/hmi/display/message` | `/robot8/hmi/display/message` |
| 조작 패널의 LED 제어 | `/robot2/hmi/led` | `/robot8/hmi/led` |

### 진단과 시스템 정보 (3개씩)

| 용도 | robot2 | robot8 |
| --- | --- | --- |
| 해당 로봇의 진단 정보 | `/robot2/diagnostics` | `/robot8/diagnostics` |
| 로봇 기능 호출 관련 정보 | `/robot2/function_calls` | `/robot8/function_calls` |
| 로봇의 IP 주소 정보 | `/robot2/ip` | `/robot8/ip` |

### OAK-D RGB 원본 (6개씩)

| 용도 | robot2 | robot8 |
| --- | --- | --- |
| 카메라 보정 정보와 영상 크기 | `/robot2/oakd/rgb/camera_info` | `/robot8/oakd/rgb/camera_info` |
| 원본 영상 | `/robot2/oakd/rgb/image_raw` | `/robot8/oakd/rgb/image_raw` |
| 압축 영상 | `/robot2/oakd/rgb/image_raw/compressed` | `/robot8/oakd/rgb/image_raw/compressed` |
| 깊이 영상용 압축 전송 경로 | `/robot2/oakd/rgb/image_raw/compressedDepth` | `/robot8/oakd/rgb/image_raw/compressedDepth` |
| Theora 영상 전송 경로 | `/robot2/oakd/rgb/image_raw/theora` | `/robot8/oakd/rgb/image_raw/theora` |
| Zstandard 압축 전송 경로 | `/robot2/oakd/rgb/image_raw/zstd` | `/robot8/oakd/rgb/image_raw/zstd` |

### OAK-D RGB 미리보기 (6개씩)

| 용도 | robot2 | robot8 |
| --- | --- | --- |
| 카메라 보정 정보와 영상 크기 | `/robot2/oakd/rgb/preview/camera_info` | `/robot8/oakd/rgb/preview/camera_info` |
| 원본 영상 | `/robot2/oakd/rgb/preview/image_raw` | `/robot8/oakd/rgb/preview/image_raw` |
| 압축 영상 | `/robot2/oakd/rgb/preview/image_raw/compressed` | `/robot8/oakd/rgb/preview/image_raw/compressed` |
| 깊이 영상용 압축 전송 경로 | `/robot2/oakd/rgb/preview/image_raw/compressedDepth` | `/robot8/oakd/rgb/preview/image_raw/compressedDepth` |
| Theora 영상 전송 경로 | `/robot2/oakd/rgb/preview/image_raw/theora` | `/robot8/oakd/rgb/preview/image_raw/theora` |
| Zstandard 압축 전송 경로 | `/robot2/oakd/rgb/preview/image_raw/zstd` | `/robot8/oakd/rgb/preview/image_raw/zstd` |

### OAK-D 스테레오 (6개씩)

| 용도 | robot2 | robot8 |
| --- | --- | --- |
| 카메라 보정 정보와 영상 크기 | `/robot2/oakd/stereo/camera_info` | `/robot8/oakd/stereo/camera_info` |
| 원본 영상 | `/robot2/oakd/stereo/image_raw` | `/robot8/oakd/stereo/image_raw` |
| 압축 영상 | `/robot2/oakd/stereo/image_raw/compressed` | `/robot8/oakd/stereo/image_raw/compressed` |
| 깊이 영상용 압축 전송 경로 | `/robot2/oakd/stereo/image_raw/compressedDepth` | `/robot8/oakd/stereo/image_raw/compressedDepth` |
| Theora 영상 전송 경로 | `/robot2/oakd/stereo/image_raw/theora` | `/robot8/oakd/stereo/image_raw/theora` |
| Zstandard 압축 전송 경로 | `/robot2/oakd/stereo/image_raw/zstd` | `/robot8/oakd/stereo/image_raw/zstd` |

### 두 로봇의 네임스페이스 밖에 있는 토픽 (3개)

| 토픽 | 용도 |
| --- | --- |
| `/diagnostics` | 전역 경로에 발행되는 진단 정보 |
| `/parameter_events` | 노드 파라미터의 추가·변경·삭제 이벤트 |
| `/rosout` | ROS 2 노드의 로그 메시지 |

## 전체 노드 목록

### 로봇별 노드 (10개씩)

| 용도 | robot2 | robot8 |
| --- | --- | --- |
| TurtleBot 4의 주요 기능과 상태 관리 | `/robot2/turtlebot4_node` | `/robot8/turtlebot4_node` |
| 본체 하드웨어와 조작 패널 연동 | `/robot2/turtlebot4_base_node` | `/robot8/turtlebot4_base_node` |
| Create 3 베이스의 ROS 2 데이터 중계 | `/robot2/create3_repub` | `/robot8/create3_repub` |
| LiDAR 센서 연동 | `/robot2/rplidar_composition` | `/robot8/rplidar_composition` |
| OAK-D 카메라 및 센서 데이터 처리 | `/robot2/oakd` | `/robot8/oakd` |
| OAK-D 관련 컴포넌트 실행 | `/robot2/oakd_container` | `/robot8/oakd_container` |
| 관절 상태 발행 | `/robot2/joint_state_publisher` | `/robot8/joint_state_publisher` |
| 로봇 모델과 관절 상태를 바탕으로 좌표 변환 발행 | `/robot2/robot_state_publisher` | `/robot8/robot_state_publisher` |
| 리눅스 조이스틱 입력 처리 | `/robot2/joy_linux_node` | `/robot8/joy_linux_node` |
| 조이스틱 입력을 주행 속도 명령으로 변환 | `/robot2/teleop_twist_joy_node` | `/robot8/teleop_twist_joy_node` |

### 네임스페이스 밖의 노드 (2개)

공유한 출력에는 실행을 관리하는 `/launch_ros_4444`와 `/launch_ros_4741`이 있다. 이름 뒤의 숫자는 실행할 때 달라질 수 있다. 각 노드가 어느 로봇에 해당하는지는 목록만으로 구분하기 어렵다.

## 터미널에서 연결 상태 확인하기

아래 예시는 robot2 기준이다. robot8을 확인할 때는 경로 앞의 `/robot2/`를 `/robot8/`로 바꾼다.

```bash
# 두 속도 명령 토픽의 메시지 타입, 발행자, 구독자, QoS 비교
ros2 topic info -v /robot2/cmd_vel
ros2 topic info -v /robot2/cmd_vel_unstamped

# 카메라 노드가 발행하고 구독하는 토픽 확인
ros2 node info /robot2/oakd

# RGB 영상 수신 주기 확인 (Ctrl+C로 종료)
ros2 topic hz /robot2/oakd/rgb/image_raw

# 오도메트리 메시지 한 건 확인
ros2 topic echo /robot2/odom --once
```

토픽이 목록에 있어도 실제 데이터가 들어오는지는 별도로 확인해야 한다. 특히 카메라의 압축 전송 경로를 사용할 때는 해당 경로에서 영상이 수신되는지 확인한다.
