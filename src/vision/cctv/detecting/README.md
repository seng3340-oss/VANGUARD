# CCTV 1차 통합 Lab (VANGUARD)
기준 main: e5a82ee523351a3c92e91c891dcc00b05517dff7 (GitHub 조회).
이 패키지는 동의한 참여자와 모형 물체를 이용한 통제된 테스트 및 운영자 화면 검증용이다. 실제 인원의 위협 여부 확정과 로봇 이동·출동 명령은 구현하지 않는다. 도메인 99는 분리된 Lab 환경이고, 도메인 8은 두 AMR의 정지 도킹 사이클에 실제 웹캠 이벤트를 전달하는 환경이다.

## 범위와 설계
- ament_python / rclpy, 단일 cam1. 원본 영상 640x480, 모델 추론 imgsz=640.
- Map Lab V4의 Floor/MetricEstimator를 재사용. H V3 후보는 독립 검증이 없으므로 보정점 convex hull 및 free cell로 제한. ROI 파일 선택 가능. 발이 가려져도 검출될 수 있으므로 운영자 검증 필요. 예측 및 외삽 좌표는 ROS 유효 좌표로 발행하지 않는다.
- 두 YOLO11s 추론, BoT-SORT T3의 변경값(high=.35, new=.45) 적용. 기타 값은 설치된 Ultralytics 기본 설정; person_conf=.1, person_iou=.7, object_conf=.35는 초기값이므로 기존 현장 프로파일과 비교 후 확정. 최초 물체 검출 프레임에서 가장 높은 검출 신뢰도의 물체 중심과 각 사람 Bounding Box 사이 최단 거리를 계산해 최소 거리의 Tracking ID를 한 번 지정한다. 최단 거리가 같으면 중심점 거리, ID 순으로 결정한다. 최초 프레임에 유효한 ID가 없으면 해당 검출 구간에서는 지정하지 않는다. 활성 상황 중에는 물체가 사라지거나 재검출되더라도 ID를 교체하지 않고 LOST 후 복귀하지 않는다. 종료 후 물체 미검출 프레임을 한 번 관측해야 새 검출 구간을 시작한다. confidence=0은 사람-물체 신뢰도가 미정임을 뜻한다(검출 점수와 구분).
- 영상 발행 10Hz, 검출 5Hz 목표. 하나의 캡처/추론 작업자와 별도 ROS 타이머. 실제 GPU 부하에 따라 영상도 10Hz 미만일 수 있음. 각 프레임 수신 시각 저장, 최신 프레임만 발행. 종료 후 영상 유지. 관측 부재 즉시 position_valid=false, 1초 후 LOST, 기존 좌표 유지. 경로 300개 유효 관측 제한. GUI 경로는 무효 프레임에서 선을 끊는다.
- 실시간 UDP/DDS 연결 및 물리 위치 정확도는 검증 전. 실제 영상 입력은 연결된 웹캠 전용이며 파일 재생 입력은 제거했다.
- 공개 저장소에 가중치(.pt), 개인 촬영 영상/이미지, 실제 SLAM 맵 및 캘리브레이션, 학습 데이터, 가상환경을 넣지 않는다.

## 인터페이스
현재 GitHub main의 팀 수신기는 std_msgs/msg/String JSON 계약을 사용한다. 기본 interface=json으로 실행한다. legacy typed 모드는 별도 detecting_interfaces 패키지가 설치된 환경에서만 사용할 수 있으며 현재 팀 통합에는 사용하지 않는다.

| Topic / service | typed | json |
|---|---|---|
| /cam1/rgb/compressed | sensor_msgs/msg/CompressedImage | 동일 |
| /cam/detect | detecting_interfaces/msg/ThreatTrackArray | std_msgs/msg/String |
| /detecting/end_situation | detecting_interfaces/srv/EndSituation | std_msgs/msg/String |
| /detecting/end_situation/response | 서비스 응답 | std_msgs/msg/String |

종료 직후에는 수신측 캐시를 비우기 위해 빈 tracks를 한 번 발행한다(이후 침묵). JSON 요청 UUID는 최대 256개 캐시. JSON 스키마는 CCTV_Task_ROS_Interface.md의 헤더/track/path 구조와 동일. 현재 package.xml의 기본 의존성은 표준 Python ROS 메시지만 포함한다.

## 설치(3060 노트북)
기존 ROKEY_Webcam/webcam_ws/.venv의 CUDA/Ultralytics/OpenCV/Numpy/Pillow/PyYAML 및 ROS Jazzy rclpy를 사용. 새 CUDA 설치 불필요.
VANGUARD 루트에서:
```bash
source /opt/ros/jazzy/setup.bash
source ~/ROKEY_Webcam/webcam_ws/.venv/bin/activate
python -c "import rclpy, cv2, torch, ultralytics, yaml, PIL; print(torch.cuda.is_available())"
# colcon이 없다면 sudo apt install python3-colcon-common-extensions
python /usr/bin/colcon build --symlink-install --packages-up-to detecting vanguard_interface
source install/setup.bash
export ROS_DOMAIN_ID=99
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
```
colcon이 다른 위치에 설치되어 있으면 해당 경로 사용. venv와 ROS가 Python 3.12 ABI를 공유해야 한다.

### 1. Fake 통신
터미널 A (위 환경 동일):
```bash
ros2 run detecting detecting_node --ros-args -p mode:=fake
```
터미널 B (source/환경 동일):
```bash
ros2 run vanguard_interface cam_sub
```
터미널 C:
```bash
ros2 topic echo /cam/detect --once
ros2 topic hz /cam1/rgb/compressed
# 측정 중 Ctrl+C
# echo에서 받은 situation_id 정수로 SID를 교체
SID=123
RID=$(python -c 'import uuid; print(uuid.uuid4())')
ros2 topic echo /detecting/end_situation/response
# 응답 echo는 별도 터미널에서 실행하고 아래 요청을 발행
ros2 topic pub --once /detecting/end_situation std_msgs/msg/String "{data: '{\"request_id\":\"$RID\",\"situation_id\":$SID}'}"
```
성공 응답 이후 빈 tracks 1건, 새 상황 없음, 영상 계속 발행을 확인. Fake 좌표는 합성 데이터이며 물리 좌표가 아니다. 두 PC 시험은 로봇과 분리된 전용 테스트 네트워크/Domain 99에서 양쪽 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET로 설정하고 발행기에 -p allow_lab_network:=true를 추가한다. 운영 로봇 및 출동 노드는 연결하지 않는다.

### 2. 실제 웹캠 / 통제된 Lab
모델 가중치는 기존 로컬 경로에서 사용한다. handgun ZIP의 best.pt는 별도 추출 후 다음 경로에 두거나 인자를 변경.
```bash
R="$HOME/ROKEY_Webcam"
ros2 run detecting detecting_node --ros-args \
  -p mode:=live -p camera:=2 -p confirm_geometry:=true \
  -p person_model:="$R/training_ws/runs/train/crowdhuman_v2_e50/weights/best.pt" \
  -p handgun_model:="$R/training_ws/runs/train/handgun_v1_yolo11s_e50/weights/best.pt" \
  -p calibration:="$R/webcam_ws/calibration/cam1/homography_v3_candidate.yaml" \
  -p map_yaml:="$R/webcam_ws/maps/SWAT_map/SWAT_map.yaml"
```
실제 해상도/카메라 위치/렌즈/줌/미러가 V3 보정과 동일할 때만 confirm_geometry를 true로 지정. 해당 카메라 인덱스 확인(v4l2-ctl --list-devices). ROI 파일이 있을 경우 -p occlusion_roi:=/absolute/path.yaml 추가. GUI가 필요 없으면 -p show_gui:=false 추가. 카메라에서 최초 후보가 지정되면 SELECTED 표시와 로그를 확인한다. Q 종료 시 영상 소스만 종료하고 서버는 LOST 상태 및 종료 요청 처리 유지; Ctrl+C로 노드 종료. 새 상황은 종료 후 물체가 검출되지 않는 프레임을 거쳐 새 검출이 발생해야 시작한다. 미검증 후보를 실제 대응 또는 로봇의 주행 목표로 전달하지 않는다.

### 실물 도킹 시험용 도메인 8

웹캠 실행 터미널에서 `source /etc/turtlebot4_discovery/setup.bash`와 `source ~/rokey_ws/install/setup.bash`를 실행하고 `echo "$ROS_DOMAIN_ID"`가 8인지 확인한다. 위 실제 웹캠 실행 예시와 동일한 모델·보정·카메라 설정, `mode:=live`, `interface:=json`을 사용한다. 팀의 웹캠 가상환경을 사용할 때는 그 환경의 Python으로 설치된 detecting 노드를 실행한다. 도메인 8에서는 fake 입력이 거부되며 `allow_lab_network`는 필요하지 않다.

Task Manager와 두 patrol이 준비되어 있으면 새 TRACKING 상황이 들어오는 시점에 두 로봇이 언도킹한다. 발행자는 이벤트 ID와 상태를 기존 스키마로 전달하고, 도메인 8의 지도 위치는 무효로 표시하며 경로는 빈 배열로 보낸다. 카메라 보정과 로컬 화면은 기존 설정을 사용한다. 도메인 99에서는 기존 Lab 메시지 형식을 유지한다.

### 3. JSON 통신 확인
기본 모드 그대로 실행한다.
```bash
ros2 topic echo /cam/detect std_msgs/msg/String --once
ros2 topic echo /detecting/end_situation/response std_msgs/msg/String
```
별도 터미널에서 상황 ID를 실제 echo 값으로 교체하고 요청 발행.
```bash
SID=123
RID=$(python -c 'import uuid; print(uuid.uuid4())')
ros2 topic pub --once /detecting/end_situation std_msgs/msg/String "{data: '{\"request_id\":\"$RID\",\"situation_id\":$SID}'}"
```

## 오프라인 테스트
```bash
cd src/vision/cctv/detecting
python -m unittest discover -s test -v
python -m compileall -q detecting
```
ROS, CUDA 없이 상태와 기하학 검증. 실제 ROS 빌드, 토픽 주기, 모델 실시간 속도는 노트북에서 검증 필요.


## 로컬 동영상 재생 테스트 (ROS 미사용)

실제 노드의 웹캠 입력은 변경하지 않는다. 별도 모듈 `detecting.video_test`로 영상 파일을 재생해
동일한 YOLO 모델, BoT-SORT, 최초 1회 선택 및 ID 고정 로직을 검증한다.
기존 모델 가중치 해시 검사와 추론 설정도 그대로 적용한다.

VANGUARD 디렉터리에서 기존 CUDA/Ultralytics/OpenCV 가상환경을 활성화한 후:

```bash
cd src/vision/cctv/detecting
R="$HOME/ROKEY_Webcam"
VIDEO="$HOME/Videos/test.mp4"  # 실제 파일 경로로 변경

python -m detecting.video_test \
  --video "$VIDEO" \
  --person-model "$R/training_ws/runs/train/crowdhuman_v2_e50/weights/best.pt" \
  --handgun-model "$R/training_ws/runs/train/handgun_v1_yolo11s_e50/weights/best.pt" \
  --device 0 \
  --report "runs/video_test_$(date +%Y%m%d_%H%M%S).jsonl"
```

- 지도 없이 검출, 최초 선정, 추적 상태만 확인한다. 지도 좌표 유효 값은 발행하지 않는다.
- Homography 및 Kalman Filter도 확인하려면 위 명령어 뒤에 `--calibration`과 `--map-yaml`을 함께 추가한다.
  영상의 실제 촬영 카메라 위치와 해상도가 캘리브레이션과 동일해야 한다.
- GUI: 선택된 ID는 녹색 SELECTED, 상태는 상단 표시. Q 또는 Esc를 누르면 종료한다.
- `--no-gui`: 화면 없이 시험. `--max-frames 300`: 최대 300프레임 처리.
- `--fps`: 영상 FPS 메타데이터가 틀렸거나 누락된 경우 직접 설정.
- 프레임 시간은 원본의 명목 FPS로 계산하며, 실제 GPU 처리 지연은 JSONL의 processing_ms로 별도 기록한다.
- JSONL은 프레임별 선택 ID, 검출 수, 추적 상태, 유효 위치 및 좌표, 처리 시간, 경로를 포함한다.
- 동일 파일에 덮어쓰지 않는다. 종료 시 프레임 수, 선택 횟수, 마지막 상태 및 처리 FPS가 출력된다.
- 동영상 테스트에서는 ROS 노드 및 통신을 실행하지 않으며, 하나의 영상에서는 상황 종료 없이 최초 선택만 유지한다.
