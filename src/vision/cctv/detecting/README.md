# CCTV 1차 통합 Lab (VANGUARD)
기준 main: e5a82ee523351a3c92e91c891dcc00b05517dff7 (GitHub 조회).
이 패키지는 동의한 참여자와 모형 물체를 이용한 통제된 테스트 및 운영자 화면 검증용이다. 실제 인원의 위협 여부 확정과 로봇 이동·출동 명령은 구현하지 않는다. 실제 AMR 구동 노드를 함께 실행하지 않는다.

## 범위와 설계
- ament_python / rclpy, 단일 cam1. 원본 영상 640x480, 모델 추론 imgsz=640.
- Map Lab V4의 Floor/MetricEstimator를 재사용. H V3 행렬을 변경하지 않고 카메라 시야 내 SLAM 자유 셀 전체를 대상으로 사용한다. 보정점 다각형은 행렬의 투영 분기 검증에만 사용한다. ROI 파일 선택 가능. 독립 실측 검증은 아직 없으며 예측 및 무효 좌표는 ROS 유효 좌표로 발행하지 않는다.
- YOLO26s-Pose 사람 모델과 기존 YOLO11s 물체 검출 모델을 사용하며, BoT-SORT T3의 변경값(high=.35, new=.45) 적용. 기타 값은 설치된 Ultralytics 기본 설정; person_conf=.1, person_iou=.7, object_conf=.35는 초기값이므로 기존 현장 프로파일과 비교 후 확정. 최초 물체 검출 프레임에서 가장 높은 검출 신뢰도의 물체 중심과 각 사람 Bounding Box 사이 최단 거리를 계산해 최소 거리의 Tracking ID를 한 번 지정한다. 최단 거리가 같으면 중심점 거리, ID 순으로 결정한다. 최초 프레임에 유효한 ID가 없으면 해당 검출 구간에서는 지정하지 않는다. 활성 상황 중에는 물체가 사라지거나 재검출되더라도 ID를 교체하지 않고 LOST 후 복귀하지 않는다. 종료 후 물체 미검출 프레임을 한 번 관측해야 새 검출 구간을 시작한다. confidence=0은 사람-물체 신뢰도가 미정임을 뜻한다(검출 점수와 구분).
- 영상 발행 10Hz, 검출 5Hz 목표. 하나의 캡처/추론 작업자와 별도 ROS 타이머. 실제 GPU 부하에 따라 영상도 10Hz 미만일 수 있음. 각 프레임 수신 시각 저장, 최신 프레임만 발행. 종료 후 영상 유지. 관측 부재 즉시 position_valid=false, 1초 후 LOST, 기존 좌표 유지. 경로 300개 유효 관측 제한. GUI 경로는 무효 프레임에서 선을 끊는다.
- 실시간 UDP/DDS 연결 및 물리 위치 정확도는 검증 전. 실제 영상 입력은 연결된 웹캠 전용이며 파일 재생 입력은 제거했다.
- 패키지의 `assets/`에는 기존 원본 모델 2개와 YOLO26s-Pose 가중치(팀 배포 및 라이선스 확인 필요), 보정 YAML과 기준 이미지, 지도 YAML과 PGM만 포함한다. 모델은 Git LFS를 사용한다. 개인 촬영 영상, 학습 데이터, 가상환경과 기타 자료는 포함하지 않는다.

## 자산 구성 및 검증
```text
assets/
├── models/crowdhuman_v2_e50/weights/best.pt
├── models/handgun_v1_yolo11s_e50/weights/best.pt
├── models/yolo26s_pose/weights/yolo26s-pose.pt
├── calibration/cam1/homography_v3_candidate.yaml
│   └── YAML이 참조하는 기준 이미지 (원래 상대경로 유지)
├── maps/SWAT_map/SWAT_map.yaml
│   └── YAML이 참조하는 PGM (원래 상대경로 유지)
└── SHA256SUMS
```
최초 자산 준비(기존 ROKEY_Webcam이 있는 개발 PC에서만):
```bash
python src/vision/cctv/detecting/tools/prepare_assets.py --source "$HOME/ROKEY_Webcam"
python src/vision/cctv/detecting/tools/prepare_assets.py --check
```
복사 시 모델, 지도 및 기준 이미지의 기존 SHA-256을 검사하며 YAML은 수정하지 않는다.
기본 Pose 모델 경로는 패키지의 `assets/models/yolo26s_pose/weights/yolo26s-pose.pt`이며,
기존 CrowdHuman 가중치는 호환성을 위해 유지한다. 개인 홈 디렉터리의 ROKEY_Webcam에 의존하지 않는다.
기존 체크아웃에서는 Git LFS로 가중치를 내려받은 뒤 `--check`를 실행한다.
기존 자산이 다른 상태에서는 `--source`로 덮어쓰지 않는다.
패키지 설치 시에도 상대 디렉터리를 유지한다. 실제 카메라 설치 위치와 보정 당시 기하가 일치해야 한다.

## 인터페이스
현재 GitHub main의 팀 수신기는 std_msgs/msg/String JSON 계약을 사용한다. 기본 interface=json으로 실행한다. legacy typed 모드는 별도 detecting_interfaces 패키지가 설치된 환경에서만 사용할 수 있으며 현재 팀 통합에는 사용하지 않는다.

| Topic / service | typed | json |
|---|---|---|
| /cam1/rgb/compressed | sensor_msgs/msg/CompressedImage | 동일 |
| /cam/detect | detecting_interfaces/msg/ThreatTrackArray | std_msgs/msg/String |
| /detecting/start_situation | vanguard_interface/srv/StartSituation | vanguard_interface/srv/StartSituation |
| /detecting/end_situation | detecting_interfaces/srv/EndSituation | std_msgs/msg/String |
| /detecting/end_situation/response | 서비스 응답 | std_msgs/msg/String |

종료 직후에는 수신측 캐시를 비우기 위해 빈 tracks를 한 번 발행한다(이후 침묵). JSON 요청 UUID는 최대 256개 캐시. JSON 스키마는 CCTV_Task_ROS_Interface.md의 헤더/track/path 구조와 동일. 현재 package.xml에는 표준 Python ROS 메시지와 ament 패키지 경로 조회 의존성이 포함된다.

## 설치(3060 노트북)
ROS Jazzy 및 Python 3.12, Ultralytics/OpenCV/Numpy/Pillow/PyYAML, PyTorch가 설치된 환경을 사용한다. CPU 실행도 가능하다. GPU 사용 시 환경에 맞는 CUDA/PyTorch를 설치한다. 다른 PC에는 별도로 ROKEY_Webcam 워크스페이스를 설치할 필요가 없으며 Git LFS로 실제 모델 파일을 내려받아야 한다.
VANGUARD 루트에서:
```bash
source /opt/ros/jazzy/setup.bash
# 사용 중인 Python 3.12 가상환경을 활성화한 뒤 실행
git lfs install
git lfs pull
python src/vision/cctv/detecting/tools/prepare_assets.py --check
python -c "import rclpy, cv2, torch, ultralytics, yaml, PIL; print(torch.cuda.is_available())"
# colcon이 없다면 sudo apt install python3-colcon-common-extensions
python /usr/bin/colcon build --packages-up-to detecting vanguard_interface
# 현재 터미널에 방금 빌드한 VANGUARD 패키지를 추가한다.
source ./install/local_setup.bash

# 두 경로가 모두 현재 VANGUARD의 install 디렉터리 아래인지 확인한다.
ros2 pkg prefix detecting
python -c 'from importlib.util import find_spec; print(find_spec("detecting.node").origin)'
export ROS_DOMAIN_ID=8
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
```
빌드만으로는 현재 터미널의 ROS 환경이 바뀌지 않는다. 새 터미널에서도 ROS Jazzy와 Python 가상환경을 준비한 뒤 VANGUARD 루트에서 `source ./install/local_setup.bash`를 실행한다.

위 두 명령 중 하나라도 `rokey_ws` 등 다른 워크스페이스를 가리키면 `~/.bashrc`에서 같은 이름의 패키지가 있는 워크스페이스를 자동으로 불러오는 줄을 확인한다. VANGUARD용 터미널에서는 그 줄을 비활성화하고 새 터미널을 열어 위의 환경 설정과 경로 확인을 반복한다.

colcon이 다른 위치에 설치되어 있으면 해당 경로 사용. venv와 ROS가 Python 3.12 ABI를 공유해야 한다.

### 관제의 상황 발생 버튼

1. `/cam/detect`가 마지막으로 발행된 직후 상황 ID와 위치, 좌표계, 관측 시각을 잠금 안에서 복사한다. 영상은 그대로 발행한다.
2. 기본 JSON 모드와 typed 모드 모두 [StartSituation 서비스](../../../vanguard_interface/srv/StartSituation.srv)를 제공한다. 응답의 `situation`은 [Situation.msg](../../../vanguard_interface/msg/Situation.msg)이며, `situation_id`와 `position`을 포함한다. 활성 상황 ID와 다른 요청, 최초 발행 전 요청, 최신 위치가 유효하지 않은 요청은 거절한다. 마지막 좌표가 무효인 경우 유효한 새 관측을 기다린다.
3. 요청이 성공하면 탐지 발행만 멈춘다. 같은 ID를 다시 요청하면 최초에 확정한 위치를 반환한다. 종료할 때 빈 배열을 한 번 보내 다음 탐지 구간과 구분한다. 서비스는 녹화와 장비의 영상 전송 주기에 영향을 주지 않는다.
4. 아래 합성 시험에서 `SID`를 확인한 후 종료 요청 전에 같은 터미널에서 다음을 실행한다.

```bash
ros2 service type /detecting/start_situation
ros2 service call /detecting/start_situation vanguard_interface/srv/StartSituation "{situation_id: $SID}"
```

관제 FastAPI가 서비스 응답을 받으면 열린 관제 화면 전체에서 좌표를 공유한다. CLI에서 직접 호출하면 응답은 해당 CLI로 돌아가며 관제는 토픽 미수신으로 표시한다. 재시도는 동일 ID를 사용한다.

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
성공 응답 이후 빈 tracks 1건, 새 상황 없음, 영상 계속 발행을 확인. Fake 좌표는 합성 데이터이며 물리 좌표가 아니다. 두 PC 시험은 로봇과 분리된 전용 테스트 네트워크/Domain 8에서 양쪽 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET로 설정하고 발행기에 -p allow_lab_network:=true를 추가한다. 운영 로봇 및 출동 노드는 연결하지 않는다.

### 2. 실제 웹캠 / 통제된 Lab
패키지에 설치된 자산을 자동 탐색한다. 기존 사용자 지정 파일이 필요한 경우 ROS 파라미터로 덮어쓸 수 있다.
```bash
ros2 run detecting detecting_node --ros-args \
  -p mode:=live -p camera:=2 -p confirm_geometry:=true -p device:=cpu
```
실제 해상도/카메라 위치/렌즈/줌/미러가 V3 보정과 동일할 때만 confirm_geometry를 true로 지정. 해당 카메라 인덱스 확인(v4l2-ctl --list-devices). ROI 파일이 있을 경우 -p occlusion_roi:=/absolute/path.yaml 추가. GUI가 필요 없으면 -p show_gui:=false 추가. 카메라에서 최초 후보가 지정되면 SELECTED 표시와 로그를 확인한다. Q 종료 시 영상 소스만 종료하고 서버는 LOST 상태 및 종료 요청 처리 유지; Ctrl+C로 노드 종료. 새 상황은 종료 후 물체가 검출되지 않는 프레임을 거쳐 새 검출이 발생해야 시작한다. 미검증 후보를 실제 대응 또는 로봇의 주행 목표로 전달하지 않는다.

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
VIDEO="$HOME/Videos/test.mp4"  # 실제 파일 경로로 변경

python -m detecting.video_test \
  --video "$VIDEO" \
  --device 0 \
  --report "runs/video_test_$(date +%Y%m%d_%H%M%S).jsonl"
```

- 패키지에 유효한 지도 파일이 존재하면 기본으로 지도 처리를 적용한다. `--no-map`을 지정하면 검출 및 추적 상태만 확인한다.
- 설치된 지도 대신 다른 자산을 사용하려면 `--calibration`과 `--map-yaml`을 함께 지정한다.
  영상의 실제 촬영 카메라 위치와 해상도가 캘리브레이션과 동일해야 한다.
- 지도 사용 시 실시간/녹화 모두 SLAM 자유 셀 전체의 유효 관측 좌표를 녹색으로 표시한다.
  지도 외부, 장애물, 미탐색 셀, 무효·예측 구간은 표시 및 유효 좌표에서 제외한다.
  녹화 영상은 전체 경로를 화면에 보존한다. `--full-map`은 기존 실행 명령어 호환용이며 기본 동작과 동일하다.
  JSONL의 `map_display`는 관측 상태 및 유효 좌표를 기록하고 `detection` 메시지 구조는 기존과 동일하다.
- GUI: 선택된 ID는 녹색 SELECTED, 상태는 상단 표시. Q 또는 Esc를 누르면 종료한다.
- `--no-gui`: 화면 없이 시험. `--max-frames 300`: 최대 300프레임 처리.
- `--fps`: 영상 FPS 메타데이터가 틀렸거나 누락된 경우 직접 설정.
- 프레임 시간은 원본의 명목 FPS로 계산하며, 실제 GPU 처리 지연은 JSONL의 processing_ms로 별도 기록한다.
- JSONL은 프레임별 선택 ID, 검출 수, 추적 상태, 유효 위치 및 좌표, 처리 시간, 경로를 포함한다.
- 동일 파일에 덮어쓰지 않는다. 종료 시 프레임 수, 선택 횟수, 마지막 상태 및 처리 FPS가 출력된다.
- 동영상 테스트에서는 ROS 노드 및 통신을 실행하지 않으며, 하나의 영상에서는 상황 종료 없이 최초 선택만 유지한다.

## 코드 리뷰 가이드

현재 단일 카메라 통합 Lab의 실제 구현 기준이다. 최종 2대 카메라
아키텍처, 실측 좌표 정확도 및 실제 대응 제어의 검증 완료를 의미하지 않는다.

| 기능 | 구현 파일 / 주요 함수 | 검증 자료 |
|---|---|---|
| ROS 노드 초기화·영상/검출 발행 | `node.py` : `Detecting`, `publish_image`, `publish_detection` | 격리된 fake 통신 로그 |
| 카메라·AI 추론·추적 | `vision.py` : `Vision.read`, `infer` | 동의한 참여자와 모형 물체의 녹화 영상 |
| 상황 관리 | `core.py` : `Session` | `test_core.py` |
| 지도 변환·관측 유효성 | `map_core.py` : `Floor`, `MetricEstimator` | `test_map_synthetic.py`, 독립 실측 검증 예정 |
| 종료 메시지 및 JSON 호환 | `node.py` : `on_json_end`, `core.py` : `request` | `test_protocol_compat.py`, 격리 ROS 로그 |
| 녹화 영상 재생(실제 노드와 분리) | `video_test.py` : `run_video` | `test_video_test.py`, JSONL 보고서 |

- 기본 JSON 인터페이스, 기존 typed 호환 모드 및 파라미터는 그대로 유지한다.
- 가중치·지도 파일의 SHA-256은 기존과 동일한 값으로 검증하며, 파일을
  통째로 메모리에 읽지 않고 스트림으로 처리한다(Python 3.12).
- 오프라인 단위 테스트는 ROS/GPU 실환경 및 물리 좌표 정확도를 증명하지 않는다.
