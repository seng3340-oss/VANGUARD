# VANGUARD — CCTV Detection & Tracking

고정형 CCTV 영상에서 사람 및 실험용 모형 소품을 관측하고, 초기 연관성 분석과 단일 대상 추적을 수행하는 ROS 2 Python 패키지다. 현재 cam1 한 대를 지원한다.

## 1. 프로젝트 범위 및 개발 의도

- 본 패키지는 동의한 참가자와 안전한 **모형 권총**을 사용한 통제된 팀 프로젝트 실험을 대상으로 한다. 검증 영상에 등장하는 모형 소품은 실제 무기가 아니며, 선택된 ID는 실험 영상 내의 임시 Tracking ID다.
- 개발 목표는 **최초 추적 대상 선정 정확도를 높이는 것**이다. 대상 선정이 완료되면 모형 소품의 재검출이나 Pose 연관성 재평가로 대상의 적합성을 반복 확인하지 않는다.
- 실제 인원의 위협 여부를 확정하거나 실제 무기에 대응하기 위한 모듈이 아니다. 실제 AMR 주행·출동 명령은 구현하지 않으며 실제 로봇 제어 노드와 함께 실행하지 않는다. ROS 검증은 격리된 실험 환경에서 수행한다.
- CCTV 개발 범위 내에서만 변경하며, Task/AMR/관제 및 팀 공용 인터페이스의 직접 수정은 별도 협의한다. 통합 요청은 실제 CCTV 실행 경로의 변경을 뜻한다. 별도 오프라인 검토 도구를 추가하는 것으로 운영 코드 변경을 대신하지 않는다. 미구현·미검증 사항은 구현 완료로 기록하지 않는다.

## 2. 기능 및 알고리즘

| 기능 | 적용 방식 |
|---|---|
| 영상 입력 | 웹캠 / 독립 녹화 영상 시험 / 합성 Fake 입력 |
| 사람 및 관절 추론 | YOLO26s-Pose (COCO 사람) |
| 모형 소품 검출 | 기존 YOLO11s 단일 클래스 모델 |
| 추적 | 기존 BoT-SORT T3 설정 |
| 초기 연관성 | R1 Pose 공간 분석 + R3 동일 후보 5회 연속 관측 |
| 선정 이후 | 최초 Tracking ID 유지, 재선정 없음 |
| 지도 | 기존 Homography 및 SLAM 자유 셀 유효성 검증 |
| ROS | 기존 영상/검출/종료 인터페이스 |

기본 추론 크기는 640이다. 보정은 원본 640×480 입력 기준이다.
기존 CrowdHuman 검출 모델을 Pose 모델로 교체해 동일 모델 결과 행에서 Tracking ID와 관절을 함께 읽는다. 기존 `person_model` 파라미터 이름을 유지하지만 이제 YOLO26s-Pose 가중치를 지정해야 한다.

### 초기 선정과 추적 유지

검증된 R1의 손목 공간 관측 로직과 R3의 연속 다섯 관측 조건을 동일 실행 경로에 적용한다. 유효 관측이 없거나 후보가 달라지면 연속 관측 횟수를 초기화한다. BBox 기반으로 강제 선정하지 않는다. 최초 확정 이후에는 해당 ID의 추적 관측만 사용하고 소품 관계는 다시 검증하지 않는다.

V3의 관계 진단 FSM은 초기 선정에 독립적인 추가 판단을 제공하지 않았으므로 사용하지 않는다. 단, 통신 계약에 필요한 기존 TRACKING/OCCLUDED/LOST 상태는 유지한다. LOST 이후에는 자동 복귀·다른 ID 교체가 없으며, 상황 종료 후 소품 미검출 프레임을 거쳐 새 실험을 시작한다.

5회는 카메라 명목 FPS가 아니라 실제 처리된 프레임 기준이다. 모델 오검출·가림·관절 검출 실패의 영향을 받으며, 보유 관계를 확정적으로 증명하는 것은 아니다.

### 손목 표시 및 초기 거리 설정

로컬 CCTV GUI와 녹화 영상 GUI는 공통 시각화 코드를 사용한다. 좌측 손목(L)은 하늘색, 우측 손목(R)은 자홍색으로 표시하며 관절 신뢰도를 함께 보여준다. 낮은 신뢰도의 관측은 회색 속 빈 원으로 표시한다. 누락되거나 영상 밖인 좌표는 그리지 않는다. ROS 원본 JPEG 영상은 기존 계약대로 변경하지 않는다.

초기 거리 기준은 35px에서 50px로 완화한 실험 시작값이다. 거리는 원본 영상의 손목과 모형 소품 BBox 중심 사이 픽셀 거리이며, 실제 물리 거리가 아니다. 모호성 조건(10px), 손목 신뢰도(.35), 연속 5회 및 확정 이후 재평가하지 않는 정책은 유지한다. 새 거리 기준의 정확도는 아직 검증하지 않았으며 동의한 참가자와 모형 소품의 실험 영상에서 재검증한다.

녹화 시험의 `--pose-max-distance-px` 및 통제된 실험 노드의 `pose_max_distance_px`로 같은 기준을 설정할 수 있다. 초기 상태의 화면은 측정값/기준값을 px 단위로 표시하고 JSONL에는 `initial_distance_px`, `pose_max_distance_px`를 남긴다. 확정 이후 거리 재평가는 수행하지 않는다.

### 주요 파일

| 파일 | 역할 |
|---|---|
| `detecting/vision.py` | 영상 입력, Pose/소품 모델, 추적, 지도 및 GUI |
| `detecting/pose_association.py` | 초기 공간·시간 연관성 |
| `detecting/core.py` | 최초 ID 선정 및 상황 관리 |
| `detecting/node.py` | ROS 통신 및 카메라 실행 |
| `detecting/video_test.py` | 같은 코드 경로를 사용하는 녹화 영상 시험 |
| `detecting/map_core.py` | 지도 변환 및 유효성 |
| `test/` | 단위 및 회귀 테스트 |

## 3. 환경 및 모델

Ubuntu 24.04 / ROS 2 Jazzy / Python 3.12, PyTorch, Ultralytics, OpenCV, NumPy, Pillow, PyYAML을 사용한다. 기존 R1 시험의 Ultralytics는 8.4.253이었다. CPU/GPU 환경에 맞는 PyTorch 설치가 필요하다.

기존 패키지 자산(모형 소품 가중치, 보정 YAML/기준 이미지, 지도 YAML/PGM, 이전 사람 모델)은 그대로 보존한다. 새 Pose 모델은 저장소에 중복 포함하지 않고 기존 개인 개발 파일을 사용한다. 기본 경로는 `~/ROKEY_Webcam/models/pretrained/yolo26s-pose.pt`이며 다른 PC에서는 명시적으로 가중치 절대 경로를 지정할 수 있다. 기존 CrowdHuman 가중치는 더 이상 실제 추론에 사용하지 않는다.

VANGUARD 루트에서:

```bash
source /opt/ros/jazzy/setup.bash
# Python 3.12 가상환경을 활성화한 뒤 실행
git lfs install
git lfs pull
python src/vision/cctv/detecting/tools/prepare_assets.py --check
POSE="$HOME/ROKEY_Webcam/models/pretrained/yolo26s-pose.pt"
test -f "$POSE"
sha256sum "$POSE"
python -c 'import rclpy, cv2, torch, ultralytics, yaml, PIL; print(ultralytics.__version__, torch.cuda.is_available())'
python /usr/bin/colcon build --symlink-install --packages-up-to detecting
source install/setup.bash
```

Pose 모델은 R1 시험에 사용한 파일의 SHA-256과 일치해야 한다. 기존 자산 준비 도구는 배포된 자산 검증용이며 새 Pose 모델을 복사하지 않는다. 모델 가중치는 승인된 경로를 통해 별도로 전달한다. 영상·학습 데이터·venv는 Git에 올리지 않는다. colcon 경로와 venv는 환경에 맞게 조정한다.

## 4. ROS 인터페이스

기본 `interface=json`. typed 모드는 별도 `detecting_interfaces`가 있는 경우의 기존 호환 옵션이다. 메시지·토픽 이름 및 구조는 변경하지 않는다.

| Topic / service | JSON | legacy typed |
|---|---|---|
| /cam1/rgb/compressed | sensor_msgs/msg/CompressedImage | 동일 |
| /cam/detect | std_msgs/msg/String | detecting_interfaces/msg/ThreatTrackArray |
| /detecting/end_situation | std_msgs/msg/String | detecting_interfaces/srv/EndSituation |
| /detecting/end_situation/response | std_msgs/msg/String | 서비스 응답 |

종료 성공 시 빈 tracks를 한 번 발행하고 영상 발행은 유지한다. 요청 UUID 캐시는 최대 256개다. 영상 10Hz, 검출 5Hz는 목표 주기이며 실시간 추론 부하에 따라 달라진다. `confidence=0`은 관계 신뢰도가 미정임을 나타낸다.

지도 투영은 기존 보정과 SLAM 자유 셀 검증을 유지한다. 지도 밖·장애물·미탐색 셀 또는 예측 위치는 유효 좌표로 사용하지 않는다. 관측 부재 시 `position_valid=false`, 1초 후 LOST, 경로 최대 300개 유효 관측이다. 카메라 위치 및 해상도·렌즈·줌·미러링은 보정 당시와 일치해야 한다.

## 5. 시험 방법

### 단위 테스트

```bash
cd src/vision/cctv/detecting
python -m unittest discover -s test -v
python -m compileall -q detecting
```

### 녹화 영상 시험

```bash
cd ~/VANGUARD/src/vision/cctv/detecting
POSE="$HOME/ROKEY_Webcam/models/pretrained/yolo26s-pose.pt"
VIDEO="$HOME/ROKEY_Webcam/webcam_ws/test_videos/real/cam1_20261230_190250_695254.mp4"
python -m detecting.video_test --video "$VIDEO" --pose-model "$POSE" \
  --device cpu --no-map --report "runs/pose_$(date +%Y%m%d_%H%M%S).jsonl"
```

GUI의 SELECTED 표시 및 JSONL의 `selected_track_id`, `selection_reason`, `initial_observation_count`를 확인한다. 필요하면 `--max-frames`, `--no-gui`, `--fps`를 사용한다. 정확한 보정 조건의 영상에서만 `--no-map`을 제거하고 지도 동작을 확인한다. 새 리포트는 기존 파일을 덮어쓰지 않는다. 녹화 시험은 ROS 송수신을 실행하지 않는다.

### 격리된 Fake 통신 시험

```bash
cd ~/VANGUARD
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=8
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 run detecting detecting_node --ros-args -p mode:=fake
```

별도 터미널에서 같은 환경을 설정하고 `ros2 topic echo /cam/detect --once` 및 `ros2 topic hz /cam1/rgb/compressed`로 합성 메시지를 검사한다. 실제 로봇을 연결하지 않는다.

### 통제된 실험 웹캠

같은 격리 환경에서, 카메라 기하가 기존 보정과 일치하는지 확인하고 동의한 참가자 및 모형 소품만 사용한다.

```bash
POSE="$HOME/ROKEY_Webcam/models/pretrained/yolo26s-pose.pt"
ros2 run detecting detecting_node --ros-args \
  -p mode:=live -p camera:=2 -p confirm_geometry:=true \
  -p person_model:="$POSE" -p device:=cpu -p show_gui:=true
```

카메라 인덱스는 실제 장치에 맞게 변경한다. `confirm_geometry`는 보정 조건과 실험 동의를 확인한 후 설정한다. Q/Esc는 영상 입력 종료, Ctrl+C는 노드 종료다. GUI 표시 및 실험 메시지 검증 전용이며 실제 AMR 구동과 연결하지 않는다.

### 최신 main의 JSON 호환성 검사

`test/test_protocol_compat.py`는 제거된 `cctv_protocol.py` 대신 현재 관제의 `Monitor.receive_cctv_detection`과 `CctvClient.end_situation`/`receive_response`, CCTV의 JSON 발행·종료 콜백을 실제 소스에서 읽어 실행한다. 전체 저장소 체크아웃에서 실행하며, ROS/DDS 및 MongoDB 대신 메모리 내 메시지 객체를 사용한다. TRACKING/OCCLUDED/LOST 상태, 빈 배열, 잘못된 JSON, 요청 ID 일치, 종료 응답과 동일 요청 재전송을 확인한다. 실제 ROS 그래프 네트워크 검증과는 별개다.

## 6. 검증 범위

| 항목 | 상태 |
|---|---|
| 기존 R1 두 녹화 로그 | 총 888프레임 재사용 |
| 5회 조건의 기존 로그 재생 | 두 영상에서 기존 R3 결과 재현 |
| R1 V2/V3 후보 출력 비교 | 두 기록에서 동일 |
| 새 코드의 단위/모의 영상 경로 | 단위/회귀 테스트 43개 통과 (최신 main 소스 기반, 제외 없음) |
| 새 코드의 실제 모델 재추론 / 웹캠 / ROS 통신 | 개발 PC에서 추가 검증 필요 |
| 일반화 정확도 / 실측 지도 오차 | 추가 검증 필요 |

기존 실험 두 건의 결과는 실제 위협 판정 성능 또는 일반화된 정확도를 보장하지 않는다. 통합 후 모델·영상·환경이 동일한 조건에서 다시 시험한다.
