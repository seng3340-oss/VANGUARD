# AMR 카메라 AI

로봇 카메라 영상에서 물체 5종류를 찾고, 테러리스트가 총을 들었는지 확인합니다.
총이 있는지까지만 알리고, 위험한지 최종 판단은 조작자가 합니다.

> 아직 없는 것: ROS 2 노드, 거리와 지도 위치 계산, 로봇 두 대의 결과 합치기

## 처리 순서

```mermaid
flowchart LR
    A[사진 한 장] --> B[1차 모델<br>물체 5종류]
    B -->|테러리스트 3/4| C([1단계 알림<br>테러리스트 발견])
    B -->|테러리스트 있음| D[1.2배로 잘라<br>960 으로 키움]
    D --> E{흐린가?}
    E -->|흐림| F[판단하지 않음]
    E -->|선명함| G[총 모델]
    G -->|총 3/4| H([2단계 알림<br>총 확정])
```

`3/4`는 최근 4장 중 3장에서 보였다는 뜻입니다.

**알림을 나눈 이유:** 로봇이 돌면 사진이 흐려져 총은 판단할 수 없지만 테러리스트는 찾을 수 있습니다. 그래서 발견을 먼저 알리고, 선명한 사진이 모이면 총 확정을 알립니다.

| 확인 영상 (테러리스트 16번 등장, 15 FPS) | 알린 횟수 | 처음 찾은 뒤 걸린 시간 |
|---|---|---|
| 1단계: 테러리스트 발견 | 16번 | 모두 0.13초 |
| 2단계: 총 확정 | 11번 (나머지 5번은 모든 사진이 흐림) | 보통 1.5초, 가장 길 때 5.7초 |

**총 상자는 한 장에서라도 보이면 바로 띄우고, 확정 알림은 유지합니다:** 멀리 있거나 흐려서 놓쳐도 풀리지 않고, 기억한 총 자리가 테러리스트를 따라갑니다. 테러리스트가 1초 넘게 안 보이면 처음부터 다시 판단합니다.
총이 화면 밖으로 나갔거나, 선명한 사진에서 5장 연달아 못 찾으면 상자만 숨기고 알림은 유지합니다.
이번 사진에서 직접 찾은 총과 기억한 자리는 `gun_estimated`로 구분하고, 화면에는 `(tracked)`라고 표시합니다. `gun?`은 확정 전, `gun`은 확정 뒤입니다.

## 파일

```
src/vision/amr_camera/
├── amr_camera/            판단 코드 (로봇에서 사용)
│   ├── pipeline.py        전체 순서. 여기부터 읽으면 됩니다
│   ├── detector.py        AI 모델 2개 실행
│   ├── crop.py            테러리스트 자르기, 선명도 계산
│   ├── vote.py            4장 중 3장 확정
│   ├── gun_track.py       총 위치 기억
│   └── settings.py        기준 숫자
├── models/                학습한 모델
│   ├── objects_yolo11s.pt 1차: 물체 5종류 (19 MB)
│   └── gun_rfdetr_s.pth   2차: 총 (66 MB)
├── video_check/           영상 확인용 (판단에 관여 안 함)
│   ├── totals.py          수치표
│   ├── event_log.py       실행 로그 (주요, 분기)
│   └── panel.py           영상 위 숫자판
├── test/
│   └── test_amr_camera.py 단위 시험 26개
├── run_video.py           저장한 영상으로 실행
├── requirements.txt       설치할 버전
└── README.md
```

## 설치 (AMR 노트북)

아래 버전에서 확인했습니다. `requirements.txt`에 같은 버전이 적혀 있습니다.

| 항목 | 확인한 버전 |
|---|---|
| 운영체제, ROS 2 | Ubuntu 24.04, Jazzy |
| Python | 3.12 |
| 그래픽카드 | RTX 5080 Laptop, 드라이버 580 |
| torch, torchvision | 2.11.0, 0.26.0 (CUDA 12.8) |
| ultralytics, rfdetr | 8.4.234, 1.13.1 |
| opencv-python, numpy, pillow | 5.1.0.95, 2.5.4, 13.0.0 |

ROS 2가 쓰는 시스템 Python과 섞이지 않게 가상환경에 설치합니다. 모델 파일은 저장소에 들어 있어 따로 받지 않습니다.

```bash
nvidia-smi    # 그래픽카드와 드라이버가 나오는지 먼저 확인

cd src/vision/amr_camera
python3 -m venv ~/venvs/amr_camera
source ~/venvs/amr_camera/bin/activate
pip install -r requirements.txt

python -c "import torch; print(torch.cuda.is_available())"    # True 가 나와야 함
```

`False`가 나오면 그래픽카드 드라이버를 먼저 확인합니다.

## 실행

```bash
cd src/vision/amr_camera
source ~/venvs/amr_camera/bin/activate

env -u PYTHONPATH python -m pytest test    # 26 passed 가 나와야 함
python run_video.py 영상.mp4 --out runs/확인
```

`env -u PYTHONPATH`는 시험할 때만 ROS 2 설정을 빼는 것입니다. ROS 2를 켠 터미널에서 이것 없이 시험하면 `No module named 'lark'` 오류가 납니다.

`runs/확인/result.mp4`에 상자와 수치(판정 시간, 신뢰도, 처리 시간, 선명도)를 그린 영상이, `summary.md`에 수치표가, `run.log`에 알림과 분기 지점이, `frames.jsonl`에 사진마다의 결과가 저장됩니다.

## 다른 코드에서 쓰기

```python
from amr_camera.detector import RFDetrDetector, YoloDetector
from amr_camera.pipeline import Pipeline

pipeline = Pipeline(YoloDetector("models/objects_yolo11s.pt"), RFDetrDetector("models/gun_rfdetr_s.pth"))
result = pipeline(rgb, time)  # rgb: RGB 사진(numpy), time: 찍은 시각(초)

result.confirmed  # 확정된 물체 이름. 예: ["terrorist", "hazard"]
result.objects    # 이번 사진에서 찾은 상자: label, score, xyxy(픽셀)
result.alert      # none, target_found(테러리스트 발견), gun_confirmed(총 확정)
```

- 로봇마다 `Pipeline`을 하나씩 만듭니다. 모델은 같이 써도 됩니다.
- 이름은 아래 클래스 표를 따릅니다.
- 결과는 픽셀 위치입니다. 지도 좌표로 바꾸는 부분은 아직 없습니다.

### ROS 2 노드에서 사진 받기

ROS 2 Jazzy의 `cv_bridge`는 위 opencv 버전과 맞지 않아 `KeyError: 16` 오류가 납니다. `cv_bridge` 없이 아래처럼 바꿉니다.

```python
import cv2
import numpy as np

def to_rgb(msg):  # sensor_msgs/Image, bgr8 또는 rgb8
    rows = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
    image = rows[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
    return image[..., ::-1].copy() if msg.encoding == "bgr8" else image.copy()

def compressed_to_rgb(msg):  # sensor_msgs/CompressedImage
    return cv2.cvtColor(cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR), cv2.COLOR_BGR2RGB)
```

노드는 ROS 2를 켠 뒤 가상환경의 Python으로 실행해야 합니다.

```bash
source /opt/ros/jazzy/setup.bash
source ~/venvs/amr_camera/bin/activate
python 노드파일.py
```

## 클래스

| 번호 | 이름 | 뜻 | 찾는 모델 |
|---|---|---|---|
| 0 | terrorist | 테러리스트 | 1차 |
| 1 | hostage | 인질 | 1차 |
| 2 | gun | 총기 | 2차 |
| 3 | bomb | 폭탄 | 1차 |
| 4 | box | 박스 | 1차 |
| 5 | hazard | 위험물품 (검은 가방) | 1차 |

모델 파일 안의 번호는 이 표와 다르므로, 번호 대신 이름(`label`)을 씁니다.

## 모델

| | 1차 물체 | 총 |
|---|---|---|
| 모델 | YOLO11s | RF-DETR-S |
| 찾는 것 | terrorist, hostage, bomb, hazard(검은 가방), box | gun |
| 학습 사진 | (실제 82장 + 충전기 배경 44장) × 8번 + 합성 2,200장 | 실제 26장 + 합성 2,562장 |
| 학습 중 증강 | 좌우 뒤집기, 크기, 이동, 4장 붙이기, 색 | 좌우 뒤집기, 크기, 잘라서 확대 |
| 학습 설정 | AdamW 0.001, 배치 8, 12 epoch | AdamW 0.0002, 배치 8, 12 epoch |
| 찾은 비율 (재현율) | 98.3 % (119개 중 117) | 93.0 % (71개 중 평균 66, 세 번 학습) |
| 맞은 비율 (정밀도) | 97.5 % | 96.6 % (세 번 평균) |
| 한 장 처리 시간 | 5.1 ms | 23.5 ms |

- 모델과 설정을 고르는 데 쓴 사진의 점수입니다. 최종 성능은 새 영상으로 다시 재야 합니다.
- 로봇 충전기를 검은 가방으로 잘못 봐서, 충전기 사진을 '찾을 것 없음'으로 넣어 다시 학습했습니다. 학습에 넣지 않은 충전기 장면에서 잘못 본 사진이 39장에서 3장으로 줄었습니다.
- 신뢰도 기준은 모든 물체가 0.35입니다. 남은 3장은 4장 중 3장 규칙을 채우지 못해 확정되지 않았습니다.
- 총은 같은 설정으로 세 번 학습한 평균입니다. 올린 모델은 그중 첫 번째이고, 이 모델만의 점수는 71개 중 67개(94.4 %), 잘못 본 수 1개입니다.
- 총 점수는 아주 흐린 8개를 뺀 값입니다. 로봇에서도 같은 기준(선명도 4 미만)으로 건너뜁니다.
- 처리 시간은 RTX 5080 Laptop 에서 AI 계산만 잰 값입니다.

## 신뢰도 기준 바꾸기

`amr_camera/settings.py`만 고칩니다.

| 하고 싶은 것 | 고칠 곳 |
|---|---|
| 모든 물체의 기준 바꾸기 | `MIN_SCORE = 0.35` |
| 한 물체만 처음 확정할 때 엄격하게 보기 | `FIRST_SCORE = {"hazard": 0.85}` |

새 장소에서 로봇 충전기를 다시 `hazard`로 잘못 보면 두 번째 방법을 씁니다. 처음 확정할 때만 0.85를 요구하고, 확정된 뒤에는 0.35로 이어 가서 로봇이 움직여도 끊기지 않습니다. 확인 영상에서는 진짜 가방을 확정하는 시간이 최대 0.13초에서 0.27초로 늘었습니다.
