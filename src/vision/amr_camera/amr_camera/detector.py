"""AI 모델 연결부. 사용법이 다른 두 라이브러리의 결과를 같은 모양(Box 목록)으로 맞춘다."""
from dataclasses import dataclass

import numpy as np
from PIL import Image

from .settings import HINT_SCORE, IMAGE_SIZE, MIN_SCORE


@dataclass(frozen=True)
class Box:
    label: str
    score: float
    xyxy: tuple  # 왼쪽 x, 위 y, 오른쪽 x, 아래 y (픽셀)

    @property
    def long_side(self):
        x1, y1, x2, y2 = self.xyxy
        return max(x2 - x1, y2 - y1)

    @property
    def center(self):
        x1, y1, x2, y2 = self.xyxy
        return (x1 + x2) / 2, (y1 + y2) / 2


class YoloDetector:
    """1차 모델(YOLO11s): 전체 화면에서 물체 5종류를 찾는다."""

    def __init__(self, weights):
        from ultralytics import YOLO  # 시험은 AI 라이브러리 없이 돌리려고 여기서 불러옴

        self.model = YOLO(str(weights))

    def __call__(self, rgb: np.ndarray) -> list[Box]:
        found = self.model.predict(Image.fromarray(rgb), conf=MIN_SCORE, imgsz=IMAGE_SIZE, verbose=False)[0].boxes
        rows = zip(found.cls.tolist(), found.conf.tolist(), found.xyxy.tolist())
        return [Box(self.model.names[int(number)], score, tuple(xyxy)) for number, score, xyxy in rows]


class RFDetrDetector:
    """2차 모델(RF-DETR-S): 테러리스트를 잘라 키운 사진에서 총을 찾는다. 점수가 낮은 것도 함께 돌려준다."""

    def __init__(self, weights):
        import rfdetr

        self.model = rfdetr.RFDETR.from_checkpoint(str(weights))

    def __call__(self, rgb: np.ndarray) -> list[Box]:
        found = self.model.predict(Image.fromarray(rgb), threshold=HINT_SCORE, include_source_image=False)
        rows = zip(found.data["class_name"], found.confidence.tolist(), found.xyxy.tolist())
        return [Box(str(name), score, tuple(xyxy)) for name, score, xyxy in rows]
