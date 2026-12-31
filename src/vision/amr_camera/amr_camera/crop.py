"""총을 찾기 전에 하는 사진 처리: 테러리스트만 잘라 키우기, 흐린 정도 재기."""
from dataclasses import dataclass

import cv2
import numpy as np

from .detector import Box
from .settings import CROP_SCALE, IMAGE_SIZE

BORDER = 400               # 화면 밖까지 자를 때 붙이는 여백 (픽셀)
BORDER_COLOR = (114,) * 3  # 학습 사진과 같은 회색


@dataclass(frozen=True)
class Crop:
    rgb: np.ndarray  # 960 x 960 으로 키운 사진
    left: int        # 원래 화면에서 자른 자리와 크기
    top: int
    size: int

    def to_screen(self, box: Box) -> Box:
        """잘라 낸 사진에서 찾은 상자를 원래 화면의 좌표로 되돌린다."""
        x1, y1, x2, y2 = (value / IMAGE_SIZE * self.size for value in box.xyxy)
        return Box(box.label, box.score, (x1 + self.left, y1 + self.top, x2 + self.left, y2 + self.top))


def crop_around(rgb: np.ndarray, target: Box) -> Crop:
    """대상을 가운데 두고 정사각형으로 잘라 960 으로 키운다. 학습 사진도 같은 방법으로 만들었다."""
    half = target.long_side * CROP_SCALE / 2
    center_x, center_y = target.center
    left, top, size = int(center_x - half), int(center_y - half), int(2 * half)
    padded = cv2.copyMakeBorder(rgb, BORDER, BORDER, BORDER, BORDER, cv2.BORDER_CONSTANT, value=BORDER_COLOR)
    cut = padded[top + BORDER : top + BORDER + size, left + BORDER : left + BORDER + size]
    return Crop(cv2.resize(cut, (IMAGE_SIZE, IMAGE_SIZE), interpolation=cv2.INTER_CUBIC), left, top, size)


def sharpness(rgb: np.ndarray) -> float:
    """선명도. 로봇이 돌면 사진이 좌우로 번지므로, 옆 픽셀과의 밝기 차이가 얼마나 큰지 잰다."""
    gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY).astype(np.float32)
    height, width = gray.shape
    middle = cv2.GaussianBlur(gray, (0, 0), 2)[height // 8 : height * 7 // 8, width // 4 : width * 3 // 4]
    return float(np.percentile(np.abs(np.diff(middle, axis=1)), 98))
