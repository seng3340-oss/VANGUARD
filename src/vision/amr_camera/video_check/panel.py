"""확인 영상에 상자와 수치를 그린다. 판단에는 관여하지 않는다."""
import subprocess
from collections import deque

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from amr_camera.pipeline import Alert, FrameResult
from amr_camera.settings import GUN_OWNER, MIN_SHARPNESS, OBJECT_CLASSES, VOTES_NEEDED, VOTES_WINDOW

from .totals import NAMES, Totals

SCALE = 2           # 글자가 선명하게 보이도록 영상을 키우는 배수
PANEL_HEIGHT = 365  # 영상 위에 붙이는 숫자판
WHITE, GRAY, BLACK = (255, 255, 255), (165, 165, 165), (18, 18, 22)
COLORS = {  # RGB
    "terrorist": (0, 220, 0),
    "hostage": (255, 90, 180),
    "bomb": (255, 230, 0),
    "dangerous_item": (230, 40, 40),
    "box": (0, 180, 230),
    "gun": (255, 0, 0),
}
STEPS = {  # 알림 단계: 이름, 색
    Alert.NONE: ("테러리스트 없음", GRAY),
    Alert.TARGET_FOUND: ("테러리스트 발견", (255, 210, 0)),
    Alert.GUN_CONFIRMED: ("총 확정", (255, 70, 70)),
}


def load_font(size):
    path = subprocess.run(["fc-match", "-f", "%{file}", "sans:lang=ko:bold"], capture_output=True, text=True).stdout
    return ImageFont.truetype(path, size)


class Panel:
    """사용법: panel.draw(사진, 결과, 처리 시간). 사진마다 한 번씩 순서대로 부른다."""

    def __init__(self, totals: Totals):
        self.totals = totals
        self.recent_ms = deque(maxlen=max(1, round(totals.fps)))
        self.gun_score = None  # 마지막으로 총을 직접 찾았을 때의 (점수, 시각)
        self.big, self.middle, self.small = load_font(40), load_font(25), load_font(19)

    def draw(self, rgb: np.ndarray, result: FrameResult, ms: float) -> np.ndarray:
        self.recent_ms.append(ms)
        if result.gun and not result.gun_estimated:
            self.gun_score = result.gun.score, result.time
        elif self.totals.current(GUN_OWNER, result.time) is None:
            self.gun_score = None
        height, width = rgb.shape[:2]
        page = Image.new("RGB", (width * SCALE, height * SCALE + PANEL_HEIGHT), BLACK)
        large = cv2.resize(rgb, None, fx=SCALE, fy=SCALE, interpolation=cv2.INTER_CUBIC)
        page.paste(Image.fromarray(large), (0, PANEL_HEIGHT))
        self.pen = ImageDraw.Draw(page)
        self._boxes(result)
        self.pen.rectangle((0, 0, page.width, PANEL_HEIGHT - 1), fill=BLACK)
        self._now(result, page.width // 4)
        self._visit(result.time)
        self._sum(result.time)
        for y in (128, 184, 240):
            self.pen.line((20, y, page.width - 20, y), fill=(70, 70, 75), width=1)
        for number, name in enumerate(OBJECT_CLASSES):
            self._object(20 + (page.width - 20) // len(OBJECT_CLASSES) * number, name, result)
        return np.asarray(page)

    def _boxes(self, result):
        for box in result.objects + ([result.gun] if result.gun else []):
            x1, y1, x2, y2 = (value * SCALE for value in box.xyxy)
            y1, y2 = y1 + PANEL_HEIGHT, y2 + PANEL_HEIGHT
            text = f"{box.label} {box.score:.2f}"
            sure = box.label in result.confirmed
            if box is result.gun:
                name, sure = "gun" if result.alert is Alert.GUN_CONFIRMED else "gun?", not result.gun_estimated
                text = f"{name} {box.score:.2f}" if sure else f"{name} (tracked)"
            self.pen.rectangle((x1, y1, x2, y2), outline=COLORS[box.label], width=4 if sure else 2)
            self.pen.text((x1, y1 - 26), text, COLORS[box.label], self.small, stroke_width=2, stroke_fill=BLACK)

    def _now(self, result, column):
        """첫째 줄: 지금 사진의 값"""
        name, color = STEPS[result.alert]
        self._cell(0, "현재 단계", name, color, f"영상 시각 {result.time:.1f}초", self.middle if len(name) > 6 else self.big)

        average = sum(self.recent_ms) / len(self.recent_ms)
        self._cell(column, "사진 한 장 처리 시간", f"{self.recent_ms[-1]:.1f} ms", WHITE,
                   f"최근 1초 평균 {average:.1f} ms = {1000 / average:.0f} FPS")

        score, age = "-", 0
        if self.gun_score:
            score, age = f"{self.gun_score[0]:.2f}", result.time - self.gun_score[1]
        self._cell(column * 2, "총 신뢰도" + (f" ({age:.1f}초 전 값)" if age else ""), score, GRAY if age else WHITE,
                   f"총이 보인 사진 {result.gun_votes}/{VOTES_WINDOW}장 (확정 {VOTES_NEEDED}장)")

        sharp, blurry = "-", False
        if result.sharpness is not None:
            sharp, blurry = f"{result.sharpness:.1f}", result.sharpness < MIN_SHARPNESS
        self._cell(column * 3, "선명도", sharp + (" 흐림" if blurry else ""), GRAY if blurry else WHITE,
                   f"{MIN_SHARPNESS:.0f} 이상이면 총 확인")

    def _visit(self, time):
        """둘째 줄: 이번에 테러리스트가 나타난 뒤 걸린 시간"""
        self.pen.text((20, 145), "테러리스트가 보인 뒤", GRAY, self.small)
        for x, name, step in ((260, GUN_OWNER, Alert.TARGET_FOUND), (570, "gun", Alert.GUN_CONFIRMED)):
            visit = self.totals.current(name, time)
            done = visit is not None and visit.confirm_after is not None
            label, color = STEPS[step]
            self.pen.text((x, 140), f"{label}  " + (f"{visit.confirm_after:.2f}초" if done else "-"),
                          color if done else GRAY, self.middle)
        visit = self.totals.current(GUN_OWNER, time)
        if visit:
            self.pen.text((880, 145), f"나타난 지 {time - visit.start:.1f}초", GRAY, self.small)

    def _sum(self, time):
        """셋째 줄: 영상 처음부터 지금까지 더한 시간"""
        seen, confirmed = self.totals.seconds("gun")
        self.pen.text((20, 201), f"영상 {self.totals.frames / self.totals.fps:.1f}초 동안", GRAY, self.small)
        self.pen.text((260, 196), f"테러리스트 보임  {seen:.1f}초", WHITE, self.middle)
        self.pen.text((570, 196), f"총 확정 상태  {confirmed:.1f}초", WHITE, self.middle)
        if seen:
            self.pen.text((880, 201), f"= 보인 시간의 {100 * confirmed / seen:.0f} %", WHITE, self.small)

    def _object(self, x, name, result):
        """대상 한 종류: 개수, 신뢰도, 확정까지 걸린 시간, 지금까지 보인 시간과 확정된 시간"""
        scores = sorted((box.score for box in result.objects if box.label == name), reverse=True)
        unit = "명" if name in ("terrorist", "hostage") else "개"
        count = f" {len(scores)}{unit}" if scores else ""
        self.pen.text((x, 250), NAMES[name] + count, COLORS[name] if scores else GRAY, self.small)
        text, font = "  ".join(f"{score:.2f}" for score in scores[:4]) or "-", self.small if len(scores) > 3 else self.middle
        self.pen.text((x, 300), text, WHITE if scores else GRAY, font, anchor="ls")
        if scores:
            sure = name in result.confirmed
            wait = self.totals.current(name, result.time).confirm_after
            self.pen.text((x, 308), f"확정 ({wait:.2f}초 걸림)" if sure else "확인 중", WHITE, self.small)
        seen, confirmed = self.totals.seconds(name)
        if seen:
            self.pen.text((x, 334), f"보임 {seen:.1f} / 확정 {confirmed:.1f}초", GRAY, self.small)

    def _cell(self, x, title, value, color, note, font=None):
        self.pen.text((x + 20, 12), title, GRAY, self.small)
        font = font or self.big
        self.pen.text((x + 20, 88), value, color, font, anchor="ls")
        self.pen.text((x + 20, 97), note, WHITE, self.small)
