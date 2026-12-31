"""사진 한 장을 처리하는 순서.

물체 찾기 -> [1단계 알림] -> 테러리스트 자르기 -> 흐리면 건너뜀 -> 총 찾기 -> [2단계 알림]
두 알림 모두 최근 4장 중 3장에서 보여야 나간다. 총 상자는 한 장에서만 보여도 바로 채워 화면에 띄운다.
알림은 테러리스트가 1초 넘게 안 보일 때까지 유지된다.
"""
from dataclasses import dataclass
from enum import Enum

import numpy as np

from .crop import crop_around, sharpness
from .detector import Box
from .gun_track import GunTrack
from .settings import FIRST_SCORE, GUN_OWNER, MIN_SCORE, MIN_SHARPNESS, OBJECT_CLASSES, OWNER_MARGIN
from .vote import Vote


class GunState(Enum):
    NO_TARGET = "no_target"  # 테러리스트가 화면에 없음
    BLURRY = "blurry"        # 흐려서 판단하지 않음
    NOT_SEEN = "not_seen"    # 이번 사진에서 안 보임. '총이 없다'는 뜻이 아님
    SEEN = "seen"


class Alert(Enum):
    NONE = "none"
    TARGET_FOUND = "target_found"    # 1단계: 테러리스트 발견. 흐린 사진에서도 되므로 먼저 알림
    GUN_CONFIRMED = "gun_confirmed"  # 2단계: 총 확정. 선명한 사진이 모여야 함


@dataclass
class FrameResult:
    time: float
    objects: list[Box]
    confirmed: list[str]  # 이번 사진에 보이고 확정된 물체 이름
    alert: Alert = Alert.NONE
    gun_state: GunState = GunState.NO_TARGET
    gun: Box | None = None  # 찾거나 기억한 총. alert 가 GUN_CONFIRMED 가 아니면 아직 확정 전
    gun_estimated: bool = False  # True 면 이번 사진에서 찾은 것이 아니라 기억한 자리
    gun_votes: int = 0  # 최근 4장 중 총이 보인 장수
    sharpness: float | None = None


class Pipeline:
    """로봇 한 대의 처리. 모델은 두 로봇이 같이 쓰고, 기록은 로봇마다 따로 둔다."""

    def __init__(self, find_objects, find_guns):
        self.find_objects, self.find_guns = find_objects, find_guns
        self.object_votes = {name: Vote() for name in OBJECT_CLASSES}
        self.held = set()  # 확정된 뒤 1초 넘게 놓치지 않은 물체
        self.gun_vote, self.gun_track = Vote(), GunTrack()
        self.alert = Alert.NONE

    def __call__(self, rgb: np.ndarray, time: float) -> FrameResult:
        if self.object_votes[GUN_OWNER].expired(time):  # 테러리스트를 1초 넘게 놓침: 처음부터 다시
            self.alert = Alert.NONE
            self.gun_track.clear()
        self.held = {name for name in self.held if not self.object_votes[name].expired(time)}
        objects = [box for box in self.find_objects(rgb) if box.score >= self._min_score(box.label)]
        result = FrameResult(time, objects, self._vote_objects(objects, time))
        self.held.update(result.confirmed)
        if GUN_OWNER in result.confirmed and self.alert is Alert.NONE:
            self.alert = Alert.TARGET_FOUND
        owners = [box for box in objects if box.label == GUN_OWNER]
        if owners:
            self._check_gun(rgb, max(owners, key=lambda box: box.score), result)
        result.alert = self.alert
        return result

    def _min_score(self, name) -> float:
        """확정한 물체는 낮은 점수로도 이어 간다. 로봇이 움직이면 흐려져 점수가 떨어지기 때문이다."""
        return MIN_SCORE if name in self.held else FIRST_SCORE.get(name, MIN_SCORE)

    def _vote_objects(self, objects, time):
        seen = {box.label for box in objects}
        for name, vote in self.object_votes.items():
            if name in seen:
                vote.add(time, True)
            else:
                vote.miss(time)
        return [name for name in OBJECT_CLASSES if name in seen and self.object_votes[name].confirmed(time)]

    def _check_gun(self, rgb, owner, result):
        """테러리스트를 잘라 총을 확인하고 result 의 총 항목을 채운다."""
        self.gun_track.follow(owner, (rgb.shape[1], rgb.shape[0]))
        crop = crop_around(rgb, owner)
        result.sharpness = sharpness(crop.rgb)
        if result.sharpness < MIN_SHARPNESS:
            result.gun_state = GunState.BLURRY  # 투표하지 않음: 흐려서 모르는 것을 '안 보임'으로 세면 안 됨
            found = None
        else:
            found = self._find_gun(crop, owner, result)
        result.gun_votes = self.gun_vote.count(result.time)
        if self.alert is not Alert.NONE:
            result.gun = self.gun_track.locate(found.score if found else 0.0)
            result.gun_estimated = result.gun is not None and found is None

    def _find_gun(self, crop, owner, result) -> Box | None:
        """선명한 사진에서 총을 찾아 투표한다. 이번에 찾은 총의 위치를 믿을 수 있으면 그 총을 돌려준다."""
        guns = [crop.to_screen(gun) for gun in self.find_guns(crop.rgb)]
        guns = [gun for gun in guns if belongs_to(gun, owner)]  # 0.1점 이상. 낮은 것은 위치를 따라갈 때만 씀
        gun = max((gun for gun in guns if gun.score >= MIN_SCORE), key=lambda gun: gun.score, default=None)
        result.gun_state = GunState.SEEN if gun else GunState.NOT_SEEN
        self.gun_vote.add(result.time, gun is not None)
        if self.gun_vote.confirmed(result.time):
            self.alert = Alert.GUN_CONFIRMED
        return gun if self.gun_track.update(gun, guns) else None


def belongs_to(gun: Box, owner: Box) -> bool:
    """총의 가운데가 테러리스트 상자(조금 넓힌 범위) 안인지. 옆의 검은 가방을 총으로 보는 실수를 막는다."""
    x, y = gun.center
    x1, y1, x2, y2 = owner.xyxy
    margin = OWNER_MARGIN * owner.long_side
    return x1 - margin < x < x2 + margin and y1 - margin < y < y2 + margin
