"""탐지 결과를 모아 대상(테러범, 인질, 폭탄, 가방 ...)별로 하나씩 관리한다.

- 같은 자리에서 여러 번 나온 탐지는 한 대상으로 합친다.
- 한 번만 나온 탐지는 오탐일 수 있으므로 MIN_HITS 번 쌓여야 대상으로 인정한다.
- 폭탄과 가방은 겉모습이 비슷하므로 서로 다른 두 방향에서 본 뒤에 확정한다.
"""
import math
from collections import Counter
from dataclasses import dataclass, field

from .geometry import wrap

PEOPLE = ('terrorist', 'hostage')           # 발견하면 짝이 합류하는 대상
OBJECTS = ('bomb', 'bag')                   # 두 방향 확인이 필요한 대상
OBSTACLES = ('box', 'transparent_box')      # 피해 가기만 하면 되는 대상
UNKNOWN = 'unknown'                         # 라이다로만 찾아 종류를 모르는 물체
ALIAS = {'hazard': 'bag'}                   # 인지 모델의 이름 -> 우리 이름. hazard 는 폭탄처럼 보이는 검은 가방
MIN_CONFIDENCE = 0.35                       # 팀 인지 모델(amr_camera)의 기준과 같다
MIN_HITS = 3
MERGE_RADIUS = 0.6                          # 이 거리 안의 같은 종류는 같은 대상 m
TWO_VIEW_ANGLE = 60.                       # 두 방향이 이만큼 달라야 '다른 방향'으로 본다. 좁은 맵은 yaml 의 tuning 에서 줄인다 (도)


@dataclass
class Target:
    id: int
    x: float
    y: float
    votes: Counter = field(default_factory=Counter)     # 이름표 -> 신뢰도 합
    hits: int = 0
    directions: list = field(default_factory=list)      # 대상에서 로봇을 본 방향
    gave_up: bool = False                               # 두 번째 방향에서 볼 자리가 없음
    two_view: float = TWO_VIEW_ANGLE

    @property
    def label(self):
        return self.votes.most_common(1)[0][0]

    @property
    def confidence(self):
        return self.votes[self.label] / self.hits

    @property
    def agree(self):
        """탐지들이 지금 이름표에 동의하는 비율(신뢰도로 가중)."""
        return self.votes[self.label] / sum(self.votes.values())

    @property
    def known(self):
        return self.hits >= MIN_HITS

    @property
    def two_views(self):
        return any(abs(wrap(a - b)) >= math.radians(self.two_view) for a in self.directions for b in self.directions)

    @property
    def confirmed(self):
        return self.known and (self.label not in OBJECTS or self.two_views)


@dataclass
class NewObject:
    """기존 맵에 없던 물체. 라이다가 찾고, 카메라 탐지가 가까이 있으면 그 이름표를 얻는다."""
    id: int
    x: float
    y: float
    size: float
    label: str = UNKNOWN
    target: int = 0                                     # 이름을 준 탐지 대상의 번호
    gave_up: bool = False                               # 가서 봐도 카메라가 알아보지 못함

    @property
    def confirmed(self):
        return self.label != UNKNOWN


class TargetRegistry:
    def __init__(self, two_view=TWO_VIEW_ANGLE):
        self.targets, self.two_view = [], two_view

    def add(self, label, confidence, x, y, robot_x, robot_y):
        """탐지 하나를 넣는다. 이번에 처음 인정되거나 확정된 대상이면 (대상, 무엇이 바뀌었는지)를 돌려준다."""
        label = ALIAS.get(label, label)
        if confidence < MIN_CONFIDENCE:
            return None, ''
        group = lambda name: 'object' if name in OBJECTS else name
        near = [t for t in self.targets if group(t.label) == group(label) and math.hypot(t.x - x, t.y - y) < MERGE_RADIUS]
        t = min(near, key=lambda t: math.hypot(t.x - x, t.y - y)) if near else None
        if t is None:
            t = Target(len(self.targets) + 1, x, y, two_view=self.two_view)
            self.targets.append(t)
        was_known, was_confirmed = t.known, t.confirmed
        t.hits += 1
        t.votes[label] += confidence
        t.x += (x - t.x) / t.hits                       # 위치는 평균으로 다듬는다
        t.y += (y - t.y) / t.hits
        a = math.atan2(robot_y - t.y, robot_x - t.x)
        if all(abs(wrap(a - b)) > math.radians(5) for b in t.directions):
            t.directions.append(a)
        if t.known and not was_known:
            return t, 'found'
        if t.confirmed and not was_confirmed:
            return t, 'confirmed'
        return t, ''

    def known(self, labels=None):
        return [t for t in self.targets if t.known and (labels is None or t.label in labels)]

    def count(self):
        return Counter(t.label for t in self.known())
