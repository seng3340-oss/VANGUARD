"""기존 맵과 지금 라이다를 비교해, 맵에 없던 물체를 찾는다.

1. 라이다가 찍힌 점이 맵에서는 빈 바닥이고 가까운 벽에서도 떨어져 있으면 '새 점'으로 점수를 올린다.
2. 라이다가 지나간 칸은 비어 있다는 뜻이므로 점수를 내린다. 지나가던 사람처럼 잠깐 있던 것은 이렇게 사라진다.
3. 점수가 높은 칸을 덩어리로 묶고, 여러 번 계속 보인 덩어리만 물체로 등록한다.
라이다로는 무엇인지 알 수 없다. 종류는 mission_logic 이 카메라 탐지와 맞춰 정한다.
"""
import math
from dataclasses import dataclass

import numpy as np
from scipy import ndimage as ndi

from .grid import FREE, WALL

COMPARE_RANGE = 4.0         # 먼 점은 각도 오차 때문에 벽과 헷갈려 쓰지 않는다 m
WALL_MARGIN = 0.14          # 벽에서 이만큼은 위치 오차로 본다 m
ANGLE_MARGIN = 0.025        # 거리 1 m 마다 더하는 여유(약 1.4도의 각도 오차)
HIT, PASS, MAX_SCORE, OCCUPIED = 2, 1, 24, 8
MIN_CELLS = 3               # 이보다 작은 덩어리는 잡음
KEEP_SEEN = 3               # 이만큼 연속으로 보여야 등록한다(1초에 한 번 확인)
SAME_OBJECT = 0.45          # 이 거리 안이면 같은 물체 m


@dataclass
class Blob:
    id: int
    x: float
    y: float
    size: float
    seen: int = 1


class MapCompare:
    def __init__(self, known, spec):
        self.known, self.spec = known, spec
        self.wall_distance = ndi.distance_transform_edt(known != WALL) * spec.res
        self.score = np.zeros(spec.shape, np.int16)
        self.blobs, self.next_id = [], 1

    def add_scan(self, laser, ranges, angle_min, angle_step):
        """laser(site 좌표의 라이다 자세)에서 잰 거리들로 칸마다 점수를 고친다."""
        r = np.asarray(ranges, float)
        a = laser.yaw + angle_min + np.arange(len(r)) * angle_step
        use = np.isfinite(r) & (r > .1)                                     # NaN(지운 짝)과 inf 는 쓰지 않는다
        r, a = r[use], a[use]
        passed = np.zeros(self.spec.shape, bool)
        d = np.arange(.1, COMPARE_RANGE, self.spec.res * .8)
        rows, cols, ok = self.spec.cells(laser.x + np.cos(a)[:, None] * d, laser.y + np.sin(a)[:, None] * d)
        ok &= d < r[:, None] - .08
        passed[rows[ok], cols[ok]] = True
        hit = np.zeros(self.spec.shape, bool)
        near = r < COMPARE_RANGE
        rows, cols, ok = self.spec.cells(laser.x + r[near] * np.cos(a[near]), laser.y + r[near] * np.sin(a[near]))
        ok &= (self.known[rows, cols] == FREE) & (self.wall_distance[rows, cols] > WALL_MARGIN + ANGLE_MARGIN * r[near])
        hit[rows[ok], cols[ok]] = True
        self.score = np.clip(self.score + HIT * hit - PASS * (passed & ~hit), 0, MAX_SCORE)

    def new_cells(self):
        return self.score >= OCCUPIED

    def merged(self):
        """기존 맵에 새로 생긴 것을 벽으로 더한 지도."""
        return np.where(self.new_cells(), WALL, self.known).astype(np.int8)

    def objects(self):
        """1초에 한 번 부른다. 등록된 물체 목록을 돌려준다."""
        cells = self.new_cells()
        label, n = ndi.label(ndi.binary_dilation(cells, iterations=2), np.ones((3, 3)))
        found = []
        for i in range(1, n + 1):
            r, c = np.nonzero(cells & (label == i))
            if len(r) >= MIN_CELLS:
                size = math.hypot(np.ptp(r) + 1, np.ptp(c) + 1) * self.spec.res
                found.append((self.spec.x0 + (c.min() + c.max() + 1) / 2 * self.spec.res, self.spec.y0 + (r.min() + r.max() + 1) / 2 * self.spec.res, size))
        # 가장 가까운 쌍부터 이어, 붙어 있는 물체 둘이 번호를 나눠 갖거나 서로 바꾸지 않게 한다
        pairs = sorted((math.hypot(b.x - x, b.y - y), i, j) for i, (x, y, _) in enumerate(found) for j, b in enumerate(self.blobs))
        match, used = {}, set()
        for d, i, j in pairs:
            if d < SAME_OBJECT and i not in match and j not in used:
                match[i] = self.blobs[j]
                used.add(j)
        for i, (x, y, size) in enumerate(found):
            if i in match:
                b = match[i]
                b.x, b.y, b.size, b.seen = x, y, size, b.seen + 1
            else:
                self.blobs.append(Blob(0, x, y, size))
        # 다시 가 보니 없어진 덩어리는 목록에서 뺀다
        self.blobs = [b for b in self.blobs if any(math.hypot(b.x - x, b.y - y) < SAME_OBJECT for x, y, _ in found)]
        for b in self.blobs:
            if b.id == 0 and b.seen >= KEEP_SEEN:
                b.id, self.next_id = self.next_id, self.next_id + 1
        return [b for b in self.blobs if b.id]
