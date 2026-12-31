"""두 로봇이 따로 만든 SLAM 지도를 현장 좌표(site) 하나로 합친다.

1. 출발 자세(yaml)로 각 지도의 대략적인 위치를 안다.
2. 사람이 로봇을 놓을 때 생긴 몇 cm, 몇 도의 오차는 두 지도의 벽이 가장 잘 겹치는 값을 찾아 고친다(align).
3. 고친 변환으로 두 지도를 같은 격자에 옮겨 겹친다(merge).
"""
import math

import numpy as np
from scipy import ndimage as ndi

from .geometry import Transform, wrap
from .grid import FREE, UNKNOWN, WALL

MIN_OVERLAP = 120           # 겹치는 벽 칸이 이보다 적으면 맞추지 않는다
MIN_IMPROVEMENT = 0.03      # 점수가 이만큼 좋아질 때만 변환을 바꾼다
ROBOT_CLEAR = 0.24          # 지도에 남은 짝 로봇의 흔적을 지우는 반지름 m


def initial_transform(start):
    """SLAM 은 출발한 자리를 원점으로 삼는다. 그래서 출발 자세가 곧 map -> site 변환이다."""
    return Transform(start.x, start.y, start.yaw)


def project(cells, spec, tf, site):
    """로봇 지도(cells, spec)를 변환 tf 로 현장 격자 site 에 옮긴다."""
    X, Y = site.centers()
    inv = tf.inverse()
    c, s = math.cos(inv.yaw), math.sin(inv.yaw)
    r, k, ok = spec.cells(inv.x + c * X - s * Y, inv.y + s * X + c * Y)
    out = np.where(ok, cells[r, k], UNKNOWN).astype(np.int8)
    # 얇은 벽은 위처럼 거꾸로 찾아오면 빠질 수 있어, 벽 칸은 앞으로 한 번 더 옮긴다
    wx, wy = wall_points(cells, spec)
    r, k, ok = site.cells(*tf.point_array(wx, wy))
    out[r[ok], k[ok]] = WALL
    return out


def wall_points(cells, spec):
    r, c = np.nonzero(cells == WALL)
    return spec.x0 + (c + .5) * spec.res, spec.y0 + (r + .5) * spec.res


def align(reference, site, points, guess, window=(0.3, 0.3, math.radians(6))):
    """points(로봇 지도의 벽 점)가 reference(현장 격자)의 벽에 가장 잘 겹치는 변환을 찾는다.

    돌려주는 값: (변환, 처음 점수, 고른 점수). 겹치는 부분이 모자라면 처음 변환을 그대로 돌려준다.
    """
    dist = ndi.distance_transform_edt(reference != WALL) * site.res
    known = ndi.binary_dilation(reference != UNKNOWN, iterations=4)
    x, y = points
    if len(x) > 1500:                                   # 점이 많으면 고르게 솎아 빠르게 계산한다
        pick = np.linspace(0, len(x) - 1, 1500).astype(int)
        x, y = x[pick], y[pick]

    def score(tf):
        r, c, ok = site.cells(*tf.point_array(x, y))
        ok &= known[r, c]                               # 짝이 아직 안 가 본 곳의 벽은 비교하지 않는다
        if ok.sum() < MIN_OVERLAP:
            return -1.
        return float(np.exp(-(dist[r, c][ok] / .08) ** 2).mean())

    before = score(guess)
    if before < 0:
        return guess, before, before
    best, best_score = guess, before
    step = [w / 3 for w in window]
    for _ in range(4):                                  # 넓게 훑은 뒤 점점 촘촘하게
        base = best
        for i in range(-3, 4):
            for j in range(-3, 4):
                for k in range(-3, 4):
                    tf = Transform(base.x + i * step[0], base.y + j * step[1], wrap(base.yaw + k * step[2]))
                    v = score(tf)
                    if v > best_score:
                        best, best_score = tf, v
        step = [v / 3 for v in step]
    if best_score - before < MIN_IMPROVEMENT:
        return guess, before, before
    return best, before, best_score


class MapMerger:
    """로봇별 최신 지도와 변환을 들고 있다가 합친 지도를 내준다."""

    def __init__(self, site_spec, starts):
        self.site = site_spec
        self.tf = {name: initial_transform(p) for name, p in starts.items()}
        self.maps = {}                                  # 로봇 -> (cells, GridSpec)
        self.reference = next(iter(starts))             # 첫 번째 로봇의 지도에 나머지를 맞춘다

    def set_map(self, robot, cells, spec):
        self.maps[robot] = (cells, spec)

    def realign(self):
        """기준이 아닌 로봇의 변환을 고친다. 바뀐 로봇만 {이름: (전 점수, 후 점수)}로 돌려준다."""
        changed = {}
        if self.reference not in self.maps:
            return changed
        ref = project(*self.maps[self.reference], self.tf[self.reference], self.site)
        for name, (cells, spec) in self.maps.items():
            if name == self.reference:
                continue
            tf, before, after = align(ref, self.site, wall_points(cells, spec), self.tf[name])
            if tf != self.tf[name]:
                self.tf[name] = tf
                changed[name] = (before, after)
        return changed

    def merge(self, robot_poses=()):
        """한 대라도 벽이라고 하면 벽, 아니면 한 대라도 빈 곳이라고 하면 빈 곳이다(안전한 쪽).

        단, 로봇이 지금 서 있는 자리는 벽일 수 없으므로 짝이 장애물로 찍은 흔적을 지운다.
        """
        out = np.zeros(self.site.shape, np.int8)
        for name, (cells, spec) in self.maps.items():
            out = np.maximum(out, project(cells, spec, self.tf[name], self.site))
        X, Y = self.site.centers()
        for p in robot_poses:
            out[np.hypot(X - p.x, Y - p.y) < ROBOT_CLEAR] = FREE
        return out
