"""라이다로 짝의 위치를 직접 재는 계산."""
import math

import numpy as np
import pytest

from swat_tactics.core.geometry import Pose
from swat_tactics.core.partner_range import locate

PARTS = [(.031, .114, .01), (.031, -.114, .01), (-.076, .091, .01), (-.076, -.091, .01), (-.04, 0., .045)]
N, STEP = 540, 2 * math.pi / 540


def scan(partner, noise=.005, seed=0, wall=None):
    """원점에 있는 라이다가 본 짝(기둥 네 개와 상자). wall: 이 x 에 세로 벽."""
    a, g = -math.pi + np.arange(N) * STEP, np.random.default_rng(seed)
    d = np.full(N, np.inf)
    if wall:
        d = np.where(np.cos(a) > .05, wall / np.maximum(np.cos(a), .05), d)
    for x, y, r in PARTS:
        px, py = partner.x + math.cos(partner.yaw) * x - math.sin(partner.yaw) * y, partner.y + math.sin(partner.yaw) * x + math.cos(partner.yaw) * y
        along, side = px * np.cos(a) + py * np.sin(a), -px * np.sin(a) + py * np.cos(a)
        d = np.where((along > 0) & (abs(side) < r), np.minimum(d, along - np.sqrt(np.maximum(r * r - side ** 2, 0))), d)
    return d + g.normal(0, noise, N)


def look(d, heard, **k):
    return locate(d, -math.pi, STEP, Pose(0., 0., 0.), heard, **k)


@pytest.mark.parametrize('away', [.45, .7, 1.0, 1.4])
def test_들은_위치가_틀려도_실제_위치를_3cm_안으로_찾는다(away):
    g, errors, found = np.random.default_rng(1), [], 0
    for k in range(60):
        a, turn, e = g.uniform(-3.1, 3.1), g.uniform(-3.1, 3.1), g.uniform(-.09, .09, 2)
        true = Pose(away * math.cos(a), away * math.sin(a), turn)
        p = look(scan(true, seed=k), Pose(true.x + e[0], true.y + e[1], turn + g.normal(0, .05)))
        if p:
            found += 1
            errors.append(math.hypot(p.x - true.x, p.y - true.y))
    assert found > 50
    assert np.mean(np.array(errors) < .03) > .9


def test_짝이_안_보이면_None():
    assert look(np.full(N, np.inf), Pose(1., 0., 0.)) is None


def test_벽을_짝으로_세지_않는다():
    d = scan(Pose(5., 5., 0.), wall=1.0)
    assert look(d, Pose(.95, 0., 0.), clear=lambda x, y: x < .85) is None
    true = Pose(.7, 0., 1.)
    p = look(scan(true, wall=1.0), Pose(.78, .05, 1.), clear=lambda x, y: x < .85)
    assert p and math.hypot(p.x - true.x, p.y - true.y) < .03
