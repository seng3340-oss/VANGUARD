"""기존 맵과 라이다 비교: 맵에 없던 물체 찾기."""
import math

import numpy as np
import pytest

from swat_tactics.core.geometry import Pose
from swat_tactics.core.grid import FREE, WALL, GridSpec
from swat_tactics.core.map_compare import MapCompare

STEP = 2 * math.pi / 540


def scan(cells, spec, pose, reach=8.):
    """실제 세상(cells)에서 pose 의 라이다가 재는 거리."""
    a = pose.yaw - math.pi + np.arange(540) * STEP
    d = np.arange(.05, reach, .02)
    r, c, ok = spec.cells(pose.x + np.cos(a)[:, None] * d, pose.y + np.sin(a)[:, None] * d)
    hit = (cells[r, c] == WALL) & ok
    return np.where(hit.any(1), d[hit.argmax(1)], np.inf)


def add(cells, spec, x, y, size):
    X, Y = spec.centers()
    out = cells.copy()
    out[(abs(X - x) < size / 2) & (abs(Y - y) < size / 2)] = WALL
    return out


def look(compare, cells, spec, poses, error=(0., 0., 0.), times=6):
    """위치가 error 만큼 틀린 채로 여러 번 재고, 1초마다 하는 정리도 함께 한다."""
    out = []
    for p in poses:
        believed = Pose(p.x + error[0], p.y + error[1], p.yaw + error[2])
        for _ in range(times):
            compare.add_scan(believed, scan(cells, spec, p), -math.pi, STEP)
        out = compare.objects()
    return out


PATH = [Pose(3. + .3 * i, 3.4 + .2 * i, .8) for i in range(6)]


def test_달라진_것이_없으면_아무것도_찾지_않는다(world, spec):
    assert look(MapCompare(world, spec), world, spec, PATH) == []


@pytest.mark.parametrize('error', [(.05, -.04, math.radians(1.)), (-.06, .03, -math.radians(1.))])
def test_위치가_조금_틀려도_벽을_새_물체로_보지_않는다(world, spec, error):
    assert look(MapCompare(world, spec), world, spec, PATH, error) == []


@pytest.mark.parametrize('size', [.2, .4])
def test_새로_놓인_물체를_찾는다(world, spec, size):
    found = look(MapCompare(world, spec), add(world, spec, 3.3, 6.2, size), spec, PATH)
    assert len(found) == 1 and math.hypot(found[0].x - 3.3, found[0].y - 6.2) < .25


def test_치우면_목록에서_사라진다(world, spec):
    m = MapCompare(world, spec)
    assert look(m, add(world, spec, 3.3, 6.2, .4), spec, PATH)
    assert look(m, world, spec, PATH[::-1] * 2) == []


def test_지운_짝과_빈_값은_쓰지_않는다(world, spec):
    m = MapCompare(world, spec)
    m.add_scan(PATH[0], np.full(540, np.nan), -math.pi, STEP)
    m.add_scan(PATH[0], np.full(540, np.inf), -math.pi, STEP)
    assert m.score.max() == 0


def test_합친_지도에_새_물체가_벽으로_들어간다(world, spec):
    m = MapCompare(world, spec)
    look(m, add(world, spec, 3.3, 6.2, .4), spec, PATH)
    X, Y = spec.centers()
    near = np.hypot(X - 3.3, Y - 6.2) < .35
    assert (m.merged()[near] == WALL).any() and not (world[near] == WALL).any()


def test_가까이_붙은_물체_셋이_한_번호를_나눠_갖지_않는다():
    spec = GridSpec(.05, 0., 0., 60, 60)
    c = MapCompare(np.full(spec.shape, FREE, np.int8), spec)
    for r, k in ((20, 20), (20, 28), (28, 20)):
        c.score[r:r + 3, k:k + 3] = 24
    for _ in range(5):
        out = c.objects()
    assert len(out) == 3 and len({b.id for b in out}) == 3
