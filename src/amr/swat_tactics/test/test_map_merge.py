"""두 SLAM 지도 합치기."""
import math

import numpy as np
import pytest

from swat_tactics.core.geometry import Pose, Transform, wrap
from swat_tactics.core.grid import FREE, UNKNOWN, WALL, GridSpec, from_occupancy, to_occupancy
from swat_tactics.core.map_merge import MapMerger, align, project, wall_points


def slam_map(world, spec, placed, keep):
    """실제로 놓인 자리(placed)를 원점으로 하는 SLAM 지도를 정답 지도에서 만든다."""
    own = GridSpec(.05, -15., -12., 600, 480)
    X, Y = spec.centers()
    known = np.where(keep(X, Y), world, UNKNOWN).astype(np.int8)
    return project(known, spec, Transform(placed.x, placed.y, placed.yaw).inverse(), own), own


def test_점유_격자_변환은_갔다_와도_같다():
    a = np.array([[-1, 0, 100]], np.int8)
    assert (to_occupancy(from_occupancy(a, 1, 3)) == a).all()


@pytest.mark.parametrize('dx, dy, deg', [(.08, -.05, 3.), (-.2, .15, -4.), (.25, .2, 5.)])
def test_잘못_놓인_만큼_고친다(world, spec, site, dx, dy, deg):
    placed = Pose(12.9 + dx, 1.2 + dy, wrap(math.pi + math.radians(deg)))
    m = MapMerger(spec, site.start)
    m.set_map('robot1', *slam_map(world, spec, site.start['robot1'], lambda X, Y: X < 10))
    m.set_map('robot2', *slam_map(world, spec, placed, lambda X, Y: X > 4))
    assert 'robot2' in m.realign()
    t = m.tf['robot2']
    assert math.hypot(t.x - placed.x, t.y - placed.y) < .06 and abs(wrap(t.yaw - placed.yaw)) < math.radians(1.)


def test_겹치는_곳이_없으면_그대로_둔다(world, spec, site):
    m = MapMerger(spec, site.start)
    before = m.tf['robot2']
    m.set_map('robot1', *slam_map(world, spec, site.start['robot1'], lambda X, Y: X < 5))
    m.set_map('robot2', *slam_map(world, spec, site.start['robot2'], lambda X, Y: X > 9))
    assert m.realign() == {} and m.tf['robot2'] == before


def test_이미_맞으면_바꾸지_않는다(world, spec):
    t = Transform()
    assert align(world, spec, wall_points(world, spec), t)[0] == t


def test_합칠_때_벽이_우선이고_로봇_자리는_비운다(spec, site):
    m = MapMerger(spec, {'robot1': Pose(0, 0, 0), 'robot2': Pose(0, 0, 0)})
    a, b = np.full(spec.shape, FREE, np.int8), np.zeros(spec.shape, np.int8)
    r, c, _ = spec.cells([3., 6.], [3., 6.])
    b[r, c] = WALL
    m.set_map('robot1', a, spec), m.set_map('robot2', b, spec)
    out = m.merge([Pose(6., 6.)])
    assert out[r[0], c[0]] == WALL and out[r[1], c[1]] == FREE
