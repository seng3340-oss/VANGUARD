"""방 안에서 볼 자리 고르기."""
import math

import numpy as np
import pytest

from swat_tactics.core.geometry import Pose, wrap
from swat_tactics.core.grid import UNKNOWN
from swat_tactics.core.room_search import RoomSearch
from swat_tactics.core.site import Tuning

KEEP_OUT, PARTNER_DISTANCE = Tuning().keep_out, Tuning().partner_distance


@pytest.fixture
def search(spec, world):
    s = RoomSearch(spec)
    s.set_map(world)
    return s


def test_벽_뒤는_본_것이_아니다(search, spec):
    search.look(Pose(4., 1.2, math.pi / 2))
    r, c, _ = spec.cells([4., 4.], [2., 3.])
    assert search.seen[r[0], c[0]] and not search.seen[r[1], c[1]]


def test_작은_방은_큰_방의_할_일에서_뺀다(search, site, spec):
    region = search.region(site.rooms['A'], site.children('A'))
    r, c, _ = spec.cells([1., 4.], [9., 6.])
    assert not region[r[0], c[0]] and region[r[1], c[1]]


def test_기둥_뒤까지_끝까지_본다(search, site):
    region, pose = search.region(site.rooms['A'], site.children('A')), Pose(2.6, 3., math.pi / 2)
    for n in range(60):
        g = search.next_view(region, pose)
        if g is None:
            break
        for a in np.linspace(0, wrap(g.yaw - pose.yaw), 6):                 # 도는 동안에도 본다
            search.look(Pose(g.x, g.y, pose.yaw + a))
        pose = g
        search.arrived(pose)
    assert g is None and search.coverage(region) > .97, (n, search.coverage(region))


def test_못_가는_칸은_포기한다(search, site, spec):
    """지도에 끝내 안 나타나는 칸이 있어도 맴돌지 않는다."""
    X, Y = spec.centers()
    m = search.cells.copy()
    m[(X > 5.4) & (Y > 8.6) & (X < 6.9) & (Y < 9.9)] = UNKNOWN
    search.set_map(m)
    region, pose = search.region(site.rooms['A'], site.children('A')), Pose(2.6, 3., 1.5)
    for _ in range(60):
        g = search.next_view(region, pose)
        if g is None:
            return
        search.look(g), search.arrived(g)
        pose = g
    raise AssertionError('같은 곳을 맴돈다')


def test_짝과_폭탄에서_떨어진_자리만_고른다(search, site):
    region, partner, bomb = search.region(site.rooms['A']), Pose(3.2, 3.4), (4., 6.)
    pose = Pose(2.1, 3.1, 1.5)
    for _ in range(15):
        g = search.next_view(region, pose, partner, [bomb])
        if g is None:
            break
        assert g.distance(partner) > PARTNER_DISTANCE - .05 and math.hypot(g.x - bomb[0], g.y - bomb[1]) > KEEP_OUT - .05
        search.look(g), search.arrived(g)
        pose = g


def test_관찰_자리는_거리를_두고_대상을_본다(search):
    target = (.8, 9.2)
    g = search.observe_view(target, 0., Pose(2., 8.6))
    assert KEEP_OUT < math.hypot(g.x - target[0], g.y - target[1]) < 2.4
    assert abs(wrap(math.atan2(target[1] - g.y, target[0] - g.x) - g.yaw)) < .01


def test_벽에_붙은_목표는_빈_자리로_옮긴다(search):
    p = search.free_spot(Pose(4.6, 4.65, 1.))
    assert p.distance(Pose(4.6, 4.65)) < .5 and search.dist[tuple(int(v) for v in search.spec.cells(p.x, p.y)[:2])] > .2
    assert search.free_spot(Pose(3.3, 6.)).distance(Pose(3.3, 6.)) < .06


def test_관찰_자리는_문_앞을_막지_않는다(search, site):
    door = site.rooms['B1'].door
    here = Pose(door.x, door.y + .45, 1.5)                                  # 막 들어온 자리에서도 대상이 보인다
    blocked, clear = search.observe_view((13.2, 9.3), -1.9, here), search.observe_view((13.2, 9.3), -1.9, here, doors=[door])
    assert blocked.distance(door) < .75 < clear.distance(door)


def test_포기한_칸이_빈_바닥으로_드러나면_다시_본다(search, site, spec):
    X, Y = spec.centers()
    region, m = search.region(site.rooms['A'], site.children('A')), search.cells.copy()
    hidden = (X > 5.4) & (Y > 8.6) & (X < 6.9) & (Y < 9.9)
    m[hidden] = UNKNOWN
    known, pose = search.cells, Pose(6., 7.8, 1.57)
    search.set_map(m)
    search.look(pose), search.arrived(pose)
    before = (search.remaining(region) & hidden).sum()
    search.set_map(known)
    assert (search.remaining(region) & hidden).sum() > before + 50


def test_지도에_찍힌_대상도_볼_자리를_찾는다(search, spec):
    """새 물체는 합친 지도에 벽으로 들어간다. 그 때문에 볼 자리가 없다고 하면 안 된다."""
    X, Y = spec.centers()
    cells = search.cells.copy()
    cells[(abs(X - 9.) < .15) & (abs(Y - 6.2) < .15)] = 2
    search.set_map(cells)
    assert search.observe_view((9., 6.2), 0., Pose(9.5, 4.)) is not None
