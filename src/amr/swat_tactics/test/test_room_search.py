"""방 안에서 볼 자리 고르기."""
import math

import numpy as np
import pytest
import scipy.ndimage as ndi

from swat_tactics.core.geometry import Pose, wrap
from swat_tactics.core.grid import FREE, UNKNOWN, WALL, GridSpec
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


def test_각_쪼개기_옆으로_열린_사각을_먼저_본다():
    """복도를 지나 앞으로 갈 때 옆 벽감이 미확인이면, 지나치기 전에 그쪽을 보는 자리가 나온다. 이미 봤으면 안 나온다."""
    q = RoomSearch(GridSpec(.05, -1., -1., 100, 80), tuning=Tuning(clearance=.25, look_range=1.6))
    cells = np.full(q.spec.shape, WALL, np.int8)
    free = (q.X > 0) & (q.X < 3.6) & (q.Y > 0) & (q.Y < .7) | (q.X > 1.4) & (q.X < 1.95) & (q.Y >= .7) & (q.Y < 1.8)
    cells[free] = FREE
    q.set_map(cells)
    q.seen = free & (q.Y < .7)
    me, goal = Pose(.5, .35, 0.), Pose(3.2, .35, 0.)
    v = q.slice_view(free, me, goal)
    assert v is not None and .8 < v.x < 2.2 and .5 < v.yaw < 2.6
    w = q.slice_view(free, me, goal, keep_out=[(v.x, v.y)])                     # 그 자리에 대상이 있으면 떨어진 자리를 고르거나 고르지 않는다
    assert w is None or math.hypot(w.x - v.x, w.y - v.y) >= q.tuning.keep_out
    q.seen = free
    assert q.slice_view(free, me, goal) is None


def test_뒤쪽_가까운_자리는_이미_본_바닥_위로만_후진한다():
    from swat_tactics.core.geometry import Pose
    from swat_tactics.core.grid import FREE, GridSpec
    s = RoomSearch(GridSpec.for_site((4., 4.)))
    s.set_map(np.full(s.spec.shape, FREE, np.int8))
    me, back = Pose(2., 2., 0.), Pose(1.5, 2., 0.)
    assert s.back_way(me, back) is None                                         # 아직 안 본 바닥
    s.seen[:] = True
    assert s.back_way(me, back)
    assert s.back_way(me, Pose(2.5, 2., 0.)) is None                            # 앞쪽
    assert s.back_way(me, Pose(1.0, 2., 0.)) is None                            # 너무 멂
    assert s.back_way(me, Pose(1.5, 2., math.pi)) is None                       # 도착해서 뒤를 봐야 하면 돌아서 가는 것과 같다
    assert s.back_way(me, back, [(1.2, 2.)]) is None                            # 뒤에 대상이나 짝이 있음
    assert s.back_way(me, back, [(2.4, 2.)])                                    # 앞에 있는 대상에게서는 물러날 수 있다


def test_크게_돌_때는_미확인_쪽을_훑고_한_바퀴를_돌지_않는다():
    q = RoomSearch(GridSpec(.05, -1., -1., 100, 100), tuning=Tuning(clearance=.25, look_range=1.6))
    free = (abs(q.X - 1.5) < 1.4) & (abs(q.Y - 1.5) < 1.4)
    q.set_map(np.where(free, FREE, WALL).astype(np.int8))
    me = Pose(1.5, 1.5, 0.)
    left = free & (q.Y < 1.)                                                   # 미확인은 오른쪽(-y)에만 있다
    turn = math.radians(160)
    assert q.turn_side(me, turn, left) == pytest.approx(turn - 2 * math.pi)    # 왼쪽 160도 대신 오른쪽 200도
    assert q.turn_side(me, -turn, left) == pytest.approx(-turn)
    assert q.turn_side(me, turn, free & False) == pytest.approx(turn)
    assert q.turn_side(me, 1., left) == pytest.approx(1.)                      # 작은 회전은 그대로
    assert q.turn_side(me, turn, free & False, wound=math.radians(170)) < 0    # 이미 170도를 돌았으면 한 바퀴를 채우지 않고 되돈다


def test_대상이_너무_가까우면_보면서_물러난다():
    q = RoomSearch(GridSpec(.05, -1., -1., 100, 100), tuning=Tuning(clearance=.25, look_range=1.6))
    free = (abs(q.X - 1.5) < 1.4) & (abs(q.Y - 1.5) < 1.4)
    q.set_map(np.where(free, FREE, WALL).astype(np.int8))
    q.seen = free.copy()
    me, person = Pose(1.5, 1.5, 0.), (1.9, 1.5)
    way = q.back_off(me, person, .6, [person])
    assert way is not None and .6 <= person[0] - way[-1][0] < .75 and way[-1][1] == pytest.approx(1.5, abs=.02)
    assert q.back_off(me, (2.3, 1.5), .6) is None                              # 충분히 멀다
    assert q.back_off(me, (1.1, 1.5), .6) is None                              # 등 뒤의 대상 때문에 물러나지 않는다
    assert q.back_off(Pose(.4, 1.5, 0.), (.8, 1.5), .6) is None                # 바로 뒤가 벽이면 그 자리에서 본다
    q.seen[:] = False
    assert q.back_off(me, person, .6, [person]) is None                        # 확인 안 된 바닥으로는 물러나지 않는다


def test_벽_끝에_스치듯_걸린_바닥은_본_것으로_치지_않는다():
    """가상 시험에서 가림막 끝에 1 cm 차이로 가려진 폭탄 자리를 이미 봤다고 치고 지나간 문제."""
    spec = GridSpec(.05, 0., 0., 60, 60)
    cells = np.full(spec.shape, FREE)
    s = RoomSearch(spec, hfov=math.radians(66), tuning=Tuning())
    cells[(abs(s.Y - 1.5) < .05) & (s.X < 1.2)] = WALL          # 왼쪽 벽에서 나온 가림막
    s.set_map(cells)
    graze, sure = Pose(1.55, 1.75, math.radians(215)), Pose(1.6, 1.2, math.radians(180))
    behind = spec.cells(.725, 1.025)[:2]
    assert s.visible(graze, s.hfov)[behind] and not s.floor_view(graze)[behind]
    s.look(graze)
    assert not s.seen[behind]
    s.look(sure)
    assert s.seen[behind]


def test_작은_잡음은_길목을_막지_않는다():
    """가상 시험에서 라이다 잡음 한 점이 가림막 옆 길목을 막아 폭탄이 있는 구석을 못 보고 끝낸 문제."""
    spec = GridSpec(.05, 0., 0., 40, 60)
    cells = np.full(spec.shape, FREE)
    cells[(abs(spec.centers()[1] - 1.5) < .05) & (spec.centers()[0] < 1.2)] = WALL
    cells[spec.centers()[0] > 1.95] = WALL
    dot = np.zeros(spec.shape, bool)
    dot[spec.cells(1.62, 1.52)[:2]] = True
    s = RoomSearch(spec, tuning=Tuning())
    s.set_map(np.where(dot, WALL, cells), dot)
    beyond = spec.cells(.6, .8)[:2]
    assert np.isfinite(s.travel(Pose(1.5, 2.2, 0.))[beyond]) and s.cells[dot] == FREE
    dot[spec.cells(1.67, 1.52)[:2]] = True                      # 두 칸도 잡음
    s.set_map(np.where(dot, WALL, cells), dot)
    assert np.isfinite(s.travel(Pose(1.5, 2.2, 0.))[beyond])
    box = ndi.binary_dilation(dot, np.ones((3, 3)))
    s.set_map(np.where(box, WALL, cells), box)
    assert not np.isfinite(s.travel(Pose(1.5, 2.2, 0.))[beyond]) and (s.cells[box] == WALL).all()
    few = np.zeros(spec.shape, bool)
    few[tuple(np.array([spec.cells(x, 1.52)[:2] for x in (1.57, 1.62, 1.67)]).T)] = True             # 세 칸이면 물체로 보지만, 볼 곳이 남았을 때는 옆으로 지나가 본다
    s.set_map(np.where(few, WALL, cells), few)
    assert not np.isfinite(s.travel(Pose(1.5, 2.2, 0.))[beyond]) and np.isfinite(s.travel(Pose(1.5, 2.2, 0.), squeeze=True)[beyond])


def test_짝이_다_보고_있는_곳은_짝에게_맡긴다():
    """실물 v13b: 두 대가 같은 위쪽만 봐서 가방 쪽을 9초 동안 아무도 안 봤다."""
    q = RoomSearch(GridSpec(.05, -1., -1., 100, 100), tuning=Tuning(clearance=.25, look_range=1.6))
    cells = np.full(q.spec.shape, WALL, np.int8)
    free = (q.X > 0) & (q.X < 3) & (q.Y > 0) & (q.Y < 3)
    cells[free] = FREE
    q.set_map(cells)
    q.seen = free & ~((q.X > 1.2) & (q.X < 1.8) & (q.Y > 2.4))
    me, mate = Pose(.8, 1.5, 0.), Pose(1.5, 1.5, np.pi / 2)
    assert q.idle_yaw(free, me, mate, share=False) is None              # 다른 미확인 쪽을 찾으러 간다
    assert q.idle_yaw(free, me, mate) is not None                       # 다른 곳이 없으면 함께 본다


def test_먼_곳이_더_넓어도_가까운_사각부터_간다():
    """형님 원칙: 가까운 사각지대를 확인하고 들어가기를 되풀이한다."""
    q = RoomSearch(GridSpec(.05, -1., -1., 140, 60), tuning=Tuning(clearance=.25, look_range=1.6))
    cells = np.full(q.spec.shape, WALL, np.int8)
    free = (q.X > 0) & (q.X < 5) & (q.Y > 0) & (q.Y < 1.)
    pocket = lambda x, w: (q.X > x) & (q.X < x + w) & (q.Y >= 1.) & (q.Y < 1.8)
    cells[free | pocket(1.2, .6) | pocket(2.4, 1.6)] = FREE
    q.set_map(cells)
    q.seen = free.copy()
    me = Pose(.6, .5, 0.)
    goal = q.next_view(cells == FREE, me)
    v = q.slice_view(cells == FREE, me, goal) or goal                   # 먼 자리를 골랐어도 가는 길의 가까운 사각에서 먼저 선다
    assert v.x < 2.2 and (q.floor_view(v) & pocket(1.2, .6)).any()


def test_짝이_수색_중이면_상대편으로_건너가지_않는다(search):
    """가상 v16: 남은 작은 틈을 보러 서로의 쪽으로 건너가다 복도에서 15초 넘게 마주 섰다."""
    region = search.cells == FREE
    me, partner = Pose(1., 1.2, 0.), Pose(4., 1.2, 0.)
    spot = search.next_view(region, me, [partner, partner], own_side=True)
    assert spot is not None and spot.distance(me) <= spot.distance(partner)
    search.seen[:] = np.hypot(search.X - 4., search.Y - 1.2) > .9                  # 짝 둘레만 남아도 자기 쪽에서 보거나 맡긴다
    spot = search.next_view(region, me, [partner, partner], own_side=True)
    assert spot is None or spot.distance(me) <= spot.distance(partner)


def test_한_번에_훑기는_가까운_쪽끼리_나누고_다_봤으면_돌지_않는다(search):
    region, me = search.cells == FREE, Pose(1., 1.2, 0.)
    turn = search.sweep_turn(region, me)
    assert turn is not None and abs(turn) > math.pi / 2                          # 혼자면 둘레를 다 본다
    near = search.sweep_turn(region, me, limit=math.radians(60))
    assert near is not None and abs(near) <= math.radians(61)
    for k in range(12):
        search.look(Pose(me.x, me.y, k * math.pi / 6))
    assert search.sweep_turn(region, me) is None
