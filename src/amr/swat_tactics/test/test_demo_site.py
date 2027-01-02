"""실제 시연장 설정(config/demo_site.yaml)이 맵과 맞는지 확인한다. 벽이나 방을 고치면 이 시험부터 돌린다."""
import math
from pathlib import Path

import numpy as np
import pytest
import yaml

from swat_tactics.core.entry import PASS_GAP, assign_sides, cross_entry_pose, crossing_gap, solo_entry_poses, stack_pose
from swat_tactics.core.geometry import Pose, wrap
from swat_tactics.core.grid import FREE, UNKNOWN, WALL, GridSpec
from swat_tactics.core.map_merge import project
from swat_tactics.core.room_search import RoomSearch
from swat_tactics.core.site import load_site, parse_site

CONFIG = Path(__file__).parents[1] / 'config'
BODY = .17


@pytest.fixture(scope='module', params=['demo_site.yaml', 'swat_map_site.yaml'], ids=['도면', 'SLAM맵'])
def demo(request):
    return load_site(CONFIG / request.param)


@pytest.fixture(scope='module')
def search(demo):
    """map_server 처럼 pgm 을 읽어 격자로 바꾼다."""
    info = yaml.safe_load(open(demo.map_file))
    raw = (CONFIG / info['image']).read_bytes().split(b'\n', 3)
    w, h = map(int, raw[1].split())
    img = np.frombuffer(raw[3], np.uint8).reshape(h, w)[::-1]
    cells = np.where(img == 0, WALL, np.where(img > 250, FREE, UNKNOWN)).astype(np.int8)
    spec = GridSpec.for_site(demo.size)
    s = RoomSearch(spec, tuning=demo.tuning)
    s.set_map(project(cells, GridSpec(info['resolution'], *info['origin'][:2], w, h), demo.map_pose.inverse(), spec))
    return s


def gap(search, p):
    r, c, ok = search.spec.cells(p.x, p.y)
    assert ok and search.cells[r, c] == FREE
    return search.dist[r, c]


def test_설_자리는_모두_벽에서_떨어져_있고_갈_수_있다(demo, search):
    k, points = demo.tuning, list(demo.start.values()) + [p for v in demo.patrol.values() for p in v]
    for room in demo.rooms.values():
        points += [search.free_spot(stack_pose(room.door, s, k, room.stack)) for s in (1, -1)]
        points += [search.free_spot(cross_entry_pose(room.door, s, k)) for s in (1, -1)] if room.kind == 'big' else solo_entry_poses(room.door, k)
    travel = search.travel(demo.start['robot1'])
    for p in points:
        assert gap(search, p) > BODY + .05, p
        r, c, _ = search.spec.cells(p.x, p.y)
        assert np.isfinite(travel[max(0, r - 2):r + 3, max(0, c - 2):c + 3]).any(), p


def test_대기_자리와_진입_자리에서_두_대가_겹치지_않는다(demo, search):
    k = demo.tuning
    for room in demo.rooms.values():
        a, b = (search.free_spot(stack_pose(room.door, s, k, room.stack)) for s in (1, -1))
        assert a.distance(b) > 2 * BODY + .15
        assert room.depth(a.x, a.y) < -.2 and room.depth(b.x, b.y) < -.2
    a, b = (search.free_spot(cross_entry_pose(demo.rooms['A'].door, s, k)) for s in (1, -1))
    assert a.distance(b) > 2 * BODY + .15


def test_작은_방_경계_자리는_들어가는_길을_막지_않는다(demo):
    room = demo.rooms['A1']
    sides = assign_sides(room.door, {'robot1': Pose(3.2, 3., 0.), 'robot2': Pose(2., 1., 0.)}, demo.tuning, room.stack)
    first, second = sorted((stack_pose(room.door, s, demo.tuning, room.stack) for s in sides.values()), key=lambda p: p.distance(room.door))
    end = solo_entry_poses(room.door, demo.tuning)[0]
    for t in np.linspace(0, 1, 30):
        assert math.hypot(first.x + t * (end.x - first.x) - second.x, first.y + t * (end.y - first.y) - second.y) > 2 * BODY + .05


@pytest.mark.parametrize('name', ['A', 'A1', '복도'])
def test_방의_바닥을_모두_볼_수_있다(demo, search, name):
    """혼자서 다음 자리 고르기를 되풀이해도 거의 다 확인하고 스스로 끝낸다. 후보 자리를 무작위로 뽑으므로 여섯 번의 평균으로 본다(가는 길에 보는 것은 안 넣어 실제보다 낮게 나온다)."""
    room, seen, open_seen = demo.areas()[name], [], []
    region = search.region(room, demo.children(name))
    open_floor = region & (search.dist > .15)
    for seed in range(6):
        search.random = np.random.default_rng(seed)
        search.seen[:] = False
        search.tries[:] = 0
        search.visited.clear()
        p = solo_entry_poses(room.door, demo.tuning)[0] if name in demo.rooms else demo.start['robot1']
        for _ in range(40):
            search.look(p)
            search.arrived(p)
            q = search.next_view(region, p)
            if q is None:
                break
            p = q
        assert q is None
        seen.append(search.coverage(region))
        open_seen.append((open_floor & search.seen).sum() / open_floor.sum())
    # SLAM 맵은 벽 선이 울퉁불퉁해 벽에 붙은 칸 몇 개가 안 보인다. 벽에서 15 cm 넘게 떨어진 바닥은 거의 다 봐야 한다
    slam = demo.map_file.endswith('SWAT_map.yaml')
    assert np.mean(seen) > (.96 if slam else .97) and min(seen) > .93
    assert np.mean(open_seen) > .97 and min(open_seen) > .94


def test_대기_자리를_직접_적을_때는_문밖_두_자리여야_한다():
    d = yaml.safe_load(open(CONFIG / 'demo_site.yaml'))
    d['rooms']['A1']['stack'] = [[1.0, 2.9, 0], [1.9, 2.5, 0]]
    with pytest.raises(ValueError):
        parse_site(d)


def test_얇은_벽_너머에서는_대상을_보지_않는다(demo, search):
    """폭탄이 벽에서 25 cm 떨어져 있어도 벽 반대쪽 자리를 고르면 안 된다."""
    bomb, cells = (3.42, 3.33), search.cells.copy()
    added = np.hypot(search.X - bomb[0], search.Y - bomb[1]) < .12
    search.set_map(np.where(added, WALL, cells), added)
    try:
        for angle in range(0, 360, 30):
            q = search.observe_view(bomb, math.radians(angle), Pose(3.2, 1.2, 0.), doors=demo.passages())
            assert q is not None and q.x < 3.69
    finally:
        search.set_map(cells)


@pytest.mark.parametrize('person', [(.25, .30), (.60, .30), (.25, 1.48)])
def test_작은_방에서_먼저_들어간_로봇은_좁은_목을_비켜_관찰한다(demo, search, person):
    room = demo.rooms['A1']
    p = solo_entry_poses(room.door, demo.tuning)[0]
    q = search.observe_view(person, math.atan2(p.y - person[1], p.x - person[0]), p, doors=demo.passages())
    assert min(q.distance(c) for c in (room.door, *room.narrow)) > demo.tuning.join_clear


def test_이미_본_자세를_다시_고르지_않는다(demo, search):
    """몇 cm, 몇 도 어긋나게 서서 남은 칸이 안 보여도 같은 자리를 맴돌지 않는다(시연장 시험에서 12초 맴돈 문제)."""
    search.seen[:], search.tries[:] = False, 0
    search.visited.clear()
    room = demo.rooms['A1']
    p, goals = solo_entry_poses(room.door, demo.tuning)[0], []
    for _ in range(8):
        search.arrived(p)                   # 아무것도 새로 보지 못한 것으로 친다
        p = search.next_view(search.region(room), p)
        if p is None:
            break
        assert all(p.distance(g) > .19 or abs(wrap(p.yaw - g.yaw)) > math.radians(24) for g in goals)
        goals.append(p)


def test_합류하는_로봇은_앞_로봇을_비집고_지나가지_않는다(demo, search):
    """앞 로봇이 작은 방 통로 가운데에 서 있으면, 합류하는 로봇은 그 뒤에서 관찰한다(시연장 시험에서 4 cm 까지 붙은 문제)."""
    lead = Pose(.71, 1.84, 0.)
    if search._observe((.60, .30), 0., Pose(1.9, 3.0, math.pi), [lead, lead], demo.passages(), [lead, lead]) is None:
        pytest.skip('이 맵에는 앞 로봇 뒤에서 볼 자리가 없다. 길이 막히면 keep_apart 가 15 cm 앞에서 세운다')
    q = search.observe_view((.60, .30), 0., Pose(1.9, 3.0, math.pi), [lead, lead], demo.passages())
    assert q is not None and q.distance(lead) > .54
    travel = search.travel(Pose(1.9, 3.0, math.pi), [lead])                 # 짝 옆 15 cm 를 지키며 갈 수 있는 자리여야 한다
    r, c, _ = search.spec.cells(q.x, q.y)
    assert np.isfinite(travel[r, c])


def test_두_대는_서로_다른_쪽을_고른다(demo, search):
    """짝이 볼 자세를 알려 주면, 그 화면과 거의 겹치지 않고 짝에게서 떨어진 자리를 고른다."""
    search.seen[:], search.tries[:] = False, 0
    search.visited.clear()
    room, k = demo.rooms['A'], demo.tuning
    region, a, b = search.region(room, demo.children('A')), Pose(3.0, 1.2, math.pi), Pose(3.0, .4, math.pi)
    first = search.next_view(region, a, [b, b], partner_view=b)
    second = search.next_view(region, b, [a, first], partner_view=first)
    views = [search.visible(p, search.hfov, reach=k.look_range) for p in (first, second)]
    assert (views[0] & views[1]).sum() < .35 * min(v.sum() for v in views) and first.distance(second) > k.partner_distance


def test_순찰은_복도에서_서로_반대_방향이고_비켜_갈_수_있다(demo):
    a, b = demo.patrol['robot1'], demo.patrol['robot2']
    assert all(demo.room_at(p.x, p.y) is None for p in a + b)
    assert (a[0].y - a[1].y) * (b[0].y - b[1].y) < 0
    assert min(abs(p.x - q.x) for p in a for q in b) > 2 * BODY + .15


def test_시연장에서는_두_대가_동시에_출발해도_엇갈리는_점에서_안_부딪힌다(demo):
    room, k = demo.rooms['A'], demo.tuning
    near, far = sorted((stack_pose(room.door, s, k, room.stack) for s in (1, -1)), key=lambda p: p.distance(room.door))
    side = 1 if near == room.stack[0] else -1
    gap, need = crossing_gap(near, cross_entry_pose(room.door, side, k), far, cross_entry_pose(room.door, -side, k))
    assert gap >= need


def test_길을_막고_있으면_짝의_길에서_비켜선다(search):
    """서서 짝의 등 뒤를 보던 로봇이 짝이 지나갈 길을 막은 경우. 시연장 시험에서 7 cm 까지 붙은 자리다."""
    me, partner = Pose(2.15, 2.91, 0.), Pose(2.80, 2.66, math.pi)
    way = [Pose(2.8 - .1 * i, 2.66 - .02 * i) for i in range(8)] + [Pose(2.0, 2.5 - .1 * i) for i in range(6)]
    spot = search.step_aside(me, partner, way)
    assert spot and min(spot.distance(w) for w in way) > PASS_GAP and spot.distance(partner) > PASS_GAP
    assert gap(search, spot) > BODY + .05


def test_맵을_다시_따도_방과_자리는_도면의_것을_쓴다():
    a, b = load_site(CONFIG / 'demo_site.yaml'), load_site(CONFIG / 'swat_map_site.yaml')
    assert a.rooms == b.rooms and a.start == b.start and a.patrol == b.patrol and b.map_file.endswith('SWAT_map.yaml')
    p = b.map_pose.pose(Pose(0., 0., 0.))
    assert (p.x, p.y) == (5.096, 1.138) and abs(math.degrees(p.yaw) - 177.96) < 1e-6
    back = b.map_pose.inverse().pose(p)
    assert math.hypot(back.x, back.y) < 1e-9


def test_실제_로봇_파일은_이름만_다르다():
    a, b = load_site(CONFIG / 'swat_map_site.yaml'), load_site(CONFIG / 'swat_real_site.yaml')
    assert list(b.start) == list(b.patrol) == ['robot8', 'robot2']
    assert list(a.start.values()) == list(b.start.values()) and list(a.patrol.values()) == list(b.patrol.values())
    assert a.map_pose == b.map_pose and a.map_file == b.map_file


def test_칸막이_끝을_넓게_돌아도_문밖_짝에게_안_막힌다():
    """두 노트북 가상 시험에서 나온 실제 Nav2 경로. 문밖 짝과 1~3 cm 가 모자라 작은 방에 못 들어갔다."""
    from swat_tactics.core.keep_apart import must_wait
    demo = load_site(CONFIG / 'demo_site.yaml')
    way = [(1.86, 2.40), (1.96, 2.40), (2.03, 2.47), (2.06, 2.53), (2.02, 2.57), (1.99, 2.67), (1.99, 2.80), (1.94, 2.94), (1.86, 3.06), (1.59, 3.15), (1.04, 3.12)]
    guard = demo.rooms['A1'].stack[1]
    for x, y in ((0., 0.), (-.03, 0.), (0., -.03)):            # 짝이 3 cm 어긋나 서도
        partner = Pose(guard.x + x, guard.y + y, 0.)
        assert not any(must_wait(Pose(*p), way, partner, None, True) for p in way)
    assert must_wait(Pose(*way[1]), way, Pose(2.47, 2.74, 0.), None, True)      # 예전 자리는 막혔다


def test_교차_진입은_문밖_자리에서_곧은_길로_들어간다(search, demo):
    """돌아가는 길을 내면 뒤 로봇이 10초 넘게 늦었다(가제보). 두 길 모두 벽에서 23 cm 넘게 떨어지고, 처음 방향이 서 있던 방향과 거의 같다."""
    room, k = demo.rooms['A'], demo.tuning
    for s in (1, -1):
        a, b = stack_pose(room.door, s, k, room.stack), search.free_spot(cross_entry_pose(room.door, s, k))
        way = search.straight(a, b)
        assert way and way[-1] == pytest.approx((b.x, b.y))
        assert abs(wrap(math.atan2(b.y - a.y, b.x - a.x) - a.yaw)) < .25


def whole(search, demo):
    return np.logical_or.reduce([search.region(r, demo.children(r.name)) for r in demo.rooms.values()])


@pytest.fixture
def fresh(search):
    """아무 데도 안 본 상태로 시작하고, 끝나면 다시 지운다."""
    search.seen[:] = False
    yield search
    search.seen[:] = False


def test_서_있을_때_이미_본_쪽을_보고_있으면_미확인_쪽으로_돈다(fresh, demo):
    """팀 지시: 클리어하는 동안에는 잠깐 멈출 때라도 확인 안 된 영역을 본다."""
    p = fresh.free_spot(Pose(2.6, .8, 0.))
    fresh.look(p)
    yaw = fresh.idle_yaw(whole(fresh, demo), p)
    assert abs(wrap(yaw - p.yaw)) > .5
    turned = Pose(p.x, p.y, yaw)
    assert (fresh.visible(turned, fresh.hfov, reach=demo.tuning.look_range) & fresh.remaining(whole(fresh, demo))).sum() * fresh.spec.res ** 2 > .1
    assert fresh.idle_yaw(whole(fresh, demo), turned) == turned.yaw       # 미확인 바닥이 화면에 있으면 더 돌지 않는다


def test_큰_방을_다_보면_작은_방으로_이어지는_통로를_본다(fresh, demo):
    a, a1 = demo.rooms['A'], demo.rooms['A1']
    fresh.seen |= fresh.region(a, [a1])
    p = fresh.free_spot(Pose(2.4, 2.5, 0.))
    yaw = fresh.idle_yaw(whole(fresh, demo), p)
    assert abs(wrap(yaw - math.atan2(a1.door.y - p.y, a1.door.x - p.x))) < .6


def test_다_확인했으면_따로_볼_방향이_없다(fresh, demo):
    fresh.seen[:] = True
    assert fresh.idle_yaw(whole(fresh, demo), Pose(2.6, .8, 0.)) is None


def test_테러범을_지켜볼_때는_화면에_둔_채로_미확인_쪽을_고른다(fresh, demo):
    p, person = fresh.free_spot(Pose(2.6, .8, 0.)), (2.6, 2.2)
    fresh.look(p)
    yaw = fresh.idle_yaw(whole(fresh, demo), p, keep=person)
    assert abs(wrap(yaw - math.atan2(person[1] - p.y, person[0] - p.x))) < fresh.hfov / 2


def test_칸막이_너머를_보이는_곳으로_착각하지_않는다(fresh, demo):
    """가제보에서 얇은 칸막이를 건너뛰어 벽을 계속 바라봤다. 고른 쪽에는 정말 보이는 미확인 바닥이 있거나, 통로가 있어야 한다."""
    a, a1 = demo.rooms['A'], demo.rooms['A1']
    fresh.seen |= fresh.region(a, [a1])
    for x, y in ((1.9, 1.6), (2.0, 1.0), (1.9, .8)):
        p = fresh.free_spot(Pose(x, y, 0.))
        yaw = fresh.idle_yaw(whole(fresh, demo), p)
        assert abs(wrap(yaw - math.pi)) > .5, (x, y)


def test_문_옆_코너의_짝은_들어가는_길을_막지_않고_안을_본다(demo, search):
    """짝이 들어간 뒤에 자리를 옮기면 그동안 방을 등진다(실물 v13b). 처음부터 끝까지 서 있을 자리여야 한다."""
    room, floor = demo.rooms['A1'], search.region(demo.rooms['A1'])
    guard, lead = room.guard, next(p for p in room.stack if p != room.guard)
    assert gap(search, guard) >= demo.tuning.clearance
    assert (search.floor_view(guard, 3.) & floor).sum() * search.spec.res ** 2 > .4
    way = [lead, *room.entry]
    for a, b in zip(way, way[1:]):
        for t in np.linspace(0, 1, 30):
            x, y = a.x + t * (b.x - a.x), a.y + t * (b.y - a.y)
            assert math.hypot(x - guard.x, y - guard.y) > demo.tuning.partner_distance
            assert gap(search, Pose(x, y, 0.)) >= .23


def test_작은_방은_각을_쪼개서_조금씩_연다(demo, search):
    """실물 v14: 가림막 뒤 0.6 m2 가 한꺼번에 옆에서 열리는데 3초 동안 앞만 보고 지나갔다."""
    room = demo.rooms['A1']
    floor = search.region(room) & (search.dist > .1)
    corner = floor & (search.X > .85) & (search.X < 1.40) & (search.Y > 2.5) & (search.Y < 2.95)
    behind = floor & (search.X > .8) & (search.X < 1.4) & (search.Y > 1.5) & (search.Y < 2.4)
    area = search.spec.res ** 2
    left, first, second = room.entry
    assert room.depth(left.x, left.y) < 0 and (search.floor_view(left) & corner).sum() > .8 * corner.sum()       # 문턱에서 왼쪽 구석부터
    seen = search.floor_view(left) | search.floor_view(room.guard)
    way = [(left, first), (first, second)]
    for a, b in way:                                    # 다음 자리까지 가는 동안 옆에서 열리는데 안 본 넓이가 늘 작다
        yaw = math.atan2(b.y - a.y, b.x - a.x)
        seen = seen | search.floor_view(a)
        for t in np.linspace(0, 1, 12):
            p = Pose(a.x + t * (b.x - a.x), a.y + t * (b.y - a.y), yaw)
            seen = seen | search.floor_view(p)
            assert (behind & search.visible(Pose(p.x, p.y), reach=1.) & ~seen).sum() * area < .3
    assert ((seen | search.floor_view(second)) & behind).sum() > .7 * behind.sum()


def test_마지막_목격_위치를_먼저_본다(demo, search):
    room = demo.rooms['A']
    search.seen[:] = False
    region, me = search.region(room), Pose(3.3, .8, math.pi)
    picks = {}
    for spot in ((2.0, .4), (2.0, 3.2)):
        search.random = np.random.default_rng(0)
        g = search.next_view(region, me, first=spot)
        picks[spot] = np.hypot(search.X - spot[0], search.Y - spot[1])[search.visible(g, search.hfov, reach=1.6) & region]
    assert (picks[(2.0, .4)] < .5).sum() > 10


def test_기둥_모서리에_붙어_막히면_벽에서_떨어지는_쪽으로_빠진다(demo, search):
    search.seen = search.cells == FREE
    me, goal = Pose(2.97, 2.50, 1.7), Pose(2.60, 2.94, 0.)                     # 가상 시험에서 30초 넘게 못 나온 자리
    way = search.way_out(me, goal)
    assert way and gap(search, Pose(*way[-1], 0.)) > gap(search, me) + .04 and math.dist(way[0], way[-1]) < .35
    assert search.way_out(me, goal, [way[-1]]) != way                          # 그쪽에 짝이 서 있으면 다른 쪽
    assert search.way_out(Pose(3.0, 2.9, 0.), goal) is None                    # 벽에서 먼 곳에서는 쓰지 않는다
