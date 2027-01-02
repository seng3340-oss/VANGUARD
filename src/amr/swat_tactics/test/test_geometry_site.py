"""좌표 변환, 문 앞 자리 계산, 맵 설정 파일 검사."""
import math

import pytest
import yaml

from conftest import SITE_FILE
from swat_tactics.core.entry import assign_sides, cross_entry_pose, solo_entry_poses, stack_pose
from swat_tactics.core.geometry import Pose, Transform, wrap
from swat_tactics.core.site import parse_site


def raw():
    return yaml.safe_load(SITE_FILE.read_text(encoding='utf-8'))


def test_변환을_갔다_오면_제자리():
    t, p = Transform(1.2, -3., 2.1), Pose(.7, .4, 3.)
    q = t.inverse().pose(t.pose(p))
    assert (q.x, q.y) == pytest.approx((p.x, p.y)) and wrap(q.yaw - p.yaw) == pytest.approx(0, abs=1e-9)


def test_대기는_문밖_양옆_진입은_안쪽_반대편(site):
    for room in site.rooms.values():
        for side in (1, -1):
            out, inside = stack_pose(room.door, side), cross_entry_pose(room.door, side)
            assert room.depth(out.x, out.y) < -.3 and room.depth(inside.x, inside.y) > .3
            left = lambda p: -(p.x - room.door.x) * math.sin(room.door.yaw) + (p.y - room.door.y) * math.cos(room.door.yaw)
            assert left(out) * side > .3 and left(inside) * side < -.3     # 서로 엇갈린다


def test_대기_자리는_문_정면을_피한다(site):
    room = site.rooms['A']
    assert abs(stack_pose(room.door, 1).x - room.door.x) > room.door_width / 2


def test_두_로봇은_반대쪽에_선다(site):
    sides = assign_sides(site.rooms['A'].door, site.start)
    assert sorted(sides.values()) == [-1, 1]
    assert sides['robot1'] == 1                                             # 왼쪽에서 출발한 로봇이 왼쪽


def test_혼자_진입은_양쪽_구석을_차례로(site):
    a, b = solo_entry_poses(site.rooms['A1'].door)
    assert abs(wrap(a.yaw - b.yaw)) > math.radians(120)


def test_작은_방을_먼저_찾는다(site):
    assert site.room_at(1., 9.).name == 'A1' and site.room_at(4., 6.).name == 'A' and site.room_at(6., 1.) is None


@pytest.mark.parametrize('change, message', [
    (lambda d: d['rooms']['A1'].pop('parent'), 'parent'),
    (lambda d: d['rooms']['A'].update(door=[2.6, 2.4, -90]), '바깥'),
    (lambda d: d['rooms']['A'].update(door=[20., 2.4, 90]), '가장자리'),
    (lambda d: d['rooms']['A'].update(kind='medium'), 'kind')])
def test_잘못된_맵은_막는다(change, message):
    d = raw()
    change(d)
    with pytest.raises(ValueError, match=message):
        parse_site(d)


def test_좁은_문은_경고():
    d = raw()
    d['rooms']['A1']['door_width'] = .6
    assert any('A1' in w for w in parse_site(d).warnings) and not parse_site(raw()).warnings


def test_문_앞으로_갈_때_서로_엇갈리지_않는_자리를_고른다():
    """한 대가 다른 한 대의 앞을 가로지르면 비켜 주느라 선다. 조금 더 멀어도 엇갈리지 않는 쪽을 고른다."""
    from swat_tactics.core.entry import assign_sides, stack_pose
    from swat_tactics.core.geometry import Pose
    door, fixed = Pose(1.45, 3.09, math.pi), (Pose(1.80, 2.45, 0.), Pose(2.58, 2.82, 0.))
    side = assign_sides(door, {'r1': Pose(2.0, 1.65, 0.), 'r2': Pose(2.61, .96, 0.)}, fixed=fixed)
    assert stack_pose(door, side['r1'], fixed=fixed) == fixed[0]
