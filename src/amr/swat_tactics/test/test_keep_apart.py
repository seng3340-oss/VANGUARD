"""두 로봇 간격 규칙 시험. ROS 없이 경로 둘을 주고 실제로 움직여 보며 간격을 잰다."""
import math

import numpy as np
import pytest

from swat_tactics.core.geometry import Pose
from swat_tactics.core.keep_apart import PASS_GAP, SLOWEST, ease_off, must_wait

BODY = 0.34


def line(*points):
    return [tuple(p) for a, b in zip(points, points[1:]) for p in np.linspace(a, b, 40)]


def drive(ways, seconds=40., dt=.1, delay=3, speed=.26, slide=.06):
    """두 로봇을 경로대로 움직인다. 짝의 위치는 0.3초 늦게 알고, 멈출 때 6 cm 미끄러진다. (최소 몸 간격, 도착 여부)"""
    along = [np.r_[0., np.hypot(*np.diff(np.array(w), axis=0).T).cumsum()] for w in ways]
    at = lambda k, s: Pose(*(float(np.interp(s, along[k], np.array(ways[k])[:, i])) for i in (0, 1)))
    s, coast, log, least = [0., 0.], [slide, slide], [[0., 0.]] * (delay + 1), 9.
    for _ in range(int(seconds / dt)):
        old = log[-1 - delay]
        for k in (0, 1):
            other = at(1 - k, old[1 - k])
            their = ways[1 - k] if old[1 - k] < along[1 - k][-1] - .16 else None
            wait = must_wait(at(k, s[k]), ways[k], other, their, k == 0)
            step = min(speed * dt, coast[k]) if wait else speed * dt
            coast[k] = coast[k] - step if wait else slide
            s[k] = min(s[k] + step, along[k][-1])
        log.append(list(s))
        least = min(least, at(0, s[0]).distance(at(1, s[1])) - BODY)
    return least, [s[k] > along[k][-1] - .01 for k in (0, 1)]


@pytest.mark.parametrize('ways', [
    (line((0, 0), (3, 0)), line((1.5, -1.5), (1.5, 1.5))),                      # 직각으로 동시에
    (line((0, 0), (3, 0)), line((1.2, -1.5), (1.2, 1.5))),                      # 2호가 조금 늦음
    (line((0, 0), (3, 0)), line((1.8, -1.5), (1.8, 1.5))),
    (line((0, 0), (3, 1)), line((0, 1), (3, 0))),                               # 비스듬히 엇갈림
    (line((0, 0), (3, 0)), line((0, -.8), (1.2, 0), (1.2, 1.5)))])              # 합쳐졌다 갈라짐
def test_길이_엇갈려도_15cm를_지키고_둘_다_도착한다(ways):
    least, arrived = drive(ways)
    assert least > .15 and all(arrived)


def test_서_있는_짝에게_붙지_않는다():
    way = line((0, 0), (3, 0))
    assert must_wait(Pose(1., 0.), way, Pose(1.75, .1), None, True)
    assert not must_wait(Pose(1., 0.), way, Pose(1.75, .60), None, True)        # 옆으로 충분히 떨어져 있으면 지나간다


def test_이미_붙어_있으면_멀어지는_쪽으로는_간다():
    assert not must_wait(Pose(1., 0.), line((1, 0), (3, 0)), Pose(.6, 0.), None, False)


@pytest.mark.parametrize('dx', np.linspace(-.5, .5, 11))
def test_둘_다_양보하거나_둘_다_가지_않는다(dx):
    a, b = line((0, 0), (3, 0)), line((1.5, -1.5), (1.5, 1.5))
    p, q = Pose(.75 + dx, 0.), Pose(1.5, -.75)
    one, two = must_wait(p, a, q, b, True), must_wait(q, b, p, a, False)
    assert not (one and two) and (one or two or math.fabs(dx) > .1)


def test_양보할_쪽은_멈추기_전에_늦춘다():
    """짝이 먼저 지나갈 곳이 0.4 ~ 1.1 m 앞이면 늦추고, 순서가 앞이거나 길이 안 겹치면 그대로 간다."""
    mine, theirs = line((0, 0), (3, 0)), line((1.2, -.9), (1.2, 1.5))
    me, partner = Pose(0., 0.), Pose(1.2, -.9)
    assert not must_wait(me, mine, partner, theirs, False)
    assert SLOWEST <= ease_off(me, mine, partner, theirs, False) < .8
    assert ease_off(me, mine, Pose(1.2, -1.3), line((1.2, -1.3), (1.2, 1.5)), True) == 1.            # 닿는 거리가 비슷하고 내가 1호
    assert ease_off(me, mine, Pose(1.2, 3.), line((1.2, 3.), (3., 3.)), False) == 1.


def test_늦춰_가면_멈추지_않고_짝_뒤로_지나간다():
    mine, theirs, s, t, stops = line((0, 0), (3, 0)), line((1.4, -1.2), (1.4, 2.5)), 0., -1.2, 0
    for _ in range(120):
        me, partner = Pose(s, 0.), Pose(1.4, min(t, 2.5))
        assert me.distance(partner) > PASS_GAP - .03
        if must_wait(me, mine, partner, theirs, False):
            stops += 1
        else:
            s = min(3., s + .026 * ease_off(me, mine, partner, theirs, False))
        t += .026
    assert s > 1.8 and stops < 12
