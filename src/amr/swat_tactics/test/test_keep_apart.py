"""두 로봇 간격 규칙 시험. ROS 없이 경로 둘을 주고 실제로 움직여 보며 간격을 잰다."""
import math

import numpy as np
import pytest

from swat_tactics.core.geometry import Pose
from swat_tactics.core.keep_apart import must_wait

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
