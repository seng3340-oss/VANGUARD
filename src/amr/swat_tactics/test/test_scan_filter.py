"""라이다에서 짝 로봇 지우기."""
import math

import numpy as np

from swat_tactics.core.geometry import Pose
from swat_tactics.core.scan_filter import remove_partner


def test_짝이_찍힌_점만_지운다():
    r = np.full(360, 5.)
    r[175:186] = 1.9                                    # 정면 2 m 앞의 짝
    out = remove_partner(r, -math.pi, math.radians(1), Pose(1., 1., 0.), Pose(3., 1.))
    assert np.isnan(out[175:186]).all() and np.isfinite(np.delete(out, range(175, 186))).all()


def test_라이다가_돌아가_붙어_있어도_맞는_방향을_지운다():
    r = np.full(360, 5.)
    r[90] = 2.                                          # 라이다 기준 -90도 = 로봇 앞쪽(라이다가 +90도 돌아가 있음)
    out = remove_partner(r, -math.pi, math.radians(1), Pose(0., 0., math.pi / 2), Pose(2., 0.))
    assert np.isnan(out[90]) and np.isnan(out).sum() == 1


def test_짝_앞의_벽은_남기고_빈_값도_그대로():
    r = np.full(360, np.inf)
    r[180] = 1.
    out = remove_partner(r, -math.pi, math.radians(1), Pose(0., 0., 0.), Pose(2., 0.))
    assert out[180] == 1. and np.isinf(np.delete(out, 180)).all()
