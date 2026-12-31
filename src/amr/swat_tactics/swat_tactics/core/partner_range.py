"""내 라이다에 찍힌 짝을 찾아 짝의 위치를 직접 잰다.

왜 필요한가: 두 로봇은 각자 AMCL 로 자기 위치를 짐작한다. 둘이 5 cm 씩 틀리면 둘 사이 거리는 10 cm 까지 틀린다.
내 라이다로 재면 내 위치 오차와 짝의 위치 오차가 모두 빠지고, 둘 사이의 실제 거리가 남는다.
라이다 높이(약 19 cm)에서 터틀봇4 는 둥근 몸통이 아니라 기둥 네 개와 라이다 상자로 보인다. 그 모양을 짝의 방향만큼 돌려 맞춰 본다.
"""
import numpy as np

from .geometry import Pose

# base_link 기준 m (turtlebot4_description 의 standard/turtlebot4.urdf.xacro)
POSTS = np.array([(.031, .114), (.031, -.114), (-.076, .091), (-.076, -.091)])
BOX = np.array([(-.04 + a, b) for a in (-.05, 0., .05) for b in (-.035, 0., .035) if a or b])
SHAPE = np.vstack([POSTS, BOX])
NEAR = 0.34                 # 짝이 있다고 들은 자리에서 이 안에 찍힌 점만 본다 m
MAX_SHIFT = 0.20            # 이보다 크게 어긋났다고 나오면 다른 물체로 보고 쓰지 않는다 m
MIN_POINTS = 4
FIT = 0.025                 # 맞춘 뒤 점마다 남는 오차의 평균이 이보다 크면 짝이 아니다 m
_G = np.arange(-MAX_SHIFT, MAX_SHIFT + .001, .04)
GRID = np.array([(a, b) for a in _G for b in _G])


def locate(ranges, angle_min, angle_step, laser, partner, clear=None):
    """laser(라이다 자세)에서 본 짝의 실제 위치. 못 찾으면 None. 모두 site 좌표.

    clear(x, y): 맵의 벽이나 다른 물체에서 떨어진 점이면 True. 벽에 찍힌 점을 짝으로 세지 않는다.
    """
    r = np.asarray(ranges, float)
    a = laser.yaw + angle_min + np.arange(len(r)) * angle_step
    ok = np.isfinite(r) & (r > .1)
    x, y = laser.x + r[ok] * np.cos(a[ok]), laser.y + r[ok] * np.sin(a[ok])
    ok = np.hypot(x - partner.x, y - partner.y) < NEAR
    x, y = x[ok], y[ok]
    if clear is not None and len(x):
        ok = clear(x, y)
        x, y = x[ok], y[ok]
    if len(x) < MIN_POINTS:
        return None
    c, s = np.cos(partner.yaw), np.sin(partner.yaw)
    shape = np.c_[partner.x + c * SHAPE[:, 0] - s * SHAPE[:, 1], partner.y + s * SHAPE[:, 0] + c * SHAPE[:, 1]]
    points = np.c_[x, y]
    away = lambda shift: np.linalg.norm(points[None, :, None] - shape[None, None] - np.atleast_2d(shift)[:, None, None], axis=3)
    score = np.minimum(away(GRID).min(2), .06).mean(1) + .03 * np.hypot(*GRID.T)       # 비슷하면 들은 자리에 가까운 쪽
    shift = GRID[score.argmin()].copy()
    for _ in range(8):                                  # 가장 가까운 기둥에 맞춰 조금씩 옮긴다
        d = away(shift)[0]
        near = d.min(1) < .06
        if near.sum() < MIN_POINTS:
            return None
        shift += (points[near] - shape[d.argmin(1)[near]] - shift).mean(0)
    if np.minimum(away(shift)[0].min(1), .06).mean() > FIT or np.hypot(*shift) > MAX_SHIFT:
        return None
    return Pose(float(partner.x + shift[0]), float(partner.y + shift[1]), partner.yaw)
