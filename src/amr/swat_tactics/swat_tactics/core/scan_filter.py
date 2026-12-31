"""라이다에서 짝 로봇이 찍힌 점을 지운다.

왜 필요한가: 두 대가 복도를 같은 방향으로 달리면 짝은 라이다에 '늘 같은 거리에 있는 벽'처럼 보인다.
SLAM 은 그것을 보고 자기가 덜 움직였다고 착각해 위치가 밀린다. 그래서 SLAM 에는 짝을 지운 라이다를 준다.
Nav2 에는 원래 라이다를 그대로 주어 짝을 피해 가게 한다.
"""
import math

import numpy as np

PARTNER_RADIUS = 0.40       # 짝 반지름 0.17 m + 위치 오차와 늦은 정보의 여유 m


def remove_partner(ranges, angle_min, angle_step, laser, partner, radius=PARTNER_RADIUS):
    """laser(라이다 자세)에서 잰 ranges 중 partner 둘레 radius 안에 찍힌 값을 NaN(측정 없음)으로 바꾼다."""
    r = np.asarray(ranges, np.float32).copy()
    a = laser.yaw + angle_min + np.arange(len(r)) * angle_step
    finite = np.isfinite(r)
    x, y = laser.x + np.where(finite, r, 0.) * np.cos(a), laser.y + np.where(finite, r, 0.) * np.sin(a)
    r[finite & (np.hypot(x - partner.x, y - partner.y) < radius)] = math.nan
    return r
