"""두 로봇이 움직이는 동안 몸 사이 15 cm 를 지킨다 (SR-14).

두 대가 서로의 위치와 Nav2 경로를 알고, 길이 겹치면 한 대가 겹치는 곳 앞에서 기다린다.
같은 규칙을 두 로봇이 각자 계산해도 한쪽만 양보하도록, 겹치는 곳에 먼저 닿는 쪽이 간다. 비슷하면 1호가 간다.
멈춰 서는 시간을 줄이려고, 양보할 쪽은 겹치는 곳에 닿기 전부터 속도를 늦춰 짝이 지나간 뒤에 닿는다(ease_off).
"""
import numpy as np

from .entry import PASS_GAP

CROSS_GAP = PASS_GAP + .01  # 지나갈 두 길이 이보다 가까우면 겹치는 것으로 본다 m
STOP_AHEAD = 0.40           # 겹치는 곳을 이만큼 앞두고 선다: 신호 지연 0.2초 + 감속 거리 6 cm + 여유 m
AHEAD = 1.60                # 짝과 겹치는지 미리 보는 거리(약 6초) m
TIE = 0.10                  # 닿는 거리가 이만큼 안으로 비슷하면 1호가 먼저 간다 m
STEP = 0.05
SLOW_AHEAD = 1.10           # 겹치는 곳이 이 안에 들어오면 늦추기 시작한다 m
SLOWEST = 0.35              # 정해진 속도의 이 비율까지만 늦춘다
PASSING = 0.55              # 짝이 겹치는 곳을 다 지나가려면 더 가야 하는 거리(몸 지름 + 여유) m
CROSSING = '짝의 길과 겹침, 짝이 먼저 지나감'


def remaining(path, pose, ahead=AHEAD):
    """경로에서 아직 안 간 부분을 5 cm 간격 점으로. 첫 점은 지금 자리. (점, 지금 자리에서 잰 거리)"""
    here = np.array([[pose.x, pose.y]])
    if path is None or len(path) < 2:
        return here, np.zeros(1)
    path = np.asarray(path, float)
    line = np.vstack([here, path[np.hypot(*(path - here).T).argmin() + 1:]])
    along = np.r_[0., np.hypot(*np.diff(line, axis=0).T).cumsum()]
    s = np.arange(0., min(ahead, along[-1]) + 1e-6, STEP)
    return np.c_[np.interp(s, along, line[:, 0]), np.interp(s, along, line[:, 1])], s


def crossing(mine, s, partner, partner_path, go_first):
    """내가 양보할 겹치는 곳까지 남은 거리 (나, 짝). 겹치지 않거나 내가 먼저면 None."""
    theirs, t = remaining(partner_path, partner)
    if len(theirs) < 2:
        return None
    close = np.hypot(mine[:, None, 0] - theirs[None, :, 0], mine[:, None, 1] - theirs[None, :, 1]) < CROSS_GAP
    if not close.any():
        return None
    i, j = float(s[close.any(1).argmax()]), float(t[close.any(0).argmax()])
    return (i, j) if (not go_first if abs(i - j) < TIE else i > j) else None


def must_wait(me, my_path, partner, partner_path, go_first):
    """지금 멈춰야 하면 이유, 가도 되면 빈 글자."""
    mine, s = remaining(my_path, me)
    if len(mine) < 2:
        return ''
    gap = np.hypot(mine[:, 0] - partner.x, mine[:, 1] - partner.y)
    if gap[s <= STOP_AHEAD].min() < min(PASS_GAP, gap[0] - .02):        # 순서와 상관없이, 짝의 지금 자리에 붙게 되면 선다
        return '이대로 가면 짝과 15 cm 안으로 붙음'
    hit = crossing(mine, s, partner, partner_path, go_first)
    return CROSSING if hit and hit[0] <= STOP_AHEAD else ''


def ease_off(me, my_path, partner, partner_path, go_first):
    """멈추지 않고 짝을 먼저 보내려면 지금 속도를 몇 배로 할지 (SLOWEST ~ 1)."""
    mine, s = remaining(my_path, me)
    hit = crossing(mine, s, partner, partner_path, go_first) if len(mine) > 1 else None
    if hit is None or hit[0] > SLOW_AHEAD:
        return 1.
    return float(np.clip((hit[0] - STOP_AHEAD) / (hit[1] + PASSING), SLOWEST, 1.))
