"""문 앞에서 설 자리와 들어가서 설 자리를 계산한다.

side = +1 은 들어가는 방향을 보고 문의 왼쪽, -1 은 오른쪽이다.
"""
import math

from .geometry import Pose, wrap
from .site import Tuning

DEFAULT = Tuning()
PASS_GAP = 0.49             # 두 로봇 가운데끼리 거리: 몸 지름 0.34 + 여유 0.15 m


def offset(door, forward, left):
    """문 가운데에서 안쪽으로 forward, 왼쪽으로 left 만큼 떨어진 점."""
    c, s = math.cos(door.yaw), math.sin(door.yaw)
    return door.x + c * forward - s * left, door.y + s * forward + c * left


def stack_pose(door, side, k=DEFAULT, fixed=()):
    """문밖 대기 자리. 몸을 비스듬히 두어 문틈으로 반대쪽 안을 본다. fixed 가 있으면(yaml 의 stack) 그 자리를 쓴다."""
    if fixed:
        return fixed[0 if side > 0 else 1]
    x, y = offset(door, -k.stack_back, k.stack_side * side)
    return Pose(x, y, wrap(door.yaw - side * math.radians(45)))


def cross_entry_pose(door, side, k=DEFAULT):
    """교차 진입: 문 왼쪽에 있던 로봇은 안쪽 오른쪽으로, 오른쪽에 있던 로봇은 왼쪽으로 간다.

    들어가면서 자기가 간 쪽의 구석(문 바로 옆 사각)을 본다.
    """
    x, y = offset(door, k.entry_depth, -k.entry_side * side)
    return Pose(x, y, wrap(door.yaw - side * math.radians(80)))


def crossing_gap(lead, lead_goal, follow, follow_goal):
    """두 로봇의 직선 경로가 만나는 점에서 앞뒤 간격이 얼마나 남는지. (지금 간격, 필요한 간격) m.

    지금 간격이 필요한 간격 이상이면, 둘이 같은 속도로 함께 움직여도 만나는 점에서 몸 사이 15 cm 가 남는다.
    """
    a, b = (math.atan2(g.y - p.y, g.x - p.x) for p, g in ((lead, lead_goal), (follow, follow_goal)))
    cross = math.sin(b - a)
    if abs(cross) < .1:                                 # 거의 나란한 경로는 만나지 않는다
        return 1., 0.
    dx, dy = follow.x - lead.x, follow.y - lead.y
    lead_left = (dx * math.sin(b) - dy * math.cos(b)) / cross       # 만나는 점까지 남은 거리. 지났으면 음수
    follow_left = (dx * math.sin(a) - dy * math.cos(a)) / cross
    return follow_left - lead_left, PASS_GAP / max(.3, abs(math.cos((b - a) / 2)))


def solo_entry_poses(door, k=DEFAULT, fixed=()):
    """작은 방에 혼자 들어갈 때 차례로 볼 자세: 문 안쪽 가운데에서 왼쪽 구석, 오른쪽 구석. fixed 가 있으면(yaml 의 entry) 그 순서를 쓴다."""
    if fixed:
        return list(fixed)
    x, y = offset(door, k.solo_depth, 0.)
    return [Pose(x, y, wrap(door.yaw + math.radians(75))), Pose(x, y, wrap(door.yaw - math.radians(75)))]


def assign_sides(door, poses, k=DEFAULT, fixed=()):
    """두 로봇을 문 양옆에 나눠 세운다. 먼저 온 로봇은 짝을 기다리며 서 있게 되므로, 더 멀리 가는 로봇의 거리가 짧은 쪽을 고른다.

    poses: 로봇 이름 -> 지금 자세.  돌려주는 값: 로봇 이름 -> side
    """
    a, b = poses
    def cost(sa):
        far = [poses[r].distance(stack_pose(door, s, k, fixed)) for r, s in ((a, sa), (b, -sa))]
        a_from, b_from, a_to, b_to = poses[a], poses[b], stack_pose(door, sa, k, fixed), stack_pose(door, -sa, k, fixed)
        turn = lambda p, q, r: (q.x - p.x) * (r.y - p.y) - (q.y - p.y) * (r.x - p.x)
        cross = turn(a_from, a_to, b_from) * turn(a_from, a_to, b_to) < 0 and turn(b_from, b_to, a_from) * turn(b_from, b_to, a_to) < 0
        return max(far) + .3 * sum(far) + cross                 # 가는 길이 서로 엇갈리면 비켜 주느라 서게 되므로 1 m 더 먼 것으로 친다
    side = 1 if cost(1) <= cost(-1) else -1
    return {a: side, b: -side}
