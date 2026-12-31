"""각도와 2차원 좌표 변환. ROS 없이 쓰는 작은 도구 모음."""
import math
from dataclasses import dataclass


def wrap(angle):
    """각도를 -pi ~ pi 로 맞춘다."""
    return (angle + math.pi) % (2 * math.pi) - math.pi


@dataclass(frozen=True)
class Pose:
    x: float
    y: float
    yaw: float = 0.0

    def distance(self, other):
        return math.hypot(self.x - other.x, self.y - other.y)


@dataclass(frozen=True)
class Transform:
    """한 좌표계의 점을 다른 좌표계로 옮긴다: 먼저 yaw 만큼 돌리고 (x, y)만큼 민다.

    이 패키지에서는 '로봇 i 의 SLAM 지도(map) -> 두 로봇이 함께 쓰는 좌표(site)' 를 나타낸다.
    """
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0

    def point(self, x, y):
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return self.x + c * x - s * y, self.y + s * x + c * y

    point_array = point         # numpy 배열도 같은 식으로 계산된다

    def pose(self, p):
        x, y = self.point(p.x, p.y)
        return Pose(x, y, wrap(p.yaw + self.yaw))

    def inverse(self):
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return Transform(-c * self.x - s * self.y, s * self.x - c * self.y, wrap(-self.yaw))
