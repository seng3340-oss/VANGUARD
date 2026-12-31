"""두 로봇이 함께 쓰는 고정 크기 격자 지도. 모든 노드가 같은 크기와 원점을 써서 그대로 겹칠 수 있다."""
from dataclasses import dataclass

import numpy as np

UNKNOWN, FREE, WALL = 0, 1, 2
NEW_OBJECT = 80             # /swat/map 에서 기존 맵에 없던 물체를 나타내는 값. 원래 벽(100)과 구별한다


@dataclass(frozen=True)
class GridSpec:
    res: float          # 한 칸의 크기 m
    x0: float           # 0번 칸 모서리의 좌표
    y0: float
    width: int
    height: int

    @staticmethod
    def for_site(size, res=0.05, margin=0.5):
        """현장 전체에 여유를 둔 격자."""
        n = lambda length: int(round((length + 2 * margin) / res))
        return GridSpec(res, -margin, -margin, n(size[0]), n(size[1]))

    @property
    def shape(self):
        return self.height, self.width

    def centers(self):
        """모든 칸의 가운데 좌표 (X, Y)."""
        x = self.x0 + (np.arange(self.width) + .5) * self.res
        y = self.y0 + (np.arange(self.height) + .5) * self.res
        return np.meshgrid(x, y)

    def cells(self, x, y):
        """좌표 -> (행, 열, 격자 안인지). 배열도 받는다."""
        r = np.floor((np.asarray(y) - self.y0) / self.res).astype(int)
        c = np.floor((np.asarray(x) - self.x0) / self.res).astype(int)
        ok = (r >= 0) & (c >= 0) & (r < self.height) & (c < self.width)
        return np.clip(r, 0, self.height - 1), np.clip(c, 0, self.width - 1), ok


def from_occupancy(data, height, width):
    """nav_msgs/OccupancyGrid 의 0~100, -1 값을 UNKNOWN, FREE, WALL 로 바꾼다."""
    a = np.asarray(data, np.int8).reshape(height, width)
    return np.where(a >= 60, WALL, np.where((a >= 0) & (a <= 30), FREE, UNKNOWN)).astype(np.int8)


def to_occupancy(cells):
    return np.where(cells == WALL, 100, np.where(cells == FREE, 0, -1)).astype(np.int8)
