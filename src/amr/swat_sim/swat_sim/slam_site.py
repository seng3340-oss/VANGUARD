"""SLAM 으로 딴 실제 맵(swat_tactics/config/SWAT_map.pgm)을 그대로 벽으로 쓰는 가상 시연장. 좌표는 도면 좌표."""
import math
from pathlib import Path

import numpy as np
import yaml

from . import demo_site
from .floors import Floor


def _config():
    here = Path(__file__).resolve().parents[2] / 'swat_tactics' / 'config'
    if here.exists():
        return here
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory('swat_tactics')) / 'config'


class MapFloor(Floor):
    """맵에서 빈 바닥이 아닌 칸(벽, 모르는 곳)은 모두 막힌 것으로 본다."""

    def __init__(self, boxes):
        super().__init__(*demo_site.SIZE, [], boxes, None)
        folder = _config()
        self.tx, self.ty, yaw = yaml.safe_load(open(folder / 'swat_map_site.yaml', encoding='utf-8'))['map_pose']
        self.c, self.s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
        info = yaml.safe_load(open(folder / 'SWAT_map.yaml'))
        raw = (folder / info['image']).read_bytes().split(b'\n', 3)
        w, h = map(int, raw[1].split())
        self.blocked = np.frombuffer(raw[3], np.uint8, w * h).reshape(h, w)[::-1] < 250
        self.map_res, self.map_x, self.map_y = info['resolution'], *info['origin'][:2]

    def hit(self, x, y):
        x, y = np.asarray(x), np.asarray(y)
        c = np.floor((self.tx + self.c * x - self.s * y - self.map_x) / self.map_res).astype(int)
        r = np.floor((self.ty + self.s * x + self.c * y - self.map_y) / self.map_res).astype(int)
        h, w = self.blocked.shape
        ok = (r >= 0) & (c >= 0) & (r < h) & (c < w)
        wall = np.where(ok, self.blocked[np.clip(r, 0, h - 1), np.clip(c, 0, w - 1)], True)
        inside = (x >= 0) & (y >= 0) & (x < self.w) & (y < self.h)         # 물건은 도면 격자에서 찾는다
        return wall | (inside & super().hit(np.clip(x, 0, self.w - .01), np.clip(y, 0, self.h - .01)))


def floor(after_event=False, taped=False, wall_error=0.):
    square = lambda x, y, s: (x - s / 2, y - s / 2, x + s / 2, y + s / 2)
    f = MapFloor([square(x, y, s) for _, x, y, s in demo_site.TARGETS] if after_event else [])
    f.solid_body = f
    return f


def to_map(x, y):
    """도면 좌표 -> 맵 좌표. 탐지와 선포 목표는 실제와 같이 맵 좌표로 보낸다."""
    f = MapFloor([])
    return f.tx + f.c * x - f.s * y, f.ty + f.s * x + f.c * y
