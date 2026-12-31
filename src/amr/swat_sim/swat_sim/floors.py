"""시험용 가상 층. 벽과 가구를 직사각형으로 두고 2.5 cm 격자로 만든다."""
import math

import numpy as np


class Floor:
    def __init__(self, w, h, walls, boxes, start, rot=0., rooms=()):
        self.w, self.h, self.start, self.rot, self.rooms = w, h, start, rot, rooms
        self.res = .025
        self.solid = np.zeros((int(h / self.res), int(w / self.res)), bool)
        for x0, y0, x1, y1 in list(walls) + list(boxes):
            self.solid[max(0, int(y0 / self.res)):int(math.ceil(y1 / self.res)), max(0, int(x0 / self.res)):int(math.ceil(x1 / self.res))] = True

    def hit(self, x, y):
        r, c = (np.asarray(y) / self.res).astype(int), (np.asarray(x) / self.res).astype(int)
        ok = (r >= 0) & (c >= 0) & (r < self.solid.shape[0]) & (c < self.solid.shape[1])
        return np.where(ok, self.solid[np.clip(r, 0, self.solid.shape[0] - 1), np.clip(c, 0, self.solid.shape[1] - 1)], True)

    def scan(self, x, y, angles, rng):
        """각 방향으로 벽까지의 거리. 안 닿으면 inf."""
        d = np.arange(.05, rng, .02)
        h = self.hit(x + np.cos(angles)[:, None] * d, y + np.sin(angles)[:, None] * d)
        i = h.argmax(1)
        return np.where(h.any(1), d[i], np.inf)

    def clearance(self, x, y, r):
        """반지름 r 인 로봇이 부딪히지 않으면 True."""
        a = np.linspace(0, 2 * math.pi, 24)
        return not self.hit(x + r * np.cos(a), y + r * np.sin(a)).any()


def _hwall(y, x0, x1, doors, w=.9, t=.1):
    out, x = [], x0
    for d in sorted(doors):
        out.append((x, y - t / 2, d - w / 2, y + t / 2))
        x = d + w / 2
    return out + [(x, y - t / 2, x1, y + t / 2)]


def _vwall(x, y0, y1, doors, w=.9, t=.1):
    return [(b, a, d, c) for a, b, c, d in _hwall(x, y0, y1, doors, w, t)]


def office():
    """기준 층: 13 x 10 m, 가운데 복도, 방 5개(하나는 방 안의 방)."""
    walls = [(0, 0, 13.1, .1), (0, 10.05, 13.1, 10.2), (0, 0, .1, 10.2), (13, 0, 13.1, 10.2)]
    walls += _hwall(4.2, 0, 13, [3.2, 6.2, 11.4]) + _hwall(6., 0, 11.3, [1.5, 7.6]) + _vwall(11.3, 6, 10.1, [8.9])
    walls += _vwall(4.3, 0, 4.2, []) + _vwall(8.7, 0, 4.2, []) + _vwall(5., 6, 10.1, []) + _vwall(8.6, 8, 10.1, [])
    boxes = [(.3, .3, 1.1, 2), (2.6, .2, 4.1, .8), (4.5, .2, 6.1, .9), (7.6, 1.6, 8.5, 2.8), (10.2, 1.4, 11.6, 2.1), (12.4, .3, 13, 1.6), (.3, 8.8, 2, 9.9), (3.6, 7, 4.8, 7.7), (5.2, 8.6, 6, 9.9), (9.4, 6.8, 10.5, 7.4)]
    return Floor(13.1, 10.2, walls, boxes, (.8, 5.1, 0.))


def random_floor(seed):
    """복도 양쪽에 방이 늘어선 층. 방 너비, 문 자리, 문 폭, 가구가 매번 다르다."""
    g = np.random.default_rng(seed)
    hw, dw = g.uniform(1.4, 2.), g.uniform(.8, 1.)
    down, up = g.uniform(3.2, 4.5), g.uniform(3.2, 4.5)
    W, H = g.uniform(10, 14), down + hw + up
    walls = [(0, 0, W, .1), (0, H - .1, W, H), (0, 0, .1, H), (W - .1, 0, W, H)]
    boxes = []
    for y, lo, hi in ((down, .1, down), (down + hw, down + hw, H - .1)):
        xs, n = [0.], int(g.integers(2, 4))
        cuts = np.sort(np.linspace(0, W, n + 1)[1:-1] + g.uniform(-.6, .6, n - 1))
        xs = [0., *cuts, W]
        doors = []
        for a, b in zip(xs[:-1], xs[1:]):
            d = g.uniform(a + .9, b - .9)
            doors.append(d)
            for _ in range(int(g.integers(1, 4))):
                bw, bh = g.uniform(.5, 1.4), g.uniform(.4, .9)
                bx, by = g.uniform(a + .1, b - .1 - bw), g.uniform(lo + .1, hi - .1 - bh)
                if abs(by + bh / 2 - y) < bh / 2 + 1.1 and bx - .7 < d < bx + bw + .7:
                    continue                            # 문 앞은 비워 둔다
                boxes.append((bx, by, bx + bw, by + bh))
        walls += _hwall(y, 0, W, doors, dw)
        for c in cuts:
            walls += _vwall(c, lo, hi, [])
    return Floor(W, H, walls, boxes, (.7, down + hw / 2, 0.))


def make(name):
    return office() if name == 'office' else random_floor(int(name.replace('random', '')))
