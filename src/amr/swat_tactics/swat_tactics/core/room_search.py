"""방 안에서 다음에 어디로 가서 어느 쪽을 볼지 고른다 (Next-Best-View).

아직 카메라로 못 본 바닥이 한 화면에 많이 들어오고, 빨리 갈 수 있는 자리를 고른다.
기둥 뒤처럼 가려진 곳은 그 뒤가 보이는 자리의 점수가 높아져서, 로봇이 기둥을 돌아가게 된다.
"""
import math

import numpy as np
from scipy import ndimage as ndi
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra

from .entry import PASS_GAP
from .geometry import Pose, wrap
from .grid import FREE, UNKNOWN, WALL
from .site import Tuning

RAYS = 120
ANGLES = np.linspace(-math.pi, math.pi, RAYS, endpoint=False)

CAMERA_RANGE = 3.0          # 카메라가 대상을 알아보는 가장 먼 거리 m. '확인했다'고 치는 거리는 tuning.look_range
WALL_ROOM, NEAR_WALL = .06, .6      # 최소 여유보다 6 cm 더 떨어진 자리부터 제값, 바짝 붙으면 0.6배
BACK_BONUS = 0.4            # 짝과 반대쪽을 보는 자리에 주는 가산점(최대 40%). 서로 등을 지게 한다
TARGET_SIZE = 0.35          # 대상 둘레 이만큼 안의 새 물체 칸은 대상 자신으로 본다 m
UNKNOWN_WEIGHT = 0.7        # 지도에도 아직 없는 칸은 벽일 수도 있어 조금 낮게 센다
SAME_SPOT, SAME_YAW = 0.20, math.radians(25)    # 이미 본 자세와 이만큼 가까우면 같은 자세로 본다
SPEED, TURN_RATE = 0.26, 1.0
IDLE_MIN = 0.04             # 서 있을 때 화면에 이만큼은 확인 안 된 바닥이 있어야 한다 m2
IDLE_STAY = 0.35            # 지금 화면에 가장 좋은 방향의 이 비율만큼 있으면 굳이 돌지 않는다


class RoomSearch:
    def __init__(self, spec, hfov=math.radians(66), tuning=Tuning()):
        self.spec, self.hfov, self.tuning = spec, hfov, tuning      # tuning: 짝, 대상과 두는 거리(현장 yaml)
        self.X, self.Y = spec.centers()
        self.cells = np.zeros(spec.shape, np.int8)
        self.added = np.zeros(spec.shape, bool)
        self.dist = np.zeros(spec.shape)
        self.seen = np.zeros(spec.shape, bool)          # 두 로봇의 카메라가 본 칸
        self.tries = np.zeros(spec.shape, np.int8)      # 가서 봤는데도 안 보인 횟수
        self.visited = []                               # 가서 본 자세. 같은 자리에서 같은 쪽을 또 보지 않는다
        self.random = np.random.default_rng(0)

    # ------------------------------------------------------------ 입력
    def set_map(self, cells, added=None):
        """added: 벽 가운데 기존 맵에 없던 물체의 칸. 모르면(SLAM 방식) 모든 벽을 그렇게 다룬다."""
        self.cells, self.added = cells, cells == WALL if added is None else added
        self.dist = ndi.distance_transform_edt(cells != WALL) * self.spec.res

    def off_wall(self, x, y, gap=.10):
        """맵의 벽이나 새 물체에서 gap 넘게 떨어진 점인지."""
        r, c, ok = self.spec.cells(x, y)
        return ok & (self.dist[r, c] > gap)

    def look(self, pose):
        """카메라가 pose 에서 본 바닥을 기록한다. 벽 뒤와 아직 모르는 칸은 기록하지 않는다."""
        self.seen |= self.visible(pose, self.hfov, reach=self.tuning.look_range) & (self.cells == FREE)

    # ------------------------------------------------------------ 보이는 범위
    def visible(self, pose, fov=2 * math.pi, skip=0., reach=CAMERA_RANGE):
        """pose 에서 fov 안에 벽에 막히지 않고 보이는 칸. skip 보다 가까운 새 물체는 무시한다(대상 자신이 지도에 찍힌 경우)."""
        res = self.spec.res
        n = max(24, int(fov * reach / res * 1.3))
        a = pose.yaw + np.linspace(-.5, .5, n)[:, None] * fov
        d = np.arange(.05, reach, res * .6)
        r, c, ok = self.spec.cells(pose.x + np.cos(a) * d, pose.y + np.sin(a) * d)
        clear = ~np.logical_or.accumulate(((self.cells[r, c] == WALL) & ((d > skip) | ~self.added[r, c])) | ~ok, axis=1)
        out = np.zeros(self.spec.shape, bool)
        out[r[clear], c[clear]] = True
        return out

    def _gain(self, x, y, weight, reach=None, step=.08, only=None):
        """자리마다 카메라 한 화면에 담기는 못 본 넓이의 최댓값과 그때의 방향."""
        d = np.arange(.1, reach or self.tuning.look_range * .92, step)
        r, c, ok = self.spec.cells(x[:, None, None] + np.cos(ANGLES)[:, None] * d, y[:, None, None] + np.sin(ANGLES)[:, None] * d)
        clear = ~np.logical_or.accumulate((self.cells[r, c] == WALL) | ~ok, axis=2)
        ray = (weight[r, c] * clear * (d * step * 2 * math.pi / RAYS)).sum(2)       # 방향 120개 각각의 넓이
        n = max(3, int(RAYS * self.hfov * .92 / (2 * math.pi)) | 1)                 # 화면 하나에 들어오는 방향 수
        total = np.concatenate([ray[:, -(n // 2):], ray, ray[:, :n // 2]], 1).cumsum(1)
        total = np.concatenate([np.zeros((len(ray), 1)), total], 1)
        window = total[:, n:] - total[:, :-n]
        if only is not None:                            # 방향 only[0] 에서 only[1] 안쪽만 고른다
            window = np.where(abs(wrap(ANGLES - only[0])) <= only[1], window, 0.)
        best = window.argmax(1)
        return window[np.arange(len(ray)), best], ANGLES[best]

    # ------------------------------------------------------------ 이동 거리
    def travel(self, pose, partner=None):
        """pose 에서 각 칸까지 가는 거리. 못 가는 칸은 무한대. 10 cm 격자에서 최단 경로를 구한다.

        partner 가 있으면 그 옆 PASS_GAP 안은 못 지나가는 곳으로 친다. 좁은 곳에서 짝을 비집고 지나가지 않게 한다.
        """
        k = max(1, round(.1 / self.spec.res))
        ok = self._away((self.cells == FREE) & (self.dist > self.tuning.clearance - .04), partner, PASS_GAP)[::k, ::k]
        h, w = ok.shape
        idx = np.arange(h * w).reshape(h, w)
        rows, cols, cost = [], [], []
        for a, b in ((0, 1), (1, 0), (1, 1), (1, -1)):  # 오른쪽, 위, 두 대각선 이웃을 잇는다
            p = (slice(0, h - a), slice(max(0, -b), w - max(0, b)))
            q = (slice(a, h), slice(max(0, b), w + min(0, b)))
            m = ok[p] & ok[q]
            rows += [idx[p][m], idx[q][m]]
            cols += [idx[q][m], idx[p][m]]
            cost += [np.full(2 * int(m.sum()), math.hypot(a, b) * k * self.spec.res)]
        r, c, _ = self.spec.cells(pose.x, pose.y)
        free = np.argwhere(ok)
        out = np.full(self.spec.shape, np.inf)
        if not len(free):
            return out
        near = free[np.hypot(free[:, 0] - r / k, free[:, 1] - c / k).argmin()]      # 벽 가까이 서 있으면 가장 가까운 빈 칸에서 출발
        graph = csr_matrix((np.concatenate(cost), (np.concatenate(rows), np.concatenate(cols))), shape=(h * w, h * w))
        d = dijkstra(graph, indices=idx[tuple(near)]).reshape(h, w)
        full = np.kron(d, np.ones((k, k)))[:out.shape[0], :out.shape[1]]
        out[:full.shape[0], :full.shape[1]] = full
        out[(self.cells != FREE) | (self.dist < self.tuning.clearance)] = np.inf
        return out

    # ------------------------------------------------------------ 고르기
    def region(self, room, children=()):
        """방의 바닥. 안쪽 작은 방은 따로 확인하므로 뺀다."""
        inside = lambda b, m: (self.X > b[0] + m) & (self.X < b[2] - m) & (self.Y > b[1] + m) & (self.Y < b[3] - m)
        out = inside(room.bounds, .08)
        for child in children:
            out &= ~inside(child.bounds, -.12)
        return out

    def remaining(self, region):
        """아직 봐야 하는 칸. 벽에 붙은 칸과 지도의 점 하나짜리 구멍은 뺀다."""
        given_up = (self.tries >= 2) | ((self.tries >= 1) & (self.cells == UNKNOWN))
        left = region & ~self.seen & ~given_up & (self.cells != WALL) & (self.dist > .10)
        return ndi.binary_opening(left, np.ones((2, 2)))

    def coverage(self, region):
        floor = region & (self.cells == FREE)
        return float((floor & self.seen).sum() / max(1, floor.sum()))

    def _away(self, ok, partner, gap=None):
        """짝에게서 떨어진 자리만 남긴다. partner 는 짝의 자세 하나, 또는 (지금 자세, 가려는 자리) 목록."""
        for p in () if partner is None else partner if isinstance(partner, (list, tuple)) else (partner,):
            ok = ok & (np.hypot(self.X - p.x, self.Y - p.y) > (gap or self.tuning.partner_distance))
        return ok

    def next_view(self, region, pose, partner=None, keep_out=(), partner_view=None, route=()):
        """다음에 갈 자리와 방향. 더 볼 곳이 없으면 None.

        partner_view 는 짝이 가서 볼 자세. 짝이 볼 곳은 빼고, 짝과 반대쪽을 보는 자리를 더 좋게 친다.
        route 는 짝이 지나갈 길의 점들. 그 옆에는 서지 않는다.
        """
        left = self.remaining(region)
        if partner_view is not None:
            left &= ~self.visible(partner_view, self.hfov, reach=self.tuning.look_range)
        weight = left * np.where(self.cells == UNKNOWN, UNKNOWN_WEIGHT, 1.)
        if weight.sum() * self.spec.res ** 2 < self.tuning.min_gain * .5:
            return None
        travel = self.travel(pose, partner)              # 짝 너머에만 볼 곳이 남았으면 None: 짝 차례에 짝이 본다
        ok = np.isfinite(travel) & ndi.binary_dilation(region, iterations=2)
        ok = self._away(self._away(ok, partner), route, PASS_GAP)
        for x, y in keep_out:
            ok &= np.hypot(self.X - x, self.Y - y) > self.tuning.keep_out
        spots = np.argwhere(ok)
        if not len(spots):
            return None
        # 절반은 방 전체에서, 절반은 못 본 곳 둘레에서 뽑아 작은 구석도 놓치지 않는다
        near = spots[(ndi.distance_transform_edt(~left) * self.spec.res)[spots[:, 0], spots[:, 1]] < 1.3]
        pick = lambda a, n: a[self.random.permutation(len(a))[:n]]
        spots = np.concatenate([pick(spots, 110), pick(near, 110)])
        x, y = self.X[spots[:, 0], spots[:, 1]], self.Y[spots[:, 0], spots[:, 1]]
        gain, yaw = self._gain(x, y, weight)
        heading = np.arctan2(y - pose.y, x - pose.x)
        seconds = travel[spots[:, 0], spots[:, 1]] / SPEED + (abs(wrap(heading - pose.yaw)) + abs(wrap(yaw - heading))) / TURN_RATE
        if partner_view is not None:
            gain = np.where(gain > self.tuning.min_gain, gain * (1 + BACK_BONUS * (1 - np.cos(yaw - partner_view.yaw)) / 2), 0.)
        again = np.zeros(len(x), bool)
        for v in self.visited:
            again |= (np.hypot(x - v.x, y - v.y) < SAME_SPOT) & (abs(wrap(yaw - v.yaw)) < SAME_YAW)
        score = np.where((gain > self.tuning.min_gain) & ~again, gain * np.exp(-seconds / 9.), -1.)         # 넓게 보이되 오래 걸리면 깎는다
        room_left = np.clip((self.dist[spots[:, 0], spots[:, 1]] - self.tuning.clearance) / WALL_ROOM, 0., 1.)
        score = np.where(score > 0, score * (NEAR_WALL + (1 - NEAR_WALL) * room_left), score)               # 벽에 바짝 붙은 자리는 떠날 때 Nav2 가 막힌다
        i = int(score.argmax())
        return Pose(float(x[i]), float(y[i]), float(yaw[i])) if score[i] > 0 else None

    def idle_yaw(self, region, pose, partner_view=None, keep=None, stay=IDLE_STAY):
        """서 있는 동안 볼 방향. 지금 화면에 확인 안 된 바닥이 있으면 지금 방향, region 을 다 확인했으면 None.

        1) 여기서 바로 확인할 수 있는 바닥이 가장 넓은 쪽, 2) 멀리라도 보이는 쪽,
        3) 안 보이면 그곳으로 이어지는 통로 쪽. keep 이 있으면 그 점(테러범)을 화면에 둔 채로 고른다.
        """
        left = self.remaining(region)
        if left.sum() * self.spec.res ** 2 < IDLE_MIN:
            return None
        mine = left & ~self.visible(partner_view, self.hfov, reach=self.tuning.look_range) if partner_view is not None else left      # 짝이 보고 있는 곳은 뺀다
        near = math.atan2(keep[1] - pose.y, keep[0] - pose.x) if keep else None
        limit = self.hfov * .5 - math.radians(8)
        only = (near, limit) if keep else None
        holds = keep is None or abs(wrap(near - pose.yaw)) <= limit + .1        # 지금 화면에 keep 이 있는지
        if mine.sum() * self.spec.res ** 2 < IDLE_MIN:
            mine = left                                  # 남은 곳을 짝이 다 보고 있어도, 이미 본 곳보다는 그곳을 함께 본다
        for reach in (self.tuning.look_range * .92, CAMERA_RANGE):
            gain, yaw = self._gain(np.array([pose.x]), np.array([pose.y]), mine * 1., reach, .03, only)      # 촘촘히 재서 얇은 칸막이를 건너뛰지 않게
            best, turn = float(gain[0]), float(yaw[0])
            if best < IDLE_MIN:
                continue
            now = (self.visible(pose, self.hfov, reach=reach) & mine).sum() * self.spec.res ** 2
            return pose.yaw if holds and now >= max(IDLE_MIN, stay * best) else wrap(turn)
        if keep:                                        # 사람을 화면에 둔 채로는 미확인 바닥이 안 보인다
            return pose.yaw if holds else wrap(near)
        turn = self._way_in(left, pose)
        if turn is None:
            return None
        return pose.yaw if abs(wrap(turn - pose.yaw)) < self.hfov * .3 else wrap(turn)

    def _way_in(self, left, pose):
        """여기서 안 보이는 미확인 바닥으로 이어지는 통로의 방향. 보이는 바닥 가운데 그곳까지 걸어서 가장 가까운 점."""
        spots = np.argwhere(left)
        if not len(spots):
            return None
        d = np.hypot(self.X[left] - pose.x, self.Y[left] - pose.y)
        r, c = spots[d.argmin()]
        far = self.travel(Pose(float(self.X[r, c]), float(self.Y[r, c])))
        far = np.where(self.visible(pose) & (np.hypot(self.X - pose.x, self.Y - pose.y) > .3), far, np.inf)
        if not np.isfinite(far).any():
            return None
        r, c = np.unravel_index(far.argmin(), far.shape)
        return math.atan2(self.Y[r, c] - pose.y, self.X[r, c] - pose.x)

    def arrived(self, pose):
        """고른 자리에서 다 본 뒤에도 남은 칸을 센다. 두 번이면 포기해서 같은 자리를 맴돌지 않게 한다.

        지도에 아직 없던 칸은 한 번이면 포기하지만, 나중에 빈 바닥으로 드러나면 다시 확인한다.
        """
        self.visited.append(pose)
        self.tries += (self.visible(pose, self.hfov, reach=self.tuning.look_range) & ~self.seen & (self.tries < 9)).astype(np.int8)

    def observe_view(self, target, prefer, pose, partner=None, doors=(), route=()):
        """짝을 비집고 지나가지 않아도 되는 자리를 먼저 찾고, 없으면 짝 옆을 지나는 자리도 쓴다."""
        return self._observe(target, prefer, pose, partner, doors, partner, route) or self._observe(target, prefer, pose, partner, doors, None)

    def _observe(self, target, prefer, pose, partner, doors, blocked, route=()):
        """대상을 prefer 방향(대상에서 로봇 쪽 각도)에 가깝게, 거리를 두고 보는 자리. 짝이 지나갈 문 앞은 비워 둔다."""
        x, y = target
        d = np.hypot(self.X - x, self.Y - y)
        travel = self.travel(pose, blocked)
        ok = np.isfinite(travel) & (d > self.tuning.keep_out) & (d < self.tuning.observe_far) & self.visible(Pose(x, y), skip=TARGET_SIZE)
        ok = self._away(self._away(ok, partner), route, PASS_GAP)
        for clear in self.tuning.observe_door if doors else ():       # 짝이 들어와 비켜 지나갈 자리를 남긴다
            away = ok & np.logical_and.reduce([np.hypot(self.X - d.x, self.Y - d.y) > clear for d in doors])
            if away.any():                              # 문 앞밖에 볼 자리가 없으면 거기라도 쓴다
                ok = away
                break
        if not ok.any():
            return None
        off = abs(wrap(np.arctan2(self.Y - y, self.X - x) - prefer))
        cost = np.where(ok, 3. * off + travel, np.inf)
        r, c = np.unravel_index(cost.argmin(), cost.shape)
        px, py = float(self.X[r, c]), float(self.Y[r, c])
        return Pose(px, py, math.atan2(y - py, x - px))

    def straight(self, pose, goal, gap=.23):
        """pose 에서 goal 까지 곧은 길(5 cm 간격 점). 벽이나 물체에서 gap 안으로 지나가면 None. 서 있던 자리 30 cm 안은 따지지 않는다."""
        n = max(2, int(math.hypot(goal.x - pose.x, goal.y - pose.y) / .05) + 1)
        x, y = np.linspace(pose.x, goal.x, n), np.linspace(pose.y, goal.y, n)
        r, c, ok = self.spec.cells(x, y)
        clear = (self.dist[r, c] > gap) | (np.hypot(x - pose.x, y - pose.y) < .3)
        return list(zip(x.tolist(), y.tolist())) if (ok & (self.cells[r, c] != WALL) & clear).all() else None

    def step_aside(self, pose, partner, route):
        """짝이 지나갈 길(route)에서 비켜설 가장 가까운 자리. 없으면 None. 보던 방향은 그대로 둔다."""
        travel = self.travel(pose, [partner])
        ok = np.isfinite(travel) & (np.hypot(self.X - pose.x, self.Y - pose.y) > .15)      # Nav2 도착 판정(8 cm)보다 멀어야 실제로 움직인다
        ok = self._away(self._away(ok, [partner]), route, PASS_GAP + .06)
        if not ok.any():
            return None
        r, c = np.unravel_index(np.where(ok, travel, np.inf).argmin(), ok.shape)
        return Pose(float(self.X[r, c]), float(self.Y[r, c]), pose.yaw)

    def free_spot(self, pose):
        """pose 가 벽이나 기둥에 너무 가까우면 0.5 m 안에서 가장 가까운 빈 자리로 옮긴다."""
        ok = (self.cells == FREE) & (self.dist > self.tuning.clearance)
        d = np.where(ok, np.hypot(self.X - pose.x, self.Y - pose.y), np.inf)
        r, c = np.unravel_index(d.argmin(), d.shape)
        if d[r, c] < self.spec.res or d[r, c] > .5:
            return pose
        return Pose(float(self.X[r, c]), float(self.Y[r, c]), pose.yaw)
