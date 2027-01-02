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
from .map_compare import MIN_CELLS
from .site import Tuning

RAYS = 120
ANGLES = np.linspace(-math.pi, math.pi, RAYS, endpoint=False)

CAMERA_RANGE = 3.0          # 카메라가 대상을 알아보는 가장 먼 거리 m. '확인했다'고 치는 거리는 tuning.look_range
WALL_ROOM, NEAR_WALL = .10, .4      # 최소 여유보다 10 cm 더 떨어진 자리부터 제값, 바짝 붙으면 0.4배. 모서리에 붙은 자리는 드나들 때 Nav2 가 "부딪힌다"며 몇 초씩 섰다
BACK_BONUS = 0.4            # 짝과 반대쪽을 보는 자리에 주는 가산점(최대 40%). 서로 등을 지게 한다
SLICE_NEAR, SLICE_MIN, SLICE_SURE, SLICE_NEXT = 0.8, 0.04, 0.12, 5     # 각 쪼개기: 길 옆 0.8 m 안에 0.12 m2(앞에 더 넓은 미확인이 없으면 0.04) 넘는 미확인 바닥이 열리고, 다섯 걸음(50 cm) 안에 화면에 안 들어오면 먼저 본다
PIE_NEAR, PIE_NEXT, PIE_MIN = 1.1, 2, 0.10       # 기둥이나 칸막이 모서리 너머에 누가 있다고 보고: 1.1 m 안에 0.1 m2 넘게 열리는데 20 cm 안에 화면에 안 들어오면, 지나가기 전에 서서 본다
SLICE_STEP = 0.35           # 각 쪼개기: 지금 자리에서 이보다 가까운 곳에는 또 서지 않는다 m. 10~20 cm 씩 옮겨 서면 한 번에 5~7초가 들고 새로 보이는 것은 적다. 선 자리의 틈은 훑고 떠난다
SLICE_FOV = 0.7             # 가는 동안 저절로 보일 것으로 칠 화면 폭 rad. 실제 길은 계획과 조금 달라 화면 끝(66도)까지 믿으면 옆 구석을 지나친다
NEAR_FIRST, NEAR_SCALE = 2., 0.8    # 가까운 사각부터: 걸어서 가까운 미확인 바닥을 최대 3배로 치고, 0.8 m 마다 그 몫을 1/e 로 줄인다
SLICE_SIDE = math.radians(115)      # 각 쪼개기는 옆으로 열리는 쪽만. 이보다 크게 돌아봐야 하면 이미 지나친 곳이라, 앞을 등지지 않고 나중에 본다
PARTNER_SIDE = 0.10         # 나보다 짝에게 가까운 자리의 점수에 곱한다. 0.35 로는 좁은 복도에서 둘이 서로의 쪽으로 건너가다 막혀 57초 걸린 적이 있다
EDGE = 0.06                 # 벽 끝을 이만큼 두껍게 보고, 그래도 보이는 바닥만 확인한 것으로 친다 m. 모서리에 스치듯 걸린 바닥은 위치가 몇 cm 만 틀려도 실제로는 가려져 있다
TARGET_SIZE = 0.35          # 대상 둘레 이만큼 안의 새 물체 칸은 대상 자신으로 본다 m
UNKNOWN_WEIGHT = 0.7        # 지도에도 아직 없는 칸은 벽일 수도 있어 조금 낮게 센다
SAME_SPOT, SAME_YAW = 0.20, math.radians(25)    # 이미 본 자세와 이만큼 가까우면 같은 자세로 본다
SPEED, TURN_RATE = 0.26, 1.0
BACK_SPEED, BACK_FAR, BACK_OFF = 0.16, 0.8, math.radians(40)     # 후진: 속도 m/s, 이 거리까지만 m, 뒤쪽에서 이 각도 안일 때만
BACK_SAVE, BACK_GAP, BACK_THING = 1.2, 0.30, 0.50                # 도는 각이 이만큼(rad) 줄 때만, 벽에서 가운데까지 m, 대상이나 짝에서 가운데까지 m
OUT_FAR, OUT_GAIN, OUT_GAP = 0.30, 0.05, 0.40     # 벽에 붙어 막혔을 때 빠져나오기: 한 번에 가는 거리 m, 벽에서 이만큼은 더 떨어져야 간다 m, 이보다 멀어지는 것은 이득으로 치지 않는다 m
LAST_SEEN, LAST_NEAR = 1.0, 0.8     # 마지막 목격 위치의 바닥은 두 배로 친다. 0.8 m 멀어질 때마다 가산점이 1/e 로 준다
TURN_COST = 4.0             # 크게 돌아야 하는 자리일수록 점수를 깎는다. 도는 각의 합이 이만큼(rad)이면 1/e. 미확인 쪽에 등을 돌리지 않고 조금씩 각을 쪼개며 나아가게 한다
TURN_BIG = math.radians(140)        # 이보다 크게 돌 때는 양쪽 가운데 미확인 바닥이 더 많이 지나가는 쪽으로 돈다
TURN_GAIN = 0.15            # 먼 쪽으로 돌려면 미확인 바닥이 이만큼은 더 지나가야 한다 m2
TURN_FULL = math.radians(240)       # 한자리에서 같은 쪽으로 이만큼 넘게 이어 돌게 되면 반대로 돈다
CLEAR_MIN, CLEAR_LEFT = 0.03, 0.01      # 한 번에 훑기: 선 자리에서 보이는 미확인 바닥이 0.03 m2 넘게 남았으면 이어서 돌아 다 본다. 끝에 걸린 0.01 m2 는 더 돌지 않는다
ROUND = 0.4                 # 볼 자리를 고를 때, 첫 화면 밖이지만 그 자리에서 돌면 보이는 바닥을 이 비율로 쳐준다
IDLE_MIN = 0.04             # 서 있을 때 화면에 이만큼은 확인 안 된 바닥이 있어야 한다 m2
IDLE_STAY = 0.35            # 지금 화면에 가장 좋은 방향의 이 비율만큼 있으면 굳이 돌지 않는다


class RoomSearch:
    def __init__(self, spec, hfov=math.radians(66), tuning=Tuning()):
        self.spec, self.hfov, self.tuning = spec, hfov, tuning      # tuning: 짝, 대상과 두는 거리(현장 yaml)
        self.X, self.Y = spec.centers()
        self.cells = np.zeros(spec.shape, np.int8)
        self.added = np.zeros(spec.shape, bool)
        self.dist = np.zeros(spec.shape)
        self.old_dist = np.zeros(spec.shape)
        self.edge = np.zeros(spec.shape, bool)          # 벽과 그 바로 옆 칸
        self.seen = np.zeros(spec.shape, bool)          # 두 로봇의 카메라가 본 칸
        self.tries = np.zeros(spec.shape, np.int8)      # 가서 봤는데도 안 보인 횟수
        self.visited = []                               # 가서 본 자세. 같은 자리에서 같은 쪽을 또 보지 않는다
        self.random = np.random.default_rng(0)

    # ------------------------------------------------------------ 입력
    def set_map(self, cells, added=None):
        """added: 벽 가운데 기존 맵에 없던 물체의 칸. 모르면(SLAM 방식) 모든 벽을 그렇게 다룬다."""
        if added is not None and added.any():           # 새 물체가 두 칸(5~10 cm) 이하면 라이다 잡음으로 보고 뺀다(map_compare 의 물체 등록 기준과 같음). 이런 점이 좁은 길목을 막아 구석을 못 보고 끝낸 적이 있다. 진짜 물체라면 Nav2 가 라이다로 피한다
            group, n = ndi.label(added, np.ones((3, 3)))
            alone = added & (np.bincount(group.ravel(), minlength=n + 1)[group] < MIN_CELLS)
            near = ndi.binary_dilation(cells == UNKNOWN, np.ones((3, 3))) if alone.any() else alone
            added, cells = added & ~alone, np.where(alone & ~near, FREE, np.where(alone, UNKNOWN, cells))
        self.cells, self.added = cells, cells == WALL if added is None else added
        self.dist = ndi.distance_transform_edt(cells != WALL) * self.spec.res
        self.edge = self.dist < EDGE
        self.old_dist = ndi.distance_transform_edt((cells != WALL) | self.added) * self.spec.res       # 기존 맵의 벽까지만 잰 거리

    def off_wall(self, x, y, gap=.10):
        """맵의 벽이나 새 물체에서 gap 넘게 떨어진 점인지."""
        r, c, ok = self.spec.cells(x, y)
        return ok & (self.dist[r, c] > gap)

    def look(self, pose):
        """카메라가 pose 에서 본 바닥을 기록한다. 벽 뒤와 아직 모르는 칸은 기록하지 않는다."""
        view = self.floor_view(pose)
        beside = self.edge & ndi.binary_dilation(view, np.ones((3, 3)))             # 벽 바로 옆 칸은 그 앞 칸이 보이면 본 것으로 친다
        self.seen |= (view | beside) & (self.cells == FREE)

    # ------------------------------------------------------------ 보이는 범위
    def visible(self, pose, fov=2 * math.pi, skip=0., reach=CAMERA_RANGE, block=None):
        """pose 에서 fov 안에 벽에 막히지 않고 보이는 칸. skip 보다 가까운 새 물체는 무시한다(대상 자신이 지도에 찍힌 경우)."""
        res = self.spec.res
        n = max(24, int(fov * reach / res * 1.3))
        a = pose.yaw + np.linspace(-.5, .5, n)[:, None] * fov
        d = np.arange(.05, reach, res * .6)
        r, c, ok = self.spec.cells(pose.x + np.cos(a) * d, pose.y + np.sin(a) * d)
        clear = ~np.logical_or.accumulate((block[r, c] if block is not None else (self.cells[r, c] == WALL) & ((d > skip) | ~self.added[r, c])) | ~ok, axis=1)
        out = np.zeros(self.spec.shape, bool)
        out[r[clear], c[clear]] = True
        return out

    def floor_view(self, pose, reach=None, fov=None):
        """카메라 한 화면에서 확실히 보이는 바닥. 벽 끝에 스치듯 걸린 곳은 뺀다."""
        return self.visible(pose, fov or self.hfov, reach=reach or self.tuning.look_range, block=self.edge)

    def _gain(self, x, y, weight, reach=None, step=.08, only=None, around=False):
        """자리마다 카메라 한 화면에 담기는 못 본 넓이의 최댓값과 그때의 방향. around 면 그 화면 밖이지만 제자리에서 돌면 보이는 넓이도."""
        d = np.arange(.1, reach or self.tuning.look_range * .92, step)
        r, c, ok = self.spec.cells(x[:, None, None] + np.cos(ANGLES)[:, None] * d, y[:, None, None] + np.sin(ANGLES)[:, None] * d)
        clear = ~np.logical_or.accumulate(self.edge[r, c] | ~ok, axis=2)
        ray = (weight[r, c] * clear * (d * step * 2 * math.pi / RAYS)).sum(2)       # 방향 120개 각각의 넓이
        n = max(3, int(RAYS * self.hfov * .92 / (2 * math.pi)) | 1)                 # 화면 하나에 들어오는 방향 수
        total = np.concatenate([ray[:, -(n // 2):], ray, ray[:, :n // 2]], 1).cumsum(1)
        total = np.concatenate([np.zeros((len(ray), 1)), total], 1)
        window = total[:, n:] - total[:, :-n]
        if only is not None:                            # 방향 only[0] 에서 only[1] 안쪽만 고른다
            window = np.where(abs(wrap(ANGLES - only[0])) <= only[1], window, 0.)
        best = window.argmax(1)
        most = window[np.arange(len(ray)), best]
        return (most, ANGLES[best], ray.sum(1) - most) if around else (most, ANGLES[best])

    # ------------------------------------------------------------ 이동 거리
    def travel(self, pose, partner=None, squeeze=False):
        """pose 에서 각 칸까지 가는 거리. 못 가는 칸은 무한대. 10 cm 격자에서 최단 경로를 구한다.

        partner 가 있으면 그 옆 PASS_GAP 안은 못 지나가는 곳으로 친다. 좁은 곳에서 짝을 비집고 지나가지 않게 한다.
        squeeze 가 True 면 새 물체 옆의 여유는 따지지 않고 길을 찾는다. 라이다 잡음이 길목을 막은 것처럼 보일 때 쓰고, 실제로 막혔는지는 Nav2 가 가면서 판단한다.
        """
        wide = self.dist > self.tuning.clearance - .04
        if squeeze:
            wide |= (self.old_dist > self.tuning.clearance - .04) & (self.dist > EDGE)
        k = max(1, round(.1 / self.spec.res))
        ok = self._away((self.cells == FREE) & wide, partner, PASS_GAP)[::k, ::k]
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

    def next_view(self, region, pose, partner=None, keep_out=(), partner_view=None, route=(), first=None, back=False, least=None, squeeze=False, turn_around=False, own_side=False):
        """다음에 갈 자리와 방향. 더 볼 곳이 없으면 None.

        partner_view 는 짝이 가서 볼 자세. 짝이 볼 곳은 빼고, 짝과 반대쪽을 보는 자리를 더 좋게 친다.
        route 는 짝이 지나갈 길의 점들. 그 옆에는 서지 않는다.
        back 이 True 면 후진할 수 있는 로봇으로 보고 걸리는 시간을 센다.
        least 는 이보다 적게 보이는 자리는 가지 않는 넓이(기본은 min_gain).
        own_side 가 True 면 짝에게 더 가까운 자리는 고르지 않는다(짝이 아직 수색 중). 작은 틈을 보러 상대편으로 건너가다 길에서 마주 서지 않게 한다.
        turn_around 가 True 면 그 자리에서 크게 돌아 볼 수 있는 바닥도 쳐준다(작은 방. 두 대가 나란히 수색하는 큰 방에서는 둘이 같은 자리로 몰린다).
        first 는 관제가 알려 준 마지막 목격 위치. 그 둘레의 미확인 바닥을 더 급한 것으로 친다.
        """
        least = self.tuning.min_gain if least is None else least
        left = self.remaining(region)
        if partner_view is not None:
            left &= ~self.floor_view(partner_view)
        weight = left * np.where(self.cells == UNKNOWN, UNKNOWN_WEIGHT, 1.)
        if first is not None:
            weight = weight * (1 + LAST_SEEN * np.exp(-np.hypot(self.X - first[0], self.Y - first[1]) / LAST_NEAR))
        if left.sum() * self.spec.res ** 2 < least * .5:
            return None
        travel = self.travel(pose, partner, squeeze)     # 짝 너머에만 볼 곳이 남았으면 None: 짝 차례에 짝이 본다
        r, c = ndi.distance_transform_edt(~np.isfinite(travel), return_distances=False, return_indices=True)       # 미확인 칸마다 거기 가장 가까운 걸을 수 있는 자리
        ahead = abs(wrap(np.arctan2(self.Y - pose.y, self.X - pose.x) - pose.yaw)) < SLICE_SIDE       # 이미 지나친 뒤쪽 틈은 앞당기지 않는다. 그것을 보느라 앞의 미확인을 등지지 않게
        real, weight = weight, weight * (1 + NEAR_FIRST * ahead * np.exp(-travel[r, c] / NEAR_SCALE))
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
        gain, yaw, around = self._gain(x, y, weight, around=True)
        if turn_around:
            gain = gain + ROUND * around                # 한 자리에서 한 번 훑어 많이 보이는 곳이 낫다. 서는 횟수가 준다
        gain = np.where(self._gain(x, y, real)[0] > least, gain, 0.)            # 갈 만한지는 실제 넓이로 가른다
        heading = np.arctan2(y - pose.y, x - pose.x)
        turning = abs(wrap(heading - pose.yaw)) + abs(wrap(yaw - heading))
        seconds = travel[spots[:, 0], spots[:, 1]] / SPEED + turning / TURN_RATE
        if back:                                        # 뒤쪽 가까운 자리는 돌지 않고 물러나는 편이 빠를 수 있다
            rear, far = wrap(heading + math.pi - pose.yaw), travel[spots[:, 0], spots[:, 1]]
            slow = far / BACK_SPEED + (abs(rear) + abs(wrap(yaw - heading - math.pi))) / TURN_RATE
            use = (far < BACK_FAR) & (abs(rear) < BACK_OFF) & (slow < seconds)
            seconds, turning = np.where(use, slow, seconds), np.where(use, abs(rear) + abs(wrap(yaw - heading - math.pi)), turning)
        if partner_view is not None:
            gain = np.where(gain > least, gain * (1 + BACK_BONUS * (1 - np.cos(yaw - partner_view.yaw)) / 2), 0.)
        again = np.zeros(len(x), bool)
        for v in self.visited:
            again |= (np.hypot(x - v.x, y - v.y) < SAME_SPOT) & (abs(wrap(yaw - v.yaw)) < SAME_YAW)
        score = np.where((gain > least) & ~again, gain * np.exp(-seconds / 9. - turning / TURN_COST), -1.)         # 넓게 보이되 오래 걸리면 깎는다
        if isinstance(partner, (list, tuple)) and partner and partner[0] is not None:            # 짝에게 더 가까운 곳은 짝 몫. 서로 상대편으로 건너가다 길에서 마주 서지 않게 한다
            score = np.where((score > 0) & (np.hypot(x - partner[0].x, y - partner[0].y) < np.hypot(x - pose.x, y - pose.y)), score * (0. if own_side else PARTNER_SIDE), score)
        room_left = np.clip((self.dist[spots[:, 0], spots[:, 1]] - self.tuning.clearance) / WALL_ROOM, 0., 1.)
        score = np.where(score > 0, score * (NEAR_WALL + (1 - NEAR_WALL) * room_left), score)               # 벽에 바짝 붙은 자리는 떠날 때 Nav2 가 막힌다
        i = int(score.argmax())
        return Pose(float(x[i]), float(y[i]), float(yaw[i])) if score[i] > 0 else None

    def way(self, pose, goal, partner=None):
        """pose 에서 goal 까지 10 cm 간격의 가장 짧은 길. 못 가면 빈 목록."""
        k = max(1, round(.1 / self.spec.res))
        left = self.travel(goal, partner)
        r, c, _ = self.spec.cells(pose.x, pose.y)
        r, c, out = int(r), int(c), []
        reach = left[max(0, r - 3 * k):r + 3 * k + 1, max(0, c - 3 * k):c + 3 * k + 1]
        if not np.isfinite(reach).any():
            return out
        for _ in range(200):
            top, side = max(0, r - k), max(0, c - k)
            if not out and not np.isfinite(left[r, c]):             # 벽 가까이 서 있으면 가까운 빈 칸부터
                top, side = max(0, r - 3 * k), max(0, c - 3 * k)
                near = left[top:r + 3 * k + 1, side:c + 3 * k + 1]
            else:
                near = left[top:r + k + 1, side:c + k + 1]
            i, j = np.unravel_index(near.argmin(), near.shape)
            if near[i, j] >= left[r, c]:
                break
            r, c = top + int(i), side + int(j)
            out.append((float(self.X[r, c]), float(self.Y[r, c])))
        return out

    def slice_view(self, region, pose, goal, partner=None, partner_view=None, keep_out=(), strict=False):
        """각 쪼개기. goal 로 가는 길에서 미확인 사각이 옆으로 열리는데 카메라(앞쪽)에는 안 들어오는 첫 자리와 그쪽 방향.

        지나친 뒤에 돌아보지 않고, 새로 열린 만큼 먼저 확인하고 나아가게 한다. 그런 곳이 없으면 None.
        keep_out 은 대상들의 위치. 그 가까이에서는 서지 않는다(골랐다가 바로 버리기를 되풀이하지 않게).
        strict 는 큰 방의 기둥, 칸막이 모서리용: 더 멀리(1.1 m)까지 따지고, 곧 화면에 들어올 것이라며 미루지 않는다. 좁은 방은 들어가는 자리(yaml 의 entry)가 이미 나눠져 있다.
        """
        reach, wait, least, end = (PIE_NEAR, PIE_NEXT, PIE_MIN, .12) if strict else (SLICE_NEAR, SLICE_NEXT, SLICE_MIN, .25)
        side = math.pi if strict else SLICE_SIDE
        left = self.remaining(region)
        if partner_view is not None:
            left &= ~self.floor_view(partner_view)
        way = [(pose.x, pose.y)] + self.way(pose, goal, partner)
        if len(way) < 4:
            return None
        at = lambda i: way[min(i, len(way) - 1)]
        yaw = [math.atan2(at(i + 2)[1] - at(max(0, i - 1))[1], at(i + 2)[0] - at(max(0, i - 1))[0]) for i in range(len(way))]
        views = [self.floor_view(Pose(*q, a), fov=SLICE_FOV) for q, a in zip(way, yaw)]
        views.append(self.floor_view(goal))
        for i, (x, y) in enumerate(way):
            if math.hypot(goal.x - x, goal.y - y) < end:
                return None
            ahead = (left & views[i]).sum()
            left = left & ~views[i]
            open_ = left & self.visible(Pose(x, y), reach=reach) & ~np.logical_or.reduce(views[i:i + wait])
            size = open_.sum() * self.spec.res ** 2
            if size < least or (size < SLICE_SURE and ahead > open_.sum()):      # 옆이 좁은 틈이고 앞에 더 넓은 미확인이 있으면 앞을 놓치지 않는다
                continue
            if i and math.hypot(x - pose.x, y - pose.y) < SLICE_STEP:
                continue
            if any(math.dist(t, (x, y)) < self.tuning.keep_out for t in keep_out):
                continue
            _, turn = self._gain(np.array([x]), np.array([y]), open_ * 1., reach, .03)
            spot = Pose(x, y, float(turn[0]))
            if abs(wrap(spot.yaw - yaw[i])) < SLICE_FOV / 2:       # 거의 앞쪽이면 가면서 저절로 보인다
                continue
            if abs(wrap(spot.yaw - yaw[i])) > side or i == 0 and abs(wrap(spot.yaw - pose.yaw)) > side:
                continue
            if not any(math.hypot(x - v.x, y - v.y) < SAME_SPOT and abs(wrap(spot.yaw - v.yaw)) < SAME_YAW for v in self.visited):
                return spot
        return None

    def sweep_turn(self, region, pose, partner_view=None, share=None, limit=2 * math.pi):
        """한 번에 훑기. 이 자리에서 보이는데 아직 확인 안 된 바닥을 작은 틈까지 한쪽으로 이어 돌아 모두 보는 각(부호 있음). 없으면 None.

        limit 보다 크게는 돌지 않는다. 짝이 보고 있는 바닥은 뺀다.
        share 는 짝도 훑을 자리. 둘이 같은 곳을 겹쳐 훑지 않게, 거기서 보이고 짝에게 더 가까운 바닥은 짝에게 맡긴다.
        """
        left = self.remaining(region) & self.floor_view(pose, fov=2 * math.pi) & ~self.floor_view(pose)
        if share is not None:
            left &= ~self.floor_view(share, fov=2 * math.pi) | (np.hypot(self.X - share.x, self.Y - share.y) > np.hypot(self.X - pose.x, self.Y - pose.y))
        if partner_view is not None:
            left &= ~self.floor_view(partner_view)
        cell = self.spec.res ** 2
        if left.sum() * cell < CLEAR_MIN:
            return None
        side = np.mod(np.arctan2(self.Y[left] - pose.y, self.X[left] - pose.x) - pose.yaw, 2 * math.pi)
        ways = []
        for sign, a in ((1, side), (-1, 2 * math.pi - side)):
            a = np.sort(a[a < limit + self.hfov * .5 - .1])
            if len(a) * cell >= CLEAR_MIN:
                turn = max(.1, float(a[-1 - min(int(CLEAR_LEFT / cell), len(a) - 1)]) - self.hfov * .5 + .1)
                ways.append((-len(a), turn, sign * turn))                           # 더 많이 보이는 쪽, 같으면 덜 도는 쪽
        return min(ways)[2] if ways else None

    def turn_side(self, pose, turn, left, wound=0.):
        """제자리에서 turn 만큼 돌 때 어느 쪽으로 돌지. 크게 돌 때만 고르고, 답은 부호가 있는 각이다(180도를 넘을 수 있다).

        left 는 미확인 바닥, wound 는 이 자리에서 이미 이어 돈 각. 가까운 쪽이 벽만 훑고 반대쪽에 미확인이 있으면 반대로 돈다.
        """
        other = turn - math.copysign(2 * math.pi, turn)
        if abs(turn) < TURN_BIG:
            return turn
        if abs(wound + turn) > TURN_FULL or abs(wound + other) > TURN_FULL:
            return min(turn, other, key=lambda a: abs(wound + a))
        near = left & self.visible(Pose(pose.x, pose.y), reach=self.tuning.look_range)
        side = wrap(np.arctan2(self.Y[near] - pose.y, self.X[near] - pose.x) - pose.yaw)
        swept = lambda a: (np.mod(side * math.copysign(1., a), 2 * math.pi) < abs(a)).sum() * self.spec.res ** 2
        return other if swept(other) > swept(turn) + TURN_GAIN else turn

    def idle_yaw(self, region, pose, partner_view=None, keep=None, stay=IDLE_STAY, share=True):
        """서 있는 동안 볼 방향. 지금 화면에 확인 안 된 바닥이 있으면 지금 방향, region 을 다 확인했으면 None.

        1) 여기서 바로 확인할 수 있는 바닥이 가장 넓은 쪽, 2) 멀리라도 보이는 쪽,
        3) 안 보이면 그곳으로 이어지는 통로 쪽. keep 이 있으면 그 점(테러범)을 화면에 둔 채로 고른다.
        """
        left = self.remaining(region)
        if left.sum() * self.spec.res ** 2 < IDLE_MIN:
            return None
        mine = left & ~self.floor_view(partner_view) if partner_view is not None else left      # 짝이 보고 있는 곳은 뺀다
        near = math.atan2(keep[1] - pose.y, keep[0] - pose.x) if keep else None
        limit = self.hfov * .5 - math.radians(8)
        only = (near, limit) if keep else None
        holds = keep is None or abs(wrap(near - pose.yaw)) <= limit + .1        # 지금 화면에 keep 이 있는지
        if mine.sum() * self.spec.res ** 2 < IDLE_MIN:
            if not share:
                return None
            mine = left                                  # 남은 곳을 짝이 다 보고 있어도, 이미 본 곳보다는 그곳을 함께 본다
        for reach in (self.tuning.look_range * .92, CAMERA_RANGE):
            gain, yaw = self._gain(np.array([pose.x]), np.array([pose.y]), mine * 1., reach, .03, only)      # 촘촘히 재서 얇은 칸막이를 건너뛰지 않게
            best, turn = float(gain[0]), float(yaw[0])
            if best < IDLE_MIN:
                continue
            now = (self.floor_view(pose, reach) & mine).sum() * self.spec.res ** 2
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
        walk = (self.cells == FREE) & (self.dist > self.tuning.clearance - .04)
        for r, c in spots[d.argsort()[:40:4]]:          # 벽에 붙은 칸이면 그 칸에서 보이는 걸을 수 있는 자리부터 센다. 그냥 가까운 자리를 쓰면 얇은 벽 너머로 건너뛴다
            x, y = float(self.X[r, c]), float(self.Y[r, c])
            near = walk & self.visible(Pose(x, y), reach=1.)
            if near.any():
                break
        else:
            return None
        r, c = np.unravel_index(np.where(near, np.hypot(self.X - x, self.Y - y), np.inf).argmin(), near.shape)
        far = self.travel(Pose(float(self.X[r, c]), float(self.Y[r, c])))
        far = np.where(self.visible(pose) & (np.hypot(self.X - pose.x, self.Y - pose.y) > .3), far, np.inf)
        if not np.isfinite(far).any():
            return None
        r, c = np.unravel_index(far.argmin(), far.shape)
        return math.atan2(self.Y[r, c] - pose.y, self.X[r, c] - pose.x)

    def arrived(self, pose, count=True):
        """고른 자리에서 다 본 뒤에도 남은 칸을 센다. 두 번이면 포기해서 같은 자리를 맴돌지 않게 한다.

        지도에 아직 없던 칸은 한 번이면 포기하지만, 나중에 빈 바닥으로 드러나면 다시 확인한다.
        가는 길에 각을 쪼개 본 자리(count=False)는 세지 않는다.
        """
        self.visited.append(pose)
        if count:
            self.tries += (self.floor_view(pose) & ~self.seen & (self.tries < 9)).astype(np.int8)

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

    def back_way(self, pose, goal, things=()):
        """돌지 않고 뒤로 물러날 곧은 길. 후진이 이득이 없거나, 이미 확인한 빈 바닥이 아니면 None.

        카메라는 앞에만 있으므로 가까운 자리까지만, 두 로봇이 이미 본 바닥 위로만 물러난다.
        """
        d, to = math.hypot(goal.x - pose.x, goal.y - pose.y), math.atan2(goal.y - pose.y, goal.x - pose.x)
        rear, end = abs(wrap(to + math.pi - pose.yaw)), abs(wrap(goal.yaw - to - math.pi))
        if d > BACK_FAR or rear > BACK_OFF or abs(wrap(to - pose.yaw)) + abs(wrap(goal.yaw - to)) - rear - end < BACK_SAVE:
            return None
        way = self.straight(pose, goal, BACK_GAP)
        if way is None:
            return None
        x, y = np.array(way).T
        r, c, _ = self.spec.cells(x, y)
        far = np.hypot(x - pose.x, y - pose.y)
        wall = self.dist[r, c]
        if (wall < min(BACK_GAP, wall[0] - .02))[far > .05].any():        # 바로 뒤 30 cm 도 벽에 더 붙게 물러나지 않는다(straight 는 이 구간을 안 본다)
            return None
        if not ndi.binary_dilation(self.seen, iterations=3)[r, c][far > .05].all():
            return None
        near = lambda t: np.hypot(x - t[0], y - t[1])
        return way if all((near(t) > min(BACK_THING, near(t)[0] - .02))[far > .05].all() for t in things) else None

    def way_out(self, pose, goal, things=()):
        """모서리에 바짝 붙어 막혔을 때 벽에서 멀어지는 짧고 곧은 길. 앞을 보고 간다. 갈 길(goal) 쪽에 가까운 방향이 낫다. 더 멀어질 곳이 없으면 None."""
        angle = np.linspace(-math.pi, math.pi, 36, endpoint=False)[:, None]
        d = np.arange(0., OUT_FAR + .01, .05)[None]
        x, y = pose.x + d * np.cos(angle), pose.y + d * np.sin(angle)
        r, c, ok = self.spec.cells(x, y)
        wall = self.dist[r, c]
        good = (ok & (self.cells[r, c] != WALL) & (ndi.binary_dilation(self.seen, iterations=3)[r, c] | (d < .1)) & (wall >= wall[:, :1] - .02)).all(1)
        for t in things:
            near = np.hypot(x - t[0], y - t[1])
            good &= (near >= np.minimum(BACK_THING, near[:, :1] - .02)).all(1)
        gain = np.minimum(wall[:, -1], OUT_GAP) - wall[:, 0]
        off = abs(wrap(angle[:, 0] - math.atan2(goal.y - pose.y, goal.x - pose.x)))
        score = np.where(good & (gain >= OUT_GAIN), gain - .05 * off, -np.inf)
        i = int(score.argmax())
        return list(zip(x[i].tolist(), y[i].tolist())) if np.isfinite(score[i]) else None

    def back_off(self, pose, target, gap, things=()):
        """대상이 gap 보다 가까울 때, 보던 쪽을 그대로 보며 뒤로 물러날 길. 충분히 멀거나 화면 밖이거나 뒤가 막혔으면 None.

        필요한 만큼 물러날 자리가 없으면 조금이라도(10 cm 넘게) 물러날 수 있는 만큼만 간다.
        """
        d = math.hypot(target[0] - pose.x, target[1] - pose.y)
        if d > gap - .05 or abs(wrap(math.atan2(target[1] - pose.y, target[0] - pose.x) - pose.yaw)) > self.hfov / 2:
            return None
        for k in np.arange(min(gap - d + .05, BACK_FAR), .10, -.05):
            way = self.back_way(pose, Pose(pose.x - k * math.cos(pose.yaw), pose.y - k * math.sin(pose.yaw), pose.yaw), things)
            if way:
                return way
        return None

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
