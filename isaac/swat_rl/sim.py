"""두 대 정찰용 가벼운 시뮬. GPU 에서 수천 판을 동시에 돌린다.

규칙이 정하는 것: 큰 방은 둘 다, 작은 방은 가까운 한 대만, 사람을 찾으면 합류, 부딪히기 전에 멈춤,
  멈춰 있을 때 볼 곳(아직 확인 안 된 바닥, 없으면 짝의 등 뒤),
  짝이 문 가까이 올 때까지 큰 방 문 앞에서 기다리기, 작은 방 밖의 로봇은 문이 보이는 자리에서 큰 방 문 지키기.
정책이 정하는 것: 다음에 설 자리(최대 0.7 m 앞), 볼 방향, 속도, 기다리기.
"""
import json, math, os
import numpy as np
import torch
from scipy import ndimage as ndi
from config import *

HERE = os.path.dirname(os.path.abspath(__file__))
W, H = 5.5, 3.6
F = .025                        # 벽 격자 m
G = .05                         # 본 바닥 격자 m
NX, NY, GX, GY = 220, 144, 110, 72
BIG, SMALL, JOIN = 0, 1, 2
wrap = lambda a: torch.remainder(a + math.pi, 2 * math.pi) - math.pi


def make_maps(n, seed, shift=None, wide=.35):
    """벽을 몇 cm 씩 흔들고 물건을 놓은 맵 n 개. wide 비율은 물건을 방 안 아무 데나 놓는다."""
    rng = np.random.default_rng(seed)
    walls = json.load(open(f'{HERE}/map/walls.json'))['walls']
    shift = PHYS['wall_shift'] if shift is None else shift
    X, Y = np.meshgrid((np.arange(NX) + .5) * F, (np.arange(NY) + .5) * F)
    groups = {}
    for k in walls:                                      # 기둥 상자의 네 벽은 함께 움직인다
        groups.setdefault(k.rstrip('0123456789'), []).append(k)
    occ, dist, need, objs, prior, boxes = [], [], [], [], [], []
    while len(occ) < n:
        o = np.zeros((NY, NX), bool); bx = []
        for g, ks in groups.items():
            dx, dy = (0, 0) if g in ('front', 'back', 'left', 'right') else np.clip(rng.normal(0, shift, 2), -2 * shift, 2 * shift)
            for k in ks:
                x0, y0, x1, y1 = np.array(walls[k]) + [dx, dy, dx, dy]
                px, py = max(0, .05 - (x1 - x0)) / 2, max(0, .05 - (y1 - y0)) / 2   # 얇은 판은 5 cm 로 그린다
                bx.append([x0 - .003, y0 - .003, x1 + .003, y1 + .003])                # 아이작심에 세울 벽
                o |= (X > x0 - px) & (X < x1 + px) & (Y > y0 - py) & (Y < y1 + py)
        p = o.copy()
        l0, _ = ndi.label(~o)
        d0 = ndi.distance_transform_edt(l0 == l0[int(2.0 / F), int(4.8 / F)]) * F   # 상자 속은 0
        w = rng.random() < wide
        def put(cx, cy, s, r, box):
            for _ in range(200):
                x, y = (rng.uniform(box[0], box[2]), rng.uniform(box[1], box[3])) if w else (cx + rng.uniform(-r, r), cy + rng.uniform(-r, r))
                i, j = int(np.clip(y / F, 0, NY - 1)), int(np.clip(x / F, 0, NX - 1))
                if d0[i, j] < s / 2 + .02 or any(math.hypot(x - q[0], y - q[1]) < .25 for q in ob):
                    continue
                if w and s > .16 and .24 < d0[i, j] - s / 2 < .42:   # 통로를 막는 자리는 피한다
                    continue
                return x, y, s
            return cx, cy, s
        ob = []
        ob.append(put(3.42, 3.33, .20, .08, (1.7, .2, 3.5, 3.4)))      # 박스 (큰 방, 폭탄이 있던 자리)
        ob.append(put(1.77, .30, .18, .08, (1.7, .2, 3.5, 3.4)))       # 폭탄처럼 보이는 가짜
        ob.append(put(.30, .30, .15, .08, (.15, .15, .95, .75)))       # 테러범 (작은 방 맨 안쪽)
        ob.append(put(.62, .30, .15, .08, (.15, .15, .95, .75)))       # 인질 (테러범 옆)
        ob.append(put(.25, 1.48, .15, .08, (.15, .15, .95, 1.58)))     # 진짜 폭탄 (2026-12-30 확정: 작은 방 가운데 가림막 뒤편. 몇 cm 는 짐작)
        for x, y, s in ob:
            o |= (abs(X - x) < s / 2) & (abs(Y - y) < s / 2)
        lab, _ = ndi.label(~o)
        main = lab == lab[int(2.0 / F), int(4.8 / F)]                    # 상자 속처럼 막힌 곳은 뺀다
        d = ndi.distance_transform_edt(~o) * F
        # 로봇이 큰 방 문에서 작은 방 안쪽까지 지나갈 수 있는 맵만 쓴다
        l2, _ = ndi.label(d > ROBOT_R + WALL_GAP + .02)
        a = l2[int(2.0 / F), int(4.8 / F)]
        if not a or l2[int(1.6 / F), int(1.0 / F)] != a or l2[int(1. / F), int(2. / F)] != a:
            continue
        nd = np.zeros((GY, GX), np.uint8)
        gx, gy = (np.arange(GX) + .5) * G, (np.arange(GY) + .5) * G
        free = (main & (d > .03)).reshape(GY, 2, GX, 2).all((1, 3))
        nd[free & (gx > 1.50)[None] & (gx < 3.64)[None]] = 1
        nd[free & (gx < 1.45)[None]] = 2
        occ.append(o); dist.append(d); need.append(nd); objs.append(ob); prior.append(p); boxes.append(bx)
    return dict(occ=np.array(occ), dist=np.array(dist, np.float32), need=np.array(need), objs=np.array(objs, np.float32), prior=np.array(prior), boxes=np.array(boxes, np.float32))


class Duo:
    A = 2
    def __init__(s, n, maps, dev='cuda', seed=0, modes=(.4, .25, .2, .15), noise=True):
        s.n, s.dev, s.modes, s.noise = n, dev, torch.tensor(modes, device=dev), noise
        s.g = torch.Generator(dev).manual_seed(seed)
        T = lambda k: torch.as_tensor(maps[k], device=dev)
        s.occ, s.dist, s.need, s.objs = T('occ').reshape(-1), T('dist').reshape(-1), T('need'), T('objs')
        s.M = len(s.need)
        s.e = torch.arange(n, device=dev)
        z = lambda *k, dt=torch.float32: torch.zeros(n, *k, device=dev, dtype=dt)
        s.mid, s.phase, s.point = z(dt=torch.long), z(dt=torch.long), z(dt=torch.long)
        s.x, s.v, s.w = z(2, 3), z(2), z(2)
        s.seen = z(GY * GX, dt=torch.bool)
        s.cmd = z(8, 2, 2)                   # 지난 명령 (지연용)
        s.hist = z(11, 2, 5)                 # 지난 자세 (통신 지연용)
        s.t, s.obs_t, s.found = z(), z(), z(5, dt=torch.bool)
        s.dec, s.drop, s.hold, s.ap = z(2), z(2), z(2), z(2, 2)
        s.acc, s.aacc, s.dl, s.sg, s.tg, s.cd = z(2), z(2), z(2, dt=torch.long), z(2), z(2), z(dt=torch.long)
        s.bias = z(2, 3)
        s.inside = z(2, dt=torch.bool)
        s.stat = {k: z() for k in ('exp', 'cov_t', 'mov_t', 'hit', 'near', 'min_gap', 'gap_t', 't_big', 't_find', 'watch', 'guard_t', 'stop', 'big_t', 'idle_t', 'same', 'back')}
        s.fan = torch.linspace(-.5, .5, 60, device=dev) * FOV
        s.rd = torch.arange(.04, CAM_RANGE, .045, device=dev)
        s.ring = torch.arange(36, device=dev) * (2 * math.pi / 36)
        s.rd2 = torch.arange(.05, 2.0, .05, device=dev)
        s.door_pts = torch.tensor([[DOOR[0], y] for y in np.linspace(DOOR[1] + .1, DOOR[2] - .1, 5)], device=dev, dtype=torch.float32)
        s.reset(torch.ones(n, dtype=torch.bool, device=dev))

    # ---------------------------------------------------------- 도구
    def u(s, *k): return torch.rand(*k, device=s.dev, generator=s.g)
    def rng(s, r, *k): return r[0] + (r[1] - r[0]) * s.u(*k)
    def fidx(s, x, y, mid):
        return (mid * NY + (y / F).long().clamp(0, NY - 1)) * NX + (x / F).long().clamp(0, NX - 1)
    def d_at(s, x, y, mid): return s.dist[s.fidx(x, y, mid)]

    def cast(s, px, py, ang, rd, mate=None):
        """px,py [n,2], ang [n,2,R] -> 점 좌표와 막히지 않고 닿는지 [n,2,R,D]"""
        X = px[..., None, None] + torch.cos(ang)[..., None] * rd
        Y = py[..., None, None] + torch.sin(ang)[..., None] * rd
        b = s.occ[s.fidx(X, Y, s.mid.view(-1, 1, 1, 1))]
        if mate is not None:
            b = b | ((X - mate[..., 0, None, None]) ** 2 + (Y - mate[..., 1, None, None]) ** 2 < ROBOT_R ** 2)
        return X, Y, b.cumsum(-1, dtype=torch.int16) == 0

    def look(s, i=None):
        """두 카메라가 본 바닥을 기록하고, 새로 본 칸(로봇별)을 돌려준다. i 를 주면 그 판들만 계산한다."""
        i = s.e if i is None else i
        x, n, mid = s.x[i], len(i), s.mid[i]
        X = x[..., 0, None, None] + torch.cos(x[..., 2:3] + s.fan)[..., None] * s.rd
        Y = x[..., 1, None, None] + torch.sin(x[..., 2:3] + s.fan)[..., None] * s.rd
        m = x.flip(1)
        b = s.occ[s.fidx(X, Y, mid.view(-1, 1, 1, 1))] | ((X - m[..., 0, None, None]) ** 2 + (Y - m[..., 1, None, None]) ** 2 < ROBOT_R ** 2)
        clear = b.cumsum(-1, dtype=torch.int16) == 0
        c = (Y / G).long().clamp(0, GY - 1) * GX + (X / G).long().clamp(0, GX - 1)
        new = torch.zeros(n, 2, GY * GX + 1, dtype=torch.bool, device=s.dev)
        new.scatter_(2, torch.where(clear, c, GY * GX).view(n, 2, -1), True)
        old = s.seen[i]
        new = new[..., :-1] & ~old[:, None] & (s.need[mid].view(n, 1, -1) > 0)
        s.seen[i] = old | new.any(1)
        return new

    def sees(s, pts, rng_=CAM_RANGE, slack=.16, fov=FOV):
        """각 로봇이 점 pts [n,K,2] 을 화면에 담는지 [n,2,K]"""
        d = pts[:, None] - s.x[:, :, None, :2]
        r = d.norm(dim=-1)
        a = torch.atan2(d[..., 1], d[..., 0])
        k = torch.linspace(0, 1, 60, device=s.dev)
        q = (r - slack).clamp(min=0)[..., None] * k
        b = s.occ[s.fidx(s.x[:, :, None, None, 0] + torch.cos(a)[..., None] * q, s.x[:, :, None, None, 1] + torch.sin(a)[..., None] * q, s.mid.view(-1, 1, 1, 1))]
        return ~b.any(-1) & (r < rng_) & (wrap(a - s.x[:, :, None, 2]).abs() < fov / 2)

    def need_now(s):
        nd = s.need[s.mid].view(s.n, -1)
        return torch.where((s.phase == BIG)[:, None], nd == 1, nd == 2)

    def exposure(s):
        """둘레 36 방향 중, 아직 아무도 안 본 바닥이 2 m 안에 바로 보이는 방향의 비율 [n,2]"""
        X, Y, clear = s.cast(s.x[..., 0], s.x[..., 1], s.ring.expand(s.n, 2, -1), s.rd2)
        c = (Y / G).long().clamp(0, GY - 1) * GX + (X / G).long().clamp(0, GX - 1)
        un = s.need_now() & ~s.seen
        return (un.gather(1, c.view(s.n, -1)).view(c.shape) & clear).any(-1).float().mean(-1)

    def gaze(s):
        """멈춰 있을 때 볼 방향과, 그 방향을 규칙으로 정할지 [n,2]. 그 자리에서 화면에 담을 수 있는 미확인 바닥이 가장 넓은 쪽,
        없으면 큰 방과 합류 단계에서는 2.5 m 안에 보이는 짝의 등 뒤 0.5 m."""
        X, Y, cl = s.cast(s.x[..., 0], s.x[..., 1], s.ring.expand(s.n, 2, -1), s.rd, mate=s.x.flip(1))
        c = (Y / G).long().clamp(0, GY - 1) * GX + (X / G).long().clamp(0, GX - 1)
        un = s.need_now() & ~s.seen
        ray = (un.gather(1, c.view(s.n, -1)).view(c.shape) & cl).float().mul(s.rd * .045 * math.radians(10)).sum(-1)     # 광선마다 m2
        V = sum(ray.roll(-k, -1) for k in range(-3, 4))
        near = 1 + .3 * torch.cos(s.ring - s.x[..., 2:3])                 # 비슷하면 덜 돌아도 되는 쪽
        best, k = (V * near).max(-1); has = best > .02
        h = s.hist[s.e, s.cd].flip(1)                                     # 늦게 온 짝의 위치
        b = h[..., :2] - .5 * torch.stack([torch.cos(h[..., 2]), torch.sin(h[..., 2])], -1) - s.x[..., :2]
        q = s.sees((s.x[..., :2] + b).flip(1), rng_=2.5, slack=.05, fov=7.); back = torch.stack([q[:, 0, 1], q[:, 1, 0]], 1) & (s.phase != SMALL)[:, None]
        return torch.where(has, s.ring[k], torch.atan2(b[..., 1], b[..., 0])), has | back

    def cover(s):
        """로봇마다: 움직이는 동안 짝이 자기 앞 0.4 m 를 화면에 담고 있는지"""
        p = s.x[..., :2] + .4 * torch.stack([torch.cos(s.x[..., 2]), torch.sin(s.x[..., 2])], -1)
        q = s.sees(p, slack=.05)                    # [n, 보는 로봇, 점]
        return torch.stack([q[:, 1, 0], q[:, 0, 1]], 1)

    # ---------------------------------------------------------- 시작
    def reset(s, m):
        k = int(m.sum())
        if not k: return
        i = m.nonzero()[:, 0]
        s.mid[i] = torch.randint(0, s.M, (k,), device=s.dev, generator=s.g)
        if hasattr(s, 'fixed'): s.mid[i] = s.fixed[i]             # 아이작심은 판마다 벽이 고정
        mode = torch.multinomial(s.modes, k, replacement=True, generator=s.g)
        # 후보를 많이 뽑아 벽과 짝에서 떨어진 첫 자리를 쓴다
        C = 48
        base = torch.tensor([[[4.6, 2.3], [4.6, 1.3]], [[4.25, 1.45], [4.25, .30]], [[2.6, 1.9], [2.6, 1.9]], [[1.85, 3.1], [2.2, 2.4]]], device=s.dev)[mode]
        spread = torch.tensor([[.75, .65], [.12, .10], [1.0, 1.6], [.25, .35]], device=s.dev)[mode]
        p = base[:, None] + (2 * s.u(k, C, 2, 2) - 1) * spread[:, None, None]
        sw = s.u(k) < .5
        p = torch.where(sw[:, None, None, None], p.flip(2), p)
        good = (s.d_at(p[..., 0], p[..., 1], s.mid[i][:, None, None]) > .22).all(-1) & ((p[:, :, 0] - p[:, :, 1]).norm(dim=-1) > .52) & ((p[..., 0] > 3.9) | (mode >= 2)[:, None, None]).all(-1)
        j = good.float().argmax(1)
        p = p[torch.arange(k, device=s.dev), j]
        yaw = torch.where((mode == 1)[:, None], math.pi + .5 * (2 * s.u(k, 2) - 1), 2 * math.pi * s.u(k, 2) - math.pi)
        s.x[i] = torch.cat([p, yaw[..., None]], -1)
        s.v[i], s.w[i], s.cmd[i], s.t[i], s.obs_t[i] = 0., 0., 0., 0., 0.
        s.phase[i] = (mode == 3).long(); s.found[i] = False
        s.seen[i] = False
        nd = s.need[s.mid].view(s.n, -1)
        m3 = torch.zeros(s.n, dtype=torch.bool, device=s.dev); m3[i[mode == 3]] = True
        s.seen |= m3[:, None] & (nd == 1); s.found[m3, :2] = True
        s.point[i] = s.nearest()[i]
        if (mode == 2).any():                       # 큰 방 일부를 이미 본 상태로 시작
            j2 = i[mode == 2]
            keep = s.x.clone()
            for _ in range(3):
                s.x[j2, :, 2] = 2 * math.pi * s.u(len(j2), 2); s.look(j2)
            s.x[:] = keep
        P = PHYS
        s.dec[i], s.drop[i], s.hold[i], s.ap[i] = s.rng(P['decel'], k, 2), s.rng(P['drop_rate'], k, 2), 0., 0.
        s.acc[i], s.aacc[i] = s.rng(P['accel'], k, 2), s.rng(P['ang_accel'], k, 2)
        s.dl[i] = (s.rng(P['delay'], k, 2) / DT).round().long().clamp(0, 7)
        s.sg[i], s.tg[i] = s.rng(P['speed_gain'], k, 2), s.rng(P['turn_gain'], k, 2)
        s.cd[i] = (s.rng(P['comm_delay'], k) / DT).round().long()
        s.bias[i] = torch.randn(k, 2, 3, device=s.dev, generator=s.g) * torch.tensor([P['loc_xy'], P['loc_xy'], P['loc_yaw']], device=s.dev) * float(s.noise)
        s.hist[i] = torch.cat([s.x[i], torch.zeros(k, 2, 2, device=s.dev)], -1)[:, None]
        s.inside[i] = s.x[i][..., 0] < DOOR[0] - .1
        for q in s.stat: s.stat[q][i] = 0.
        s.stat['min_gap'][i] = 9.
        s.look(i)

    def nearest(s):
        return (s.x[..., :2] - torch.tensor([SDOOR[0] + .1, 3.1], device=s.dev)).norm(dim=-1).argmin(1)

    # ---------------------------------------------------------- 보는 것
    def est(s): return s.x + s.bias

    def obs(s):
        e = s.est()
        h = s.hist[s.e, s.cd]
        mate = h.flip(1).clone(); mate[..., :3] += s.bias.flip(1)
        rel = mate[..., :2] - e[..., :2]
        ang = s.ring[::2].expand(s.n, 2, -1)
        _, _, cl = s.cast(s.x[..., 0], s.x[..., 1], ang, s.rd2)
        lid = cl.sum(-1) * .05 / 2
        nd = s.need[s.mid].view(s.n, -1)
        un = ((nd > 0) & ~s.seen).float().view(s.n, 1, GY, GX)
        un = torch.nn.functional.avg_pool2d(un, 5, ceil_mode=True, count_include_pad=False).view(s.n, 1, -1).expand(-1, 2, -1)
        role = torch.zeros(s.n, 2, 4, device=s.dev)
        me = torch.arange(2, device=s.dev)[None] == s.point[:, None]
        role[..., 0] = (s.phase == BIG)[:, None]; role[..., 1] = (s.phase == SMALL)[:, None] & me
        role[..., 2] = (s.phase == SMALL)[:, None] & ~me; role[..., 3] = (s.phase == JOIN)[:, None]
        op = (s.objs[s.mid][:, None, :, :2] - e[:, :, None, :2]) * s.found[:, None, :, None]
        cs = lambda a: torch.stack([torch.cos(a), torch.sin(a)], -1)
        o = torch.cat([e[..., :2] / 2 - 1, cs(e[..., 2]), s.v[..., None] / .26, s.w[..., None], rel / 2, rel.norm(dim=-1, keepdim=True), cs(mate[..., 2]), mate[..., 3:4] / .26,
                       role, lid, (op / 2).flatten(2), s.found[:, None].expand(-1, 2, -1).float(), (s.t / T_MAX)[:, None, None].expand(-1, 2, 1), (s.obs_t / OBSERVE)[:, None, None].expand(-1, 2, 1), un], -1)
        return o

    def drive(s, c):
        """지연을 거쳐 도착한 명령 c 를 따라 속도가 바뀐다. 통신이 끊긴 동안은 마지막 명령을 따른다. (check.py 가 실측과 비교)"""
        s.hold = (s.hold - DT).clamp(min=0)
        cut = (s.hold <= 0) & (s.u(s.n, 2) < s.drop * DT)
        s.hold = torch.where(cut, s.rng(PHYS['drop_len'], s.n, 2), s.hold)
        s.ap = torch.where((s.hold > 0)[..., None], s.ap, c)
        slow = s.ap[..., 0] < s.v
        s.v = s.v + torch.where(slow, -torch.minimum(s.v - s.ap[..., 0], s.dec * DT), torch.minimum(s.ap[..., 0] - s.v, s.acc * DT))
        s.w = s.w + (s.ap[..., 1] - s.w).clamp(-s.aacc * DT, s.aacc * DT)

    def move(s, c0):
        """0.05초 움직이고, 부딪혔는지 돌려준다. 아이작심 판(isaac_env.py)은 이 함수만 PhysX 로 바꾼다."""
        yaw = wrap(s.x[..., 2] + s.w * s.tg * DT)
        q = s.x[..., :2] + torch.stack([torch.cos(yaw), torch.sin(yaw)], -1) * (s.v * s.sg * DT)[..., None]
        cl = s.d_at(q[..., 0], q[..., 1], s.mid[:, None])
        gap = (q[:, 0] - q[:, 1]).norm(dim=-1) - 2 * ROBOT_R
        bad = ((cl < ROBOT_R) & (cl < c0)) | ((gap < 0)[:, None] & (s.v > .005))
        s.x = torch.cat([torch.where(bad[..., None], s.x[..., :2], q), yaw[..., None]], -1)
        s.v = torch.where(bad, 0., s.v)
        return bad

    def team(s):
        """같은 곳을 보는 정도 [n], 등 뒤가 열려 있는데 짝이 안 봐 주는 정도 [n,2]"""
        x, m = s.x, s.x.flip(1)
        ang = x[..., 2:3] + s.fan[::3]
        X, Y, clear = s.cast(x[..., 0], x[..., 1], ang, s.rd[::2], mate=m)
        c = torch.where(clear, (Y / G).long().clamp(0, GY - 1) * GX + (X / G).long().clamp(0, GX - 1), GY * GX)
        vis = torch.zeros(s.n, 2, GY * GX + 1, dtype=torch.bool, device=s.dev)
        vis.scatter_(2, c.view(s.n, 2, -1), True); vis = vis[..., :-1]
        both = (vis[:, 0] & vis[:, 1]).sum(-1).float()
        same = both / vis.sum(-1).float().amin(1).clamp(min=1.)
        a = x[..., 2:3] + torch.tensor([2 * math.pi / 3, math.pi, -2 * math.pi / 3], device=s.dev)
        px, py = x[..., :1] + .5 * torch.cos(a), x[..., 1:2] + .5 * torch.sin(a)       # 등 뒤 세 점, 0.5 m
        _, _, cl = s.cast(x[..., 0], x[..., 1], a, torch.arange(.05, .5, .05, device=s.dev))
        op = cl[..., -1]                                                             # 벽이 아니라 열린 쪽만 센다
        q = s.sees(torch.stack([px, py], -1).view(s.n, 6, 2), slack=.05).view(s.n, 2, 2, 3)   # [보는 로봇, 점의 주인, 점]
        cov = torch.stack([q[:, 1, 0], q[:, 0, 1]], 1)
        return same, (op & ~cov).float().mean(-1)

    # ---------------------------------------------------------- 한 걸음 (0.5 s)
    def step(s, a):
        """a [n,2,5]: 갈 곳 dx, dy (-1~1 -> 0.7 m), 볼 방향 cos, sin, 속도(-1~1). 갈 곳이 8 cm 안이면 제자리."""
        R = REWARD
        e0 = s.est()
        d = a[..., :2].clamp(-1, 1) * .7
        goal = e0[..., :2] + d
        go = d.norm(dim=-1) > .08
        look = torch.atan2(a[..., 3], a[..., 2])
        vm = PHYS['v_max'] * (.35 + .65 * (a[..., 4].clamp(-1, 1) + 1) / 2)
        rew = torch.zeros(s.n, 2, device=s.dev)
        # 규칙: 지금 들어가면 안 되는 로봇은 작은 방 입구에서 막는다
        me = torch.arange(2, device=s.dev)[None] == s.point[:, None]
        bar = (s.phase == BIG)[:, None] | ((s.phase == SMALL)[:, None] & ~me)
        # 규칙: 밖에 남은 로봇은 큰 방 문이 트여 보이는 자리에 오면 서서 문을 본다
        bear = torch.atan2(.8 - e0[..., 1], DOOR[0] - e0[..., 0])
        clear = s.sees(s.door_pts.expand(s.n, -1, -1), rng_=9., slack=0., fov=7.).float().mean(-1)
        post = (s.phase == SMALL)[:, None] & ~me & (clear > .55) & ((e0[..., :2] - torch.tensor([1.6, 3.1], device=s.dev)).norm(dim=-1) < 1.7)
        # 규칙: 멈춰 있는 동안에는 아직 확인 안 된 쪽을, 없으면 짝의 등 뒤를 본다. 문을 지키는 로봇은 문이 먼저다
        gz, use = s.gaze(); look = torch.where(use, gz, look)
        go = go & ~post; look = torch.where(post, bear, look); held = torch.zeros(s.n, 2, dtype=torch.bool, device=s.dev)
        # 규칙: 짝이 문에서 ENTER_NEAR 안에 올 때까지 (길어도 25초) 큰 방에 먼저 들어가지 않는다. 짝의 위치는 늦게 온 값을 쓴다
        mt = s.hist[s.e, s.cd].flip(1)[..., :2]
        wait = (s.phase == BIG)[:, None] & (mt[..., 0] > DOOR[0]) & ((mt - torch.tensor([DOOR[0], .8], device=s.dev)).norm(dim=-1) > ENTER_NEAR) & (s.t < 25.)[:, None]
        hit = torch.zeros(s.n, 2, dtype=torch.bool, device=s.dev); stop = torch.zeros(s.n, 2, device=s.dev)
        dt = DT
        for k in range(SUB):
            e = s.est()
            to = goal - e[..., :2]; dist = to.norm(dim=-1)
            drive = go & (dist > .04)
            err = wrap(torch.where(drive & ~held, torch.atan2(to[..., 1], to[..., 0]), look) - e[..., 2])
            wc = (2.5 * err).clamp(-PHYS['w_max'], PHYS['w_max'])
            vc = torch.where(drive, torch.minimum(vm, 1.5 * dist) * (1 - err.abs() / .7).clamp(min=0), 0.)
            # 규칙: 멈출 거리 안에 벽이나 짝이 있으면 멈춘다 (실물에서는 라이다로)
            hd = torch.stack([torch.cos(s.x[..., 2]), torch.sin(s.x[..., 2])], -1)
            ahead = (.03 + s.v * .25 + s.v ** 2 / (2 * s.dec))[..., None]
            f = s.x[..., :2] + hd * ahead
            m = s.mid[:, None]
            c0, c1 = s.d_at(s.x[..., 0], s.x[..., 1], m), s.d_at(f[..., 0], f[..., 1], m)
            wall = (c1 < ROBOT_R + WALL_GAP) & (c1 <= c0)
            # 모서리를 옆으로 스치는 것도 막는다: 멈출 거리의 중간 지점들도 본다
            for q in (.25, .5, .75):
                h1 = s.x[..., :2] + hd * ahead * q; cm = s.d_at(h1[..., 0], h1[..., 1], m)
                wall = wall | ((cm < ROBOT_R + WALL_GAP) & (cm < c0))
            mp = s.x[..., :2].flip(1)
            g0, g1 = (s.x[..., :2] - mp).norm(dim=-1), (f - mp).norm(dim=-1)
            near = (g1 < 2 * ROBOT_R + MATE_GAP + .03) & (g1 < g0)
            rule = bar & (f[..., 0] < 1.62) & (f[..., 0] < s.x[..., 0]) & (f[..., 1] > 2.4)
            rule = rule | (wait & (s.x[..., 0] > DOOR[0] + .1) & (f[..., 0] < DOOR[0] + ROBOT_R + .05) & (f[..., 0] < s.x[..., 0]))
            st = (wall | near | rule) & drive & (vc > .02)
            vc = torch.where(wall | near | rule, 0., vc); held = (held | rule | ((wall | near) & drive & (err.abs() < .15) & (s.v < .02))) & go & use      # 막혀서 서 있으면 남은 0.5초 동안 그쪽을 본다
            stop += st.float() / SUB
            s.cmd = torch.roll(s.cmd, 1, 1); s.cmd[:, 0] = torch.stack([vc, wc], -1)
            c = s.cmd.transpose(1, 2).gather(2, s.dl[..., None, None].expand(-1, -1, 1, 2))[:, :, 0]
            s.drive(c)
            hit |= s.move(c0)
            s.hist = torch.roll(s.hist, 1, 1); s.hist[:, 0] = torch.cat([s.x, s.v[..., None], s.w[..., None]], -1)
            gap = (s.x[:, 0, :2] - s.x[:, 1, :2]).norm(dim=-1) - 2 * ROBOT_R
            s.stat['min_gap'] = torch.minimum(s.stat['min_gap'], gap)
            if (k + 1) % LOOK == 0:
                new = s.look() & s.need_now()[:, None]
                rew += R['area'] * .5 * (new.sum(-1) + new.any(1).sum(-1)[:, None]) * G * G      # 반은 자기 몫, 반은 팀 몫
        s.t += SUB * dt; h = SUB * dt
        close = (gap < MATE_GAP)
        ex = s.exposure()
        mv = s.v > .05
        cv = s.cover() & mv
        rew -= R['time'] * h + R['expose'] * ex * h + R['stop'] * stop + R['hit'] * hit.float() + (R['near'] * h * close)[:, None]
        rew += R['cover'] * h * cv.flip(1).float()                    # 짝의 앞을 비춰 준 로봇이 받는다
        same, back = s.team(); big = (s.phase == BIG).float()
        idle = ((s.v < .03) & (s.w.abs() < .15)).float()
        rew -= big[:, None] * h * (R['idle'] * idle + R['back'] * back + R['same'] * same[:, None])
        ins = s.x[..., 0] < DOOR[0] - .1
        alone = (s.phase == BIG) & (ins.sum(1) == 1)
        rew -= (R['alone'] * h * alone)[:, None]
        # 발견
        ob = s.objs[s.mid]
        se = s.sees(ob[..., :2])
        nf = se.any(1) & ~s.found; s.found |= nf
        rew += (R['obj'] * nf[:, :2].sum(1) + R['person'] * nf[:, 2:].sum(1))[:, None]
        nd = s.need[s.mid].view(s.n, -1)
        frac = lambda r: ((nd == r) & s.seen).sum(1) / (nd == r).sum(1)
        cb, cs_ = frac(1), frac(2)
        up = (s.phase == BIG) & (cb > .97) & s.found[:, :2].all(1)
        guard = (s.phase == SMALL)
        # 문밖 로봇: 작은 방 입구 가까이에서 큰 방 문을 감시하는 정도
        dp = s.sees(s.door_pts.expand(s.n, -1, -1), rng_=9., slack=.0).float().mean(-1)
        nr = ((s.x[..., :2] - torch.tensor([1.6, 3.1], device=s.dev)).norm(dim=-1) < 1.7).float()
        gi = 1 - s.point
        wq = (dp * nr).gather(1, gi[:, None])[:, 0] * guard
        # 점수는 단계로 준다: 입구 근처로 가기 .2, 큰 방 문 쪽으로 돌기 .3, 문이 실제로 보이기 .5 (한꺼번에 돼야만 주면 배우지 못했다)
        face = (torch.cos(torch.atan2(.8 - s.x[..., 1], DOOR[0] - s.x[..., 0]) - s.x[..., 2]) + 1) / 2
        ws = (nr * (.2 + .3 * face + .5 * dp)).gather(1, gi[:, None])[:, 0] * guard
        rew[s.e, gi] -= R['watch'] * h * (guard.float() - ws)
        jn = guard & s.found[:, 2:4].any(1)
        both = se[:, :, 2:4].any(-1).all(1) & (s.phase == JOIN)
        s.obs_t = torch.where(both, s.obs_t + h, s.obs_t)
        rew += (R['joint'] * h * (both & (s.obs_t <= OBSERVE)))[:, None]
        S = s.stat
        S['exp'] += ex.sum(1) * h; S['mov_t'] += mv.sum(1) * h; S['cov_t'] += cv.sum(1) * h; S['hit'] += hit.any(1); S['near'] += close * h
        S['stop'] += stop.sum(1) * h; S['gap_t'] += alone * h; S['watch'] += wq * h; S['guard_t'] += guard * h
        S['big_t'] += big * h; S['idle_t'] += big * idle.amax(1) * h; S['same'] += big * same * h; S['back'] += big * back.mean(1) * h
        S['t_big'] = torch.where(up, s.t, S['t_big']); S['t_find'] = torch.where(jn, s.t, S['t_find'])
        rew += (R['big_done'] * up)[:, None]
        s.point = torch.where(up, s.nearest(), s.point)
        s.phase = torch.where(up, SMALL, torch.where(jn, JOIN, s.phase))
        ok = (s.phase == JOIN) & (s.obs_t >= OBSERVE) & (cs_ > .95) & s.found.all(1)
        rew += (R['done'] * ok)[:, None]
        late = (s.t >= T_MAX) & ~ok
        info = dict(ok=ok, late=late, cb=cb, cs=cs_)
        return rew, ok | late, info
