"""멈춰 있는 동안 어디를 보는지 잰다: python gaze.py 신경망.pt
'볼 곳이 있음' = 그 자리에서 몸만 돌리면 아직 확인 안 된 바닥(찾을 방)이 3 m 안에 0.02 m2 넘게 보인다.
'보고 있음'   = 지금 화면에 새로 확인되는 바닥이 있거나, 확인 안 된 바닥 쪽(가장 많이 보이는 방향에서 33도 안)으로 돌고 있거나 향해 있다."""
import sys, torch
from ppo import *
n = 1024; E = Duo(n, make_maps(128, 77), seed=999, modes=(1., 0., 0., 0.)); net = Net(E.obs().shape[-1]).cuda(); net.load_state_dict(torch.load(sys.argv[1], weights_only=True))
alive = torch.ones(n, dtype=torch.bool, device='cuda'); C = {}
name = {0: '큰 방 단계', 1: '작은 방 수색 로봇', 2: '합류 단계', 3: '밖에서 엄호하는 로봇'}


def views(E):
    """36방향으로 화면을 돌렸을 때 보일, 아직 확인 안 된 칸 수 [n,2,36] 와 그 칸이 있는 광선"""
    X, Y, cl = E.cast(E.x[..., 0], E.x[..., 1], E.ring.expand(E.n, 2, -1), E.rd, mate=E.x.flip(1))
    c = (Y / G).long().clamp(0, GY - 1) * GX + (X / G).long().clamp(0, GX - 1)
    un = ((E.need[E.mid].view(E.n, -1) > 0) if ANY else E.need_now()) & ~E.seen
    ray = (un.gather(1, c.view(E.n, -1)).view(c.shape) & cl).float().mul(E.rd * .045 * math.radians(10)).sum(-1)      # 광선마다 넓이 m2
    return torch.stack([sum(ray.roll(-k, -1) for k in range(-3, 4))], 0)[0]


for ANY in (False,):
    with torch.no_grad():
        for _ in range(362):
            E.step_out = E.step(net.dist(E.obs()).mean); r, d, i = E.step_out
            still = (E.v < .03) & alive[:, None] & ~d[:, None]; V = views(E); best, k = V.max(-1); have = best > .02
            err = wrap(E.ring[k] - E.x[..., 2]); toward = (err.abs() < math.radians(33)) | (err * E.w > .1)
            now = V.gather(2, ((E.x[..., 2:3] % (2 * math.pi)) / (2 * math.pi / 36)).round().long() % 36)[..., 0] > .02
            me = torch.arange(2, device='cuda')[None] == E.point[:, None]
            role = torch.where((E.phase == SMALL)[:, None] & ~me, 3, E.phase[:, None].expand(-1, 2))
            turn = E.w.abs() > .15
            for q in name:
                m = still & (role == q); mm = alive[:, None] & (role == q)
                a = C.setdefault(q, torch.zeros(6, device='cuda')); a += torch.stack([mm.sum(), m.sum(), (m & have).sum(), (m & have & (now | toward)).sum(), (m & have & ~now & ~toward & ~turn).sum(), (m & have & ~now & ~toward & turn).sum()]).float()
            alive &= ~d; E.reset(d)
            if not alive.any(): break
for q, a in C.items():
    a = a.tolist(); print(f'{name[q]}: 움직이지 않는 시간 {a[1] / max(1, a[0]):.0%}, 그중 볼 곳이 있던 때 {a[2] / max(1, a[1]):.0%}, 볼 곳이 있을 때 그쪽을 본 비율 {a[3] / max(1, a[2]):.0%}, 다른 데를 보고 가만히 {a[4] / max(1, a[2]):.0%}, 반대로 도는 중 {a[5] / max(1, a[2]):.0%} (판당 놓친 시간 {(a[4] + a[5]) * .5 / n:.1f}초)')
