"""아이작심에서 닿는 순간을 모아 본다. isaac python contact.py 신경망.pt"""
import sys, traceback, os
from isaacsim import SimulationApp
app = SimulationApp({'headless': True, 'renderer': 'MinimalRendering', 'disable_viewport_updates': True})
try:
    from isaac_env import *
    from ppo import Net
    N = 1024; mp = make_maps(128, 77); E = IsaacDuo(N, mp, seed=1, modes=(1., 0., 0., 0.))
    net = Net(E.obs().shape[-1]).cuda(); net.load_state_dict(torch.load(sys.argv[1], weights_only=True))
    ev = []; seen = torch.zeros(N, dtype=torch.bool, device='cuda'); alive = ~seen; mv = E.move
    def move(c0):
        v0, x0 = E.v.clone(), E.x.clone(); b = mv(c0)
        new = b.any(1) & ~seen & alive
        if new.any():
            c, u = E.x[..., None, :2], E.solid[E.mid][:, None]
            d = torch.maximum(torch.maximum(u[..., :2] - c, c - u[..., 2:]), torch.zeros((), device='cuda')).norm(dim=-1)
            for i in new.nonzero()[:, 0].tolist():
                r = int(b[i].float().argmax()); j = int(d[i, r].argmin()); g = float((E.x[i, 0, :2] - E.x[i, 1, :2]).norm()) - .34; nw = E.solid.shape[1] - 5
                p = E.x[i, r]; q = u[i, 0, j]; near = torch.minimum(torch.maximum(p[:2], q[:2]), q[2:]); a = float(wrap(torch.atan2(near[1] - p[1], near[0] - p[0]) - p[2]))
                ev.append(('짝' if g < .005 else '물건' if j >= nw else '벽', j, round(float(d[i, r, j]) - .17, 3), round(g, 3), round(float(v0[i, r]), 2), round(math.degrees(a)), int(E.phase[i]), i % 128, [round(float(z), 2) for z in p], [round(float(z), 2) for z in E.v[i]]))
            seen[new] = True
        return b
    E.move = move
    with torch.no_grad():
        for _ in range(362):
            r, d, i = E.step(net.dist(E.obs()).mean); alive &= ~d; E.reset(d)
            if not alive.any(): break
    import collections
    print('>> 닿은 판', len(ev), collections.Counter(e[0] for e in ev), '맵', collections.Counter(e[7] for e in ev).most_common(8), '단계', collections.Counter(e[6] for e in ev))
    print('>> 종류별 벽 번호', collections.Counter((e[0], e[1]) for e in ev if e[0] != '짝').most_common(12))
    for e in ev[:45]: print('>>', e)
except BaseException: traceback.print_exc()
sys.stdout.flush(); sys.stderr.flush(); os._exit(0)
