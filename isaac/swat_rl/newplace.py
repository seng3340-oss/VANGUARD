"""확정 배치(물건을 섞지 않고 8 cm 만 흔듦)로 시험. python newplace.py 신경망.pt [흔들 폭 wide]"""
import sys, torch
from ppo import *
wide = float(sys.argv[2]) if len(sys.argv) > 2 else 0.
n = 2048; mp = make_maps(128, 77, wide=wide); E = Duo(4, mp); net = Net(E.obs().shape[-1]).cuda(); net.load_state_dict(torch.load(sys.argv[1], weights_only=True))
r, o = evaluate(net, mp, n=n)
E = Duo(n, mp, seed=5, modes=(1., 0., 0., 0.)); tf = torch.full((n, 5), -1., device='cuda'); al = torch.ones(n, dtype=torch.bool, device='cuda')
who = torch.zeros(n, 5, device='cuda')
with torch.no_grad():
    for _ in range(362):
        rr, d, i = E.step(net.dist(E.obs()).mean); new = E.found & (tf < 0) & al[:, None]; tf = torch.where(new, E.t[:, None], tf); al &= ~d; E.reset(d)
        if not al.any(): break
print('wide', wide, {k: round(r[k], 3) for k in ('success', 'time', 'people', 'bomb', 'hit_eps', 'entry_gap_s', 'guard', 'back_open', 't_big', 't_find')})
print('  찾은 비율 / 찾은 시간 중앙값:', {k: (round((tf[:, j] > 0).float().mean().item(), 4), round(tf[:, j][tf[:, j] > 0].median().item(), 1)) for j, k in enumerate(('박스', '가방', '테러범', '인질', '폭탄'))})
