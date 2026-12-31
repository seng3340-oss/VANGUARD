"""PPO. 두 대가 같은 신경망(actor)을 쓰고, 점수 예측(critic)은 학습 때만 두 대의 정보를 함께 본다.
사용: python ppo.py --name main --iters 600 --seed 0
"""
import argparse, json, os, time
import torch, torch.nn as nn
from sim import *


def mlp(i, o, h=(512, 256, 128)):
    L = []
    for k in h:
        L += [nn.Linear(i, k), nn.ELU()]; i = k
    return nn.Sequential(*L, nn.Linear(i, o))


class Net(nn.Module):
    def __init__(s, no, na=5):
        super().__init__()
        s.pi, s.vf = mlp(no, na), mlp(2 * no, 1)
        s.logstd = nn.Parameter(torch.full((na,), -.5))
        nn.init.zeros_(s.pi[-1].bias); s.pi[-1].weight.data *= .01
        s.register_buffer('mu', torch.zeros(no)); s.register_buffer('var', torch.ones(no)); s.register_buffer('cnt', torch.tensor(1e-4))

    def norm(s, o): return ((o - s.mu) / (s.var.sqrt() + 1e-2)).clamp(-6, 6)

    def update_norm(s, o):
        o = o.reshape(-1, o.shape[-1]); m, v, n = o.mean(0), o.var(0), len(o)
        d, tot = m - s.mu, s.cnt + n
        s.var = (s.var * s.cnt + v * n + d ** 2 * s.cnt * n / tot) / tot
        s.mu = s.mu + d * n / tot; s.cnt = tot

    def dist(s, o): return torch.distributions.Normal(s.pi(s.norm(o)), s.logstd.clamp(-2.5, .3).exp())

    def value(s, o):                      # o [...,2,no]: 자기 것 먼저, 짝 것 다음
        q = s.norm(o)
        return s.vf(torch.cat([q, q.flip(-2)], -1))[..., 0]


@torch.no_grad()
def evaluate(net, maps, n=512, seed=999, modes=(1., 0., 0., 0.), policy=None):
    """출발 자리에서 전체 임무를 한 판씩. 새 맵에서 평균 행동으로 돈다."""
    E = Duo(n, maps, seed=seed, modes=modes)
    alive = torch.ones(n, dtype=torch.bool, device=E.dev); out = {}
    keep = lambda k, v, m: out.setdefault(k, torch.zeros(n, device=E.dev)).masked_scatter_(m, v.float()[m])
    for _ in range(int(T_MAX / (DT * SUB)) + 2):
        a = net.dist(E.obs()).mean if policy is None else policy(E)
        r, d, i = E.step(a)
        m = d & alive
        if m.any():
            for k, v in dict(**E.stat, ok=i['ok'], cb=i['cb'], cs=i['cs'], t=E.t, people=E.found[:, 2:4].all(1), bomb=E.found[:, 4]).items(): keep(k, v, m)
        alive &= ~d
        E.reset(d)
        if not alive.any(): break
    ok = out['ok'] > 0
    med = lambda v: float(v.median()) if len(v) else float('nan')
    return dict(success=float(ok.float().mean()), time=med(out['t'][ok]), time_all=float(out['t'].mean()), t_big=med(out['t_big'][out['t_big'] > 0]), t_find=med(out['t_find'][out['t_find'] > 0]),
                floor_big=float(out['cb'].mean()), floor_small=float(out['cs'].mean()), people=float(out['people'].mean()), bomb=float(out['bomb'].mean()),
                idle=float(out['idle_t'].sum() / out['big_t'].sum()), same=float(out['same'].sum() / out['big_t'].sum()), back_open=float(out['back'].sum() / out['big_t'].sum()),
                expose_s=float(out['exp'].mean()), cover=float((out['cov_t'].sum() / out['mov_t'].sum())), entry_gap_s=float(out['gap_t'].mean()),
                guard=float(out['watch'].sum() / out['guard_t'].sum().clamp(min=1e-6)), hit_eps=float((out['hit'] > 0).float().mean()),
                close_s=float(out['near'].mean()), min_gap=float(out['min_gap'].quantile(.05)), stop_s=float(out['stop'].mean() * .5)), out


def train(make_env):
    P = argparse.ArgumentParser(); P.add_argument('--name', default='main'); P.add_argument('--iters', type=int, default=600); P.add_argument('--seed', type=int, default=0)
    P.add_argument('--envs', type=int, default=2048); P.add_argument('--init', default=''); P.add_argument('--every', type=int, default=25)
    a = P.parse_args(); D = f'{HERE}/runs/{a.name}'; os.makedirs(D, exist_ok=True); torch.manual_seed(a.seed)
    T, NB, EP, GAM, LAM = 32, 8, 4, .99, .95
    env = make_env(a.envs, a.seed); evm = make_maps(128, 77)      # 평가 맵은 학습에 쓰지 않는다
    o = env.obs(); no = o.shape[-1]; net = Net(no).cuda()
    if a.init: net.load_state_dict(torch.load(a.init, weights_only=True))
    opt = torch.optim.Adam(net.parameters(), 1e-4 if a.init else 3e-4); lr = 1e-4 if a.init else 3e-4; best = -9; it0 = 0; log = open(f'{D}/log.jsonl', 'a'); t0 = time.time()
    if os.path.exists(f'{D}/state.pt'):            # 끊겼으면 마지막 저장부터 잇는다
        z = torch.load(f'{D}/state.pt', weights_only=True); net.load_state_dict(z['net']); opt.load_state_dict(z['opt'])
        it0, lr, best = z['it'] + 1, z['lr'], z['best']; print(f'이어서 시작: {it0}', flush=True); torch.manual_seed(a.seed + it0)
    json.dump(dict(phys={k: v for k, v in PHYS.items()}, reward=REWARD, args=vars(a)), open(f'{D}/config.json', 'w'), indent=1)
    for it in range(it0, a.iters + 1):
        B = {k: [] for k in 'oalrdv'}; done_n = ok_n = hit_n = 0
        with torch.no_grad():
            for _ in range(T):
                net.update_norm(o) if it < 200 and not a.init else None      # 이어서 학습할 때는 입력 기준을 바꾸지 않는다
                d = net.dist(o); act = d.sample(); v = net.value(o)
                r, dn, info = env.step(act)
                for k, x in zip('oalrdv', (o, act, d.log_prob(act).sum(-1), r, dn, v)): B[k].append(x)
                done_n += int(dn.sum()); ok_n += int(info['ok'].sum()); hit_n += int((env.stat['hit'][dn] > 0).sum())
                env.reset(dn); o = env.obs()
            last = net.value(o); adv = torch.zeros_like(last); B = {k: torch.stack(v) for k, v in B.items()}; A = torch.zeros_like(B['v'])
            for t in reversed(range(T)):
                nx = last if t == T - 1 else B['v'][t + 1]; nd = 1 - B['d'][t].float()[:, None]
                adv = B['r'][t] + GAM * nx * nd - B['v'][t] + GAM * LAM * nd * adv; A[t] = adv
            ret = A + B['v']; An = (A - A.mean()) / (A.std() + 1e-8)
        N = T * a.envs; fo, fa, fl, fA, fr, fv = (x.reshape(N, *x.shape[2:]) for x in (B['o'], B['a'], B['l'], An, ret, B['v']))
        for _ in range(EP):
            for j in torch.randperm(N, device='cuda').chunk(NB):
                d = net.dist(fo[j]); lp = d.log_prob(fa[j]).sum(-1); ra = (lp - fl[j]).exp()
                lpi = -torch.minimum(ra * fA[j], ra.clamp(.8, 1.2) * fA[j]).mean()
                v = net.value(fo[j]); lv = torch.maximum((v - fr[j]) ** 2, (fv[j] + (v - fv[j]).clamp(-.5, .5) - fr[j]) ** 2).mean()
                loss = lpi + .5 * lv - .003 * d.entropy().sum(-1).mean()
                opt.zero_grad(); loss.backward(); nn.utils.clip_grad_norm_(net.parameters(), 1.); opt.step()
                kl = float((fl[j] - lp).mean().detach())
        lr = max(2e-5, lr / 1.3) if kl > .02 else min(1e-3, lr * 1.15) if kl < .005 else lr
        for g in opt.param_groups: g['lr'] = lr
        rec = dict(it=it, min=round((time.time() - t0) / 60, 2), rew=float(B['r'].mean()), ok=ok_n / max(1, done_n), hit=hit_n / max(1, done_n), n=done_n, std=float(net.logstd.exp().mean()), kl=kl, lr=lr)
        if it % a.every == 0 and it:
            rec['eval'], _ = evaluate(net, evm)
            q = rec['eval']['success'] - rec['eval']['time_all'] / T_MAX * .5 - rec['eval']['hit_eps']
            torch.save(net.state_dict(), f'{D}/last.pt')
            if q > best: best = q; torch.save(net.state_dict(), f'{D}/best.pt')
        if it % 10 == 0:
            torch.save(dict(net=net.state_dict(), opt=opt.state_dict(), it=it, lr=lr, best=best), f'{D}/state.tmp'); os.replace(f'{D}/state.tmp', f'{D}/state.pt')
        log.write(json.dumps(rec) + '\n'); log.flush()
        if it % 5 == 0: print(json.dumps(rec), flush=True)


if __name__ == '__main__':
    train(lambda n, seed: Duo(n, make_maps(768, 1000 + seed), seed=seed))
