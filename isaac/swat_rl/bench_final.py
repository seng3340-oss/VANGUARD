"""아이작심에서 (1) 실측과 같은 주행 시험 (2) 배운 신경망으로 임무 (3) 속도와 메모리. python bench.py 판수 [정책.pt]"""
import sys, time, json
N = int(sys.argv[1]); t0 = time.time()
from isaacsim import SimulationApp
app = SimulationApp({'headless': True, 'renderer': 'MinimalRendering', 'disable_viewport_updates': True})
def say(*a): print('>>', *a, flush=True)
import traceback
try:
    from isaac_env import *
    say(f'켜짐 {time.time() - t0:.0f}s'); t = time.time()
    E = IsaacDuo(N, make_maps(min(N, 128), 77, wide=0.), seed=1, modes=(1., 0., 0., 0.)); say(f'{N}판 만들기 {time.time() - t:.0f}s, 관절', E.rob.dof_names, '로봇', E.rob.count)
    P = 'none'
    real = {('straight', .26): (.646, .060), ('spin', 1.): (2.512, .165), ('straight', .13): (.316, .021)}
    for (kind, c), (rt, rs) in real.items():
        # 넓은 복도 안: 서로 떨어진 자리에서 왼쪽 벽을 등지고 위로
        E.x[:, 0], E.x[:, 1] = torch.tensor([4.6, .9, math.pi / 2], device=E.dev), torch.tensor([4.6, 1.9, math.pi / 2], device=E.dev)
        E.v[:], E.w[:], E.cmd[:], E.ap[:], E.hold[:] = 0, 0, 0, 0, 0; E.sg[:], E.tg[:] = 1, 1; E.place(E.e)
        for _ in range(3): E.move(None)
        x0 = E.x.clone(); at = None; ang = torch.zeros(N, 2, device=E.dev); last = E.x[..., 2].clone(); zs = []
        for k in range(80):
            E.cmd = torch.roll(E.cmd, 1, 1); E.cmd[:, 0] = 0.; E.cmd[:, 0, :, 0 if kind == 'straight' else 1] = c if k < 50 else 0.
            E.drive(E.cmd.transpose(1, 2).gather(2, E.dl[..., None, None].expand(-1, -1, 1, 2))[:, :, 0]); E.move(None)
            ang += wrap(E.x[..., 2] - last); last = E.x[..., 2].clone(); zs.append(E.z.abs().max())
            pos = (E.x[..., :2] - x0[..., :2]).norm(dim=-1) if kind == 'straight' else ang.abs()
            if k == 49: at = pos.clone()
        say(f'{kind} {c}: 총 실측 {rt:.3f} 아이작심 {float(pos.median()):.3f} ({float(pos.min()):.3f}~{float(pos.max()):.3f}), 멈춤 뒤 실측 {rs:.3f} 아이작심 {float((pos - at).median()):.3f}, 옆으로/제자리 밀림 {float((E.x[..., 0] - x0[..., 0]).abs().median()):.3f}, 높이 최대 {float(max(zs)):.3f}')
    E.reset(torch.ones(N, dtype=torch.bool, device=E.dev))
    if len(sys.argv) > 2:
        from ppo import Net
        net = Net(E.obs().shape[-1]).cuda(); net.load_state_dict(torch.load(sys.argv[2], weights_only=True))
    act = (lambda: net.dist(E.obs()).mean) if len(sys.argv) > 2 else (lambda: torch.randn(N, 2, 5, device=E.dev))
    alive = torch.ones(N, dtype=torch.bool, device=E.dev); okn = 0; T = []; hits = 0; torch.cuda.synchronize(); t = time.time(); K = 0
    with torch.no_grad():
        for _ in range(362):
            r, d, i = E.step(act()); K += 1; m = d & alive
            okn += int((i['ok'] & m).sum()); T += E.t[m & i['ok']].tolist(); hits += int((E.stat['hit'][m] > 0).sum()); alive &= ~d; E.reset(d)
            if not alive.any() or time.time() - t > 240: break
    dt = time.time() - t; T = sorted(T)
    say(f'임무: 끝난 {N - int(alive.sum())}/{N}판, 성공 {okn}, 시간 중앙값 {T[len(T) // 2] if T else -1}, 닿은 판 {hits}')
    say(f'속도: 결정 {K}번 {dt:.1f}s = 초당 {K * N / dt:.0f} 판-결정 (가벼운 시뮬 학습은 2048판 약 4000~20000)')
    f, tot = torch.cuda.mem_get_info(); say(f'그래픽 메모리 {(tot - f) / 2**30:.2f}/{tot / 2**30:.2f} GB (다른 프로그램 포함)')
except Exception: traceback.print_exc(); say('실패')
sys.stdout.flush(); app.close()
