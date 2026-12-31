import sys
import torch
from ppo import *
n=2048
for wide in (0.,):
    maps=make_maps(128,77,wide=wide); E=Duo(n,maps,seed=5,modes=(1.,0.,0.,0.)); E.fixed=torch.arange(n,device='cuda')%128; E.reset(torch.ones(n,dtype=torch.bool,device='cuda'))
    net=Net(E.obs().shape[-1]).cuda(); net.load_state_dict(torch.load(sys.argv[1],weights_only=True))
    fin=torch.zeros(n,dtype=torch.bool,device='cuda'); ok=fin.clone()
    with torch.no_grad():
        for k in range(362):
            r,dn,i=E.step(net.dist(E.obs()).mean); ok|=dn&~fin&i['ok']; fin|=dn; E.reset(dn)
            if fin.all(): break
    f=(~ok).view(16,128).sum(0); print('물건 무작위',wide,'성공',ok.float().mean().item(),'판별 실패수(16판 중)',sorted(f.tolist(),reverse=True)[:30],'실패 0인 맵',int((f==0).sum()))
    for j in f.argsort(descending=True)[:6].tolist():
        if f[j]: print('  맵',j,int(f[j]),[[round(float(v),2) for v in o] for o in maps['objs'][j]])
