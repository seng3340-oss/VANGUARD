"""무엇이 부족한지 본다: 끝내지 못한 판의 모습, 두 대가 문을 지나는 시간 차, 문밖 엄호가 가능한 자리. python diag.py best.pt"""
import sys, torch
from ppo import *
n=1024; maps=make_maps(128,77)
for noise in (False,True):
    torch.manual_seed(0)
    E=Duo(n,maps,seed=999,modes=(1.,0.,0.,0.)); net=Net(E.obs().shape[-1]).cuda(); net.load_state_dict(torch.load(sys.argv[1],weights_only=True))
    tin=torch.full((n,2),-1.,device='cuda'); fin=torch.zeros(n,dtype=torch.bool,device='cuda'); ok=fin.clone(); T=torch.zeros(n,device='cuda'); st0=E.x.clone(); hit=fin.clone()
    snap={}; gx=[];gd=[]
    with torch.no_grad():
        for k in range(362):
            d=net.dist(E.obs()); a=d.sample() if noise else d.mean
            w=(E.phase==SMALL)&~fin
            if w.any() and not noise:
                gi=1-E.point; gx.append(E.x[E.e,gi][w]); 
            hh=E.stat['hit'].clone()
            r,dn,i=E.step(a); hit|=(E.stat['hit']>0)&~fin
            c=(E.x[...,0]<DOOR[0])&(tin<0)&~fin[:,None]; tin=torch.where(c,E.t[:,None],tin)
            new=dn&~fin; ok|=new&i['ok']; T=torch.where(new,E.t,T)
            if new.any(): snap[k]=(new.nonzero()[:,0],E.x[new].clone(),E.phase[new].clone(),E.found[new].clone(),i['cb'][new],i['cs'][new],i['ok'][new])
            fin|=new; E.reset(dn)
            if fin.all(): break
    b=(tin>0).all(1); gap=(tin[:,0]-tin[:,1]).abs()[b]
    print('표본행동' if noise else '평균행동','성공',ok.float().mean().item(),'시간',T[ok].median().item(),'닿은 판',hit.float().mean().item(),'입장 차 분위',[round(gap.quantile(q).item(),1) for q in(.1,.5,.9)],'첫 입장',tin.where(tin>0,torch.tensor(999.).cuda()).amin(1).median().item())
    F=[torch.cat([s[j] for s in snap.values()]) for j in range(7)]; b=~F[6]
    print(' 실패',int(b.sum()),'단계',torch.bincount(F[2][b],minlength=3).tolist(),'찾음',F[3][b].float().mean(0).tolist(),'큰방',F[4][b].mean().item(),'작은방',F[5][b].mean().item())
    for q in b.nonzero()[:10,0]: print('  ',int(F[2][q]),[[round(v,2) for v in r] for r in F[1][q].tolist()],'cb %.2f cs %.2f'%(F[4][q],F[5][q]))
    if gx:
        g=torch.cat(gx); print(' 엄호 로봇 자리 분위 x',g[:,0].quantile(torch.tensor([.1,.5,.9]).cuda()).tolist(),'y',g[:,1].quantile(torch.tensor([.1,.5,.9]).cuda()).tolist(),'큰방문 쪽과의 각도차 중앙값',wrap(torch.atan2(.8-g[:,1],3.69-g[:,0])-g[:,2]).abs().median().item())
# 엄호 점수가 얼마까지 가능한지
E=Duo(128,maps,seed=1,modes=(1.,0.,0.,0.)); best=[]
for x in torch.arange(1.6,3.3,.1):
    for y in torch.arange(1.5,3.5,.1):
        E.mid[:]=torch.arange(128); E.x[:,1]=torch.tensor([4.6,2.5,0.]); E.x[:,0,0]=x;E.x[:,0,1]=y;E.x[:,0,2]=math.atan2(.8-y,3.69-x)
        okd=E.d_at(E.x[:,0,0],E.x[:,0,1],E.mid)>.22
        q=E.sees(E.door_pts.expand(128,-1,-1),rng_=9.,slack=0.).float().mean(-1)[:,0]*okd*(math.hypot(x-1.6,y-3.1)<1.7); best.append((q.mean().item(),round(float(x),1),round(float(y),1)))
print('엄호 좋은 자리',[(round(a,2),b,c) for a,b,c in sorted(best,reverse=True)[:8]],'0.6 넘는 자리 비율',sum(b[0]>.6 for b in best)/len(best))
