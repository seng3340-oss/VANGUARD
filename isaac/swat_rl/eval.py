"""저장된 신경망을 지금 맵에서 시험한다. python eval.py 경로/best.pt [판 수]"""
import sys, json, torch
from ppo import *
E = Duo(4, make_maps(4, 1)); net = Net(E.obs().shape[-1]).cuda(); net.load_state_dict(torch.load(sys.argv[1], weights_only=True))
r, _ = evaluate(net, make_maps(128, 77), n=int(sys.argv[2]) if len(sys.argv) > 2 else 1024)
print(json.dumps({k: round(v, 3) for k, v in r.items()}))
