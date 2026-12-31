"""아이작심에서 이어서 학습. 예: ./train_isaac.sh isaac1 0 300 1024 시작할_신경망.pt"""
import sys, os, traceback
from isaacsim import SimulationApp
app = SimulationApp({'headless': True, 'renderer': 'MinimalRendering', 'disable_viewport_updates': True})
code = 0
try:
    import ppo
    from isaac_env import IsaacDuo
    ppo.train(lambda n, seed: IsaacDuo(n, ppo.make_maps(min(n, 256), 1000 + seed), seed=seed))
except BaseException: traceback.print_exc(); code = 1
sys.stdout.flush(); sys.stderr.flush(); os._exit(code)      # 아이작심이 오류를 삼키고 0 으로 끝나는 것을 막는다
