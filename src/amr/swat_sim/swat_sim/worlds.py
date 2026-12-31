"""시험할 현장 고르기. site_file 은 swat_tactics/config 의 파일 이름, goal 은 선포할 때의 목표 좌표."""
import math
from types import SimpleNamespace as World

from . import demo_site, slam_site, temp_airport as temp

# placed: 사람이 놓을 때처럼 2호는 yaml 의 출발 자세에서 몇 cm, 3도 어긋나게 둔다
WORLDS = {
    'temp': World(floor=temp.floor, targets=temp.TARGETS, site_file='temp_airport.yaml', goal=(11., 1.5),
                  start=((1., 1.2, 0.), (12.9, 1.2, math.pi)), placed=((1., 1.2, 0.), (12.84, 1.25, math.pi + math.radians(3)))),
    'demo': World(floor=demo_site.floor, targets=demo_site.TARGETS, site_file='demo_site.yaml', goal=(2.6, 1.),
                  start=((5.2, 2.31, math.pi), (5.2, 1.72, math.pi)), placed=((5.2, 2.31, math.pi), (5.16, 1.76, math.pi + math.radians(3))))}
# 같은 시연장인데 벽이 SLAM 으로 딴 실제 맵
WORLDS['swat'] = World(**{**vars(WORLDS['demo']), 'floor': slam_site.floor, 'site_file': 'swat_map_site.yaml'})
# 도면 좌표 -> 맵 좌표
for w in WORLDS.values():
    w.to_map = lambda x, y: (x, y)
WORLDS['swat'].to_map = slam_site.to_map
