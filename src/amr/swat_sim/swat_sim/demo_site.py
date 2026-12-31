"""실제 시연장 (안쪽 5.5 x 3.6 m). 실제시연장맵.usd 의 충돌체에서 읽은 벽 위치. 원점은 앞쪽 왼쪽 안쪽 모서리.

벽 위치는 사진에서 읽은 값이라 몇 cm 다를 수 있다. 줄자로 재면 PANELS 를 고치고 make_map 을 다시 돌린다.
"""
import numpy as np

from .floors import Floor

SIZE = (5.5, 3.6)
T = .006                                    # 판 두께의 절반(충돌체 12 mm)
# 판: 이름 -> (x0, y0, x1, y1) 판의 가운데 선
PANELS = {
    'in_long': (1.45, 0., 1.45, 2.59), 'in_wing': (.93, 2.59, 1.45, 2.59), 'in_part': (0., 1.695, .57, 1.695),
    'desk': (2.54, 0., 2.54, .59), 'cor_long': (3.69, 1.37, 3.69, 3.6), 'cor_stub': (3.69, 0., 3.69, .23), 'cor_end': (4.98, 3., 5.5, 3.)}
# 판 네 장으로 막은 상자. 안쪽은 못 들어가므로 통째로 막힌 것으로 둔다
BLOCKS = {'pillar': (2.48, 1.66, 2.87, 2.29), 'safe': (1.08, .44, 1.45, .82), 'panel': (3.69, 1.96, 4.08, 2.39), 'eps': (4.89, 0., 5.5, .59)}
# 사건 뒤에 놓이는 것. 팀이 정한 배치(2026-12-30), 자리와 크기는 눈대중: (이름표, x, y, 한 변 길이)
# 큰 방: 박스, 폭탄처럼 보이지만 아닌 가방.  작은 방 맨 안쪽: 테러범, 인질. 작은 방 중간 가림막 바로 뒤: 진짜 폭탄
TARGETS = [('box', 3.42, 3.33, .25), ('bag', 1.78, .30, .2), ('terrorist', .22, .24, .15), ('hostage', .66, .24, .15), ('bomb', .25, 1.50, .2)]


def floor(after_event=False, taped=False, wall_error=0.):
    """wall_error: 실제 벽이 맵과 이만큼까지 어긋난 현장을 흉내 낸다(시험용)."""
    g = np.random.default_rng(7)
    move = lambda b: tuple(np.asarray(b) + np.tile(g.uniform(-wall_error, wall_error, 2), 2)) if wall_error else b
    walls = [(a - T, b - T, c + T, d + T) for a, b, c, d in map(move, list(PANELS.values()) + list(BLOCKS.values()))]
    square = lambda x, y, s: (x - s / 2, y - s / 2, x + s / 2, y + s / 2)
    boxes = [square(x, y, s) for label, x, y, s in TARGETS if after_event and (taped or label != 'transparent_box')]
    clear = [square(x, y, s) for label, x, y, s in TARGETS if after_event and label == 'transparent_box']
    f = Floor(*SIZE, walls, boxes, None)
    f.solid_body = Floor(*SIZE, walls, boxes + clear, None)
    return f
