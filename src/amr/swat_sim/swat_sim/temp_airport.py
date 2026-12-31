"""임시 공항 맵(14 x 10 m)의 벽, 기둥, 사건 뒤에 놓이는 물건."""
from .floors import Floor, _hwall, _vwall

# 사건이 난 뒤에 놓이는 것: (이름표, x, y, 한 변 길이). 기존 맵에는 없다
TARGETS = [('terrorist', 13.2, 9.3, .2), ('hostage', .7, 9.3, .2), ('bomb', 7.6, 9.3, .25), ('bag', 6.3, 9.3, .3), ('bag', 13.4, 2.0, .3),
           ('box', 10.4, 6.3, .4), ('box', 5.2, 2.0, .4), ('transparent_box', 6.1, 6.2, .4)]


def floor(after_event=False, taped=False, wall_error=0.):
    w, h, y = 14., 10., 2.4
    walls = [(0, 0, w, .1), (0, h - .1, w, h), (0, 0, .1, h), (w - .1, 0, w, h)]
    walls += _hwall(y, 0, w, [2.6, 11.]) + _vwall(7., y, h, [])
    walls += _vwall(2.7, 7.2, h, [8.6], .75) + [(0, 7.15, 2.75, 7.25)] + _hwall(7.2, 11.2, w, [12.6], .75) + [(11.15, 7.15, 11.25, h)]
    pillars = [(6.9, .9), (2., 5.), (4.6, 4.9), (4.6, 7.4), (9., 4.9), (11.7, 4.9), (9.2, 7.4)]
    boxes = [(x - .2, y - .2, x + .2, y + .2) for x, y in pillars]
    square = lambda x, y, s: (x - s / 2, y - s / 2, x + s / 2, y + s / 2)
    if after_event:
        boxes += [square(x, y, s) for label, x, y, s in TARGETS if taped or label != 'transparent_box']
    f = Floor(w, h, walls, boxes, (1., 1.2, 0.))
    # 투명 박스는 라이다에는 안 보이고 몸으로는 부딪힌다
    f.solid_body = Floor(w, h, walls, boxes + [square(x, y, s) for label, x, y, s in TARGETS if after_event and label == 'transparent_box'], (1., 1.2, 0.))
    return f
