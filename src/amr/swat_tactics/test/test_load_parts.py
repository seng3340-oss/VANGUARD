"""부품을 불러온 답이나 요청이 사라져도 모두 한 번씩만 켜지는지."""
from types import SimpleNamespace as S

import pytest
from swat_tactics.load_parts import load_all

PARTS = [S(node_namespace='/robot8', node_name=n) for n in ('map_server', 'amcl', 'controller_server')]


class Box:
    """가짜 컨테이너. lose 에 적힌 차례의 부르기를 잃는다: 'answer' 는 켜졌는데 답만, 'request' 는 요청째, 'late' 는 늦게 도착."""
    def __init__(self, lose, lists=()):
        self.lose, self.lists, self.on, self.late, self.n, self.asked = dict(lose), set(lists), [], [], 0, 0

    def add(self, q):
        self.on.append((len(self.on) + 1, f'{q.node_namespace}/{q.node_name}'))

    def load(self, q):
        how, self.n = self.lose.get(self.n), self.n + 1
        if how == 'request':
            return None
        if how == 'late':
            self.late.append(q)
            return None
        self.add(q)
        while self.late:                                # 늦은 요청이 다시 부른 뒤에 도착
            self.add(self.late.pop())
        return None if how == 'answer' else S(success=True, error_message='')

    def names(self):
        self.asked += 1
        if self.asked - 1 in self.lists:
            return None
        return list(self.on)

    def unload(self, number):
        self.on = [x for x in self.on if x[0] != number]


@pytest.mark.parametrize('lose, lists', [({}, ()), ({0: 'answer'}, ()), ({0: 'answer', 1: 'answer', 2: 'answer'}, (0, 1, 3)),
                                         ({0: 'request'}, ()), ({1: 'request', 2: 'answer'}, (0,)), ({0: 'late'}, ())])
def test_every_part_once(lose, lists):
    box = Box(lose, lists)
    load_all(PARTS, box.load, box.names, box.unload, lambda: False, lambda *a: None, lambda s: None)
    assert sorted(n for _, n in box.on) == ['/robot8/amcl', '/robot8/controller_server', '/robot8/map_server']


def test_stops_on_shutdown():
    box = Box({})
    load_all(PARTS, box.load, box.names, box.unload, lambda: True, lambda *a: None, lambda s: None)
    assert box.on == []
