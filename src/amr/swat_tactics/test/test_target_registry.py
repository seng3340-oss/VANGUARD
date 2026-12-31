"""탐지 모으기."""
from swat_tactics.core.target_registry import TargetRegistry


def add(reg, label, robot, n=1, at=(5., 5.), confidence=.9):
    return [reg.add(label, confidence, *at, *robot)[1] for _ in range(n)]


def test_세_번_보여야_대상():
    reg = TargetRegistry()
    assert add(reg, 'terrorist', (3., 5.), 3) == ['', '', 'found'] and reg.known()[0].confirmed


def test_신뢰도가_낮으면_버린다():
    reg = TargetRegistry()
    add(reg, 'terrorist', (3., 5.), 5, confidence=.3)
    assert not reg.targets


def test_가까운_탐지는_하나로_먼_탐지는_따로():
    reg = TargetRegistry()
    add(reg, 'hostage', (3., 5.), 3), add(reg, 'hostage', (3., 5.), 3, (5.2, 5.)), add(reg, 'hostage', (3., 5.), 3, (8., 5.))
    assert len(reg.known()) == 2


def test_폭탄과_가방은_두_방향에서_봐야_확정():
    reg = TargetRegistry()
    add(reg, 'bomb', (3., 5.), 10)
    assert not reg.known()[0].confirmed
    assert 'confirmed' in add(reg, 'bomb', (5., 3.), 1) and reg.known()[0].confirmed


def test_헷갈린_이름표는_많이_나온_쪽():
    reg = TargetRegistry()
    add(reg, 'bag', (3., 5.), 2), add(reg, 'bomb', (3., 5.), 6)
    assert len(reg.targets) == 1 and reg.targets[0].label == 'bomb'
