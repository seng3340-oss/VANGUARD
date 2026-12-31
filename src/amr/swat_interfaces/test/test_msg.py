import json

import pytest
from swat_interfaces.msg import Detection, Header, MapObject, MapObjects, MissionState, Stamp, TacticalStatus, TacticalTask, Target, from_json, to_json


@pytest.mark.parametrize('m', [
    TacticalTask(Header(Stamp(3, 4), 'site'), 7, TacticalTask.CROSS, 'A', 1.5, -2., .3, 100.),
    TacticalStatus(robot='robot8', state=TacticalStatus.EMPTY, ready=True, note='문 앞으로 이동', position_valid=True, map_x=2.46),
    Detection(label='bomb', confidence=.9, x=1., y=2.),
    MapObjects(objects=[MapObject(1, 2., 3., .25), MapObject(2, 0., 0., .1)]),
    MissionState(state='SWEEP', mode=2, robots=['robot8', 'robot2'], roles=['a', 'b'], targets=[Target(1, 'bag', True, 3, .8, 1., 2., 3., 4.)])])
def test_보낸_그대로_받는다(m):
    assert from_json(type(m), to_json(m)) == m


def test_정수로_적은_좌표도_받고_모르는_칸은_무시한다():
    d = json.loads(to_json(Detection(label='bag', confidence=1.)))
    d.update(x=2, y=-1, camera='oakd')
    assert from_json(Detection, json.dumps(d)).x == 2.


@pytest.mark.parametrize('change', [dict(x='1'), dict(x=None), dict(x=True), dict(label=3), dict(header=[]), dict(confidence=float('nan')), dict(x=float('inf'))])
def test_종류가_틀린_값은_거부한다(change):
    d = json.loads(to_json(Detection(label='bag')))
    d.update(change)
    with pytest.raises(ValueError):
        from_json(Detection, json.dumps(d))


@pytest.mark.parametrize('text', ['', '[]', '3', '{', '{}', '{"x": 1}'])
def test_JSON_객체가_아니거나_칸이_빠지면_거부한다(text):
    with pytest.raises(ValueError):
        from_json(Detection, text)


def test_숫자가_아닌_값은_보내지_않는다():
    with pytest.raises(ValueError):
        to_json(Detection(x=float('nan')))
