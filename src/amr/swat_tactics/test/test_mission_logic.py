"""임무 상태 머신의 분기 B01~B15. 시험 이름의 번호가 설계도, 코드 주석, 로그의 번호와 같다."""
import math
import re

import pytest

from swat_tactics.core.entry import cross_entry_pose
from swat_tactics.core.geometry import Pose, wrap
from swat_tactics.core.mission_logic import BRANCHES, JOIN_TIMEOUT, PICK_GAP, STACK_TIMEOUT, Mode, State, Status, TaskType


def go(crew, mode=None):
    crew.m.start_patrol()
    crew.step()
    assert crew.m.declare(11., 1.5)
    if mode:
        crew.mode(mode)
    return crew


def test_모드1_두_대가_따로_순찰(crew, site):
    crew.m.start_patrol()
    for _ in range(12):
        crew.step()
    tasks = {r: [h for h in crew.history if h[1] == r and h[3] == '순찰'] for r in crew.m.robots}
    assert crew.m.mode_number == 1 and all(len(t) > 3 for t in tasks.values())


def test_B01_선포_전에는_순찰_선포하면_출동(crew):
    crew.m.start_patrol()
    for _ in range(50):
        crew.step()
    assert crew.m.mode == Mode.PATROL
    crew.m.declare(11., 1.5)
    assert crew.has('[B01]') and crew.m.mode == Mode.STACK
    assert crew.m.declare(1., 1.) and crew.m.mode == Mode.STACK and crew.m.goal == (1., 1.)      # 임무 중에 또 오면 멈추지 않고 목격 위치만 바꾼다


def test_B02_목표에_가까운_큰_방부터_그_안의_작은_방_순서(crew):
    go(crew, 'REPORT')
    assert crew.m.done == ['B', 'B1', 'A', 'A1']


def test_B03_한_대만_도착하면_기다린다(crew):
    crew.answer['robot2', TaskType.GOTO] = State.RUNNING
    go(crew)
    for _ in range(100):
        crew.step()
    assert crew.m.mode == Mode.STACK and not crew.has('[B03]')


def test_B03_시간_초과면_방을_건너뛰고_보고(crew):
    crew.answer['robot2', TaskType.GOTO] = State.RUNNING
    go(crew)
    crew.run(lambda: crew.has('[B03]'), int(STACK_TIMEOUT / .2) + 20)
    assert crew.m.skipped[0] == 'B'
    crew.mode('REPORT')
    assert crew.has('못 본 방') and set(crew.m.skipped) == {'A', 'A1', 'B', 'B1'}


def test_B04_문에_가까운_로봇이_먼저(crew):
    go(crew, 'CROSS_ENTRY')
    door = crew.m.room.door
    assert crew.pose[crew.m.lead].distance(door) <= crew.pose[crew.m.follow].distance(door)
    assert crew.m.task[crew.m.follow].type == TaskType.HOLD


def test_B05_두_대가_거의_동시에_들어가되_엇갈리는_점에서_안_부딪힌다(crew):
    go(crew, 'CROSS_ENTRY')
    m, site = crew.m, crew.m.site
    crew.answer['robot1', TaskType.CROSS] = crew.answer['robot2', TaskType.CROSS] = State.RUNNING
    goal = {r: cross_entry_pose(m.room.door, m.side[r], site.tuning) for r in m.robots}
    left, near = None, 9.
    for i in range(80):                                                     # 0.1초마다, 떠난 로봇은 0.26 m/s 로 곧장 간다
        for r in m.robots:
            if m.task[r].type == TaskType.CROSS:
                p, g = crew.pose[r], goal[r]
                d = p.distance(g)
                k = min(1., .026 / d) if d > 0 else 0.
                crew.pose[r] = Pose(p.x + k * (g.x - p.x), p.y + k * (g.y - p.y), p.yaw)
        crew.step(.1)
        if left is None and m.task[m.follow].type == TaskType.CROSS:
            left = i * .1
        near = min(near, crew.pose['robot1'].distance(crew.pose['robot2']))
    assert left is not None and left < 3.5 and near > .34 + .12 and crew.has('[B05]')


def test_B05_앞_로봇이_막히면_시간이_지나_출발(crew):
    go(crew, 'CROSS_ENTRY')
    crew.answer['robot1', TaskType.CROSS] = crew.answer['robot2', TaskType.CROSS] = State.RUNNING
    crew.run(lambda: crew.has('앞 로봇이 못 나아감'), 60)


def test_B06_두_대가_엇갈린_자리에_선_뒤_수색(crew):
    go(crew, 'SWEEP')
    x = crew.m.room.door.x
    assert crew.has('[B06]') and (crew.pose['robot1'].x - x) * (crew.pose['robot2'].x - x) < 0


def test_B07_두_대가_함께_수색하고_먼저_끝난_로봇은_짝의_등_뒤를_본다(crew):
    go(crew, 'SWEEP')
    together, roles = 0, set()
    crew.sweeps['robot1', 'B'] = 2                                          # robot1 은 바로 '볼 곳 없음'
    while crew.m.mode == Mode.SWEEP:
        together += all(crew.m.task[r].type == TaskType.SWEEP_STEP for r in crew.m.robots)
        roles |= {t.role for t in crew.m.task.values()}
        crew.step()
    assert together and '짝 등 뒤 확인' in roles and crew.has('[B07]') and crew.has('[B11]')


def test_B07_자리는_한_대씩_차례로_고른다(crew):
    """짝이 고른 자리를 알고 나서 골라야 둘이 같은 곳을 보지 않는다."""
    go(crew, 'SWEEP')
    crew.answer['robot1', TaskType.SWEEP_STEP] = crew.answer['robot2', TaskType.SWEEP_STEP] = State.RUNNING
    sent = {}
    for _ in range(15):
        crew.step()
        for r in crew.m.robots:
            if crew.m.task[r].type == TaskType.SWEEP_STEP:
                sent.setdefault(r, crew.now)
    assert len(sent) == 2 and abs(sent['robot1'] - sent['robot2']) >= PICK_GAP - .01


def test_B07_테러범을_찾은_뒤에는_남는_로봇이_테러범을_지켜본다(crew):
    go(crew, 'SWEEP')
    crew.spot('robot1', 'terrorist', 9., 8.)
    crew.sweeps['robot1', 'B'] = 2
    crew.run(lambda: crew.m.task['robot1'].type == TaskType.COVER or crew.m.mode != Mode.SWEEP, 60)
    t = crew.m.task['robot1']
    assert t.role == '테러범 주시' and abs(t.x - 9.) < .1 and abs(t.y - 8.) < .1


def test_B07_자리에_거듭_못_가도_수색이_끝난다(crew):
    crew.answer['robot1', TaskType.SWEEP_STEP] = crew.answer['robot2', TaskType.SWEEP_STEP] = State.FAILED
    go(crew, 'SWEEP')
    crew.run(lambda: crew.m.mode != Mode.SWEEP, 200)
    assert crew.has('자리에 거듭 못 감')


def test_모드3_한_대만_들어가고_한_대는_문밖(crew):
    go(crew, 'SMALL_ENTRY')
    crew.step()
    m = crew.m
    assert m.mode_number == 3 and m.task[m.follow].type == TaskType.GUARD
    assert m.room.depth(crew.pose[m.lead].x, crew.pose[m.lead].y) > 0


@pytest.mark.parametrize('label', ['terrorist', 'hostage'])
def test_B08_작은_방에서_사람을_찾으면_합류(crew, label):
    go(crew, 'SMALL_ENTRY')
    crew.step()
    crew.spot(crew.m.lead, label, 13.2, 9.3)
    crew.mode('JOIN')
    crew.run(lambda: crew.m.task[crew.m.follow].type == TaskType.SWEEP_STEP, 100)
    assert crew.m.mode == Mode.JOIN and crew.m.task[crew.m.lead].type == TaskType.OBSERVE      # 한 대는 지켜보고 한 대는 사각지대
    crew.mode('SWEEP')                                                      # B09. 합류가 끝나면 남은 곳을 함께 수색
    assert crew.has('10초 넘게 지켜보고')
    crew.mode('REPORT')
    assert sum('들어와 합류' in line for line in crew.log) == 1                   # 같은 대상으로 두 번 합류하지 않는다


@pytest.mark.parametrize('label', ['bomb', 'bag'])
def test_B08_물건만_있으면_합류하지_않는다(crew, label):
    go(crew, 'SMALL_ENTRY')
    crew.step()
    crew.spot(crew.m.lead, label, 13.2, 9.3)
    crew.mode('VERIFY')
    assert not crew.has('[B08]')


def test_B08_문밖에서_보인_사람은_들어간_뒤에_합류(crew):
    go(crew, 'SMALL_STACK')
    crew.spot('robot1', 'terrorist', 13.2, 9.3)
    assert crew.m.mode == Mode.SMALL_STACK
    crew.mode('JOIN')
    assert crew.m.room.depth(crew.pose[crew.m.lead].x, crew.pose[crew.m.lead].y) > 0


def test_B08_앞_로봇이_문_앞을_비워야_짝이_들어온다(crew):
    go(crew, 'SMALL_ENTRY')
    crew.step()
    lead, follow = crew.m.lead, crew.m.follow
    crew.answer[lead, TaskType.OBSERVE] = State.RUNNING                     # 앞 로봇이 아직 문 앞에 있다
    crew.spot(lead, 'terrorist', 13.2, 9.3)
    for _ in range(20):
        crew.step()
    assert crew.m.mode == Mode.JOIN and crew.m.task[follow].type == TaskType.GUARD
    crew.pose[lead] = type(crew.pose[lead])(12.2, 8.4, 1.)
    crew.step()
    assert crew.m.task[follow].type == TaskType.SWEEP_STEP and crew.has('문 앞을 비움')


def test_B09_앞_로봇에_막혀_못_들어간_짝은_다시_찾는다(crew):
    go(crew, 'SMALL_ENTRY')
    crew.step()
    lead, follow = crew.m.lead, crew.m.follow
    crew.answer[follow, TaskType.SWEEP_STEP] = State.EMPTY                  # 앞 로봇이 길을 막아 갈 자리가 없다
    crew.spot(lead, 'terrorist', 13.2, 9.3)
    crew.mode('JOIN')
    crew.step()
    crew.pose[lead] = type(crew.pose[lead])(12.2, 8.4, 1.)                  # 문 앞은 비웠다
    crew.mode('SWEEP')
    asked = [h for h in crew.history if h[1] == follow and h[3] == '합류 수색']
    assert len(asked) >= 3 and not crew.has('가 사각지대를 봄')
    del crew.answer[follow, TaskType.SWEEP_STEP]
    crew.run(lambda: crew.m.task[follow].role == '이동 수색' and crew.m._state(follow) == State.DONE, 20)
    assert crew.m.mode == Mode.SWEEP and follow not in crew.m.empty      # 옛 '볼 곳 없음'으로 방을 끝내지 않는다


def test_B09_합류_자리에_못_가도_시간_한도에_끝난다(crew):
    go(crew, 'SMALL_ENTRY')
    crew.step()
    crew.answer['robot1', TaskType.OBSERVE] = crew.answer['robot2', TaskType.OBSERVE] = State.RUNNING
    crew.spot(crew.m.lead, 'terrorist', 13.2, 9.3)
    crew.mode('JOIN')
    crew.run(lambda: crew.m.mode != Mode.JOIN, int(JOIN_TIMEOUT / .2) + 5)
    assert crew.has('60초 한도')


def test_B10_다른_방향에서_보면_확정(crew):
    go(crew, 'SWEEP')
    crew.spot('robot1', 'bomb', 9., 8.)
    crew.mode('VERIFY')
    crew.step()
    crew.spot(crew.m.lead, 'bomb', 9., 8.)
    crew.step()
    assert crew.has('두 방향에서 확인') and crew.m.mode != Mode.VERIFY


def test_B10_이미_다른_쪽에_서_있으면_그_자리에서_본다(crew):
    go(crew, 'SWEEP')
    crew.spot('robot1', 'bomb', 9., 8.)
    crew.mode('VERIFY')
    m, t = crew.m, crew.m.target
    seen = t.directions[0]
    for side in (70, -70, 20, -20):
        p = Pose(t.x + math.cos(seen + math.radians(side)), t.y + math.sin(seen + math.radians(side)), 0.)
        m.on_status(m.lead, Status(m.task[m.lead].id, State.RUNNING, p, (p.x, p.y), crew.now))
        m._after_room()
        look = math.degrees(wrap(m.task[m.lead].yaw - seen))
        assert look == pytest.approx(side if abs(side) > 60 else math.copysign(90, side), abs=1.)


def test_B10_벽_쪽으로는_먼저_돌지_않는다(crew):
    go(crew, 'SWEEP')
    x0, y0, x1, y1 = crew.m.room.bounds
    crew.spot('robot1', 'bomb', x0 + .3, (y0 + y1) / 2)                         # 왼쪽 벽 옆
    crew.mode('VERIFY')
    m, t = crew.m, crew.m.target
    t.directions = [math.radians(-80)]                                             # 아래에서 봤다. 벽 쪽(190도)이 아니라 방 안쪽(10도)부터
    p = Pose(t.x + .1, t.y - .7, 0.)
    m.on_status(m.lead, Status(m.task[m.lead].id, State.RUNNING, p, (p.x, p.y), crew.now))
    m._after_room()
    assert math.degrees(wrap(m.task[m.lead].yaw)) == pytest.approx(10., abs=1.)


def test_B10_볼_자리가_없으면_미확정으로_보고(crew):
    crew.answer['robot1', TaskType.OBSERVE] = crew.answer['robot2', TaskType.OBSERVE] = State.FAILED
    go(crew, 'SWEEP')
    crew.spot('robot1', 'bomb', 9., 8.)
    crew.mode('REPORT')
    assert crew.has('미확정으로 보고') and not crew.m.targets.known()[0].confirmed


def test_B12_마지막에_두_대_모두_멈춘다(crew):
    go(crew, 'REPORT')
    assert crew.has('임무 끝') and all(t.type == TaskType.HOLD for t in crew.m.task.values())


def test_B13_이동_실패는_두_번_다시_해_보고_건너뛴다(crew):
    crew.answer['robot2', TaskType.GOTO] = State.FAILED
    go(crew)
    crew.run(lambda: crew.m.skipped, 50)
    assert crew.has('다시 시도 1/2') and crew.has('다시 시도 2/2') and crew.has('세 번 못 감')


def test_B13_한_대가_끊기면_둘_다_멈추고_돌아오면_이어서(crew):
    go(crew, 'SWEEP')
    crew.silent.add('robot2')
    for _ in range(25):
        crew.step()
    assert all(t.type == TaskType.HOLD for t in crew.m.task.values()) and crew.m.mode == Mode.SWEEP
    crew.silent.clear()
    crew.step(), crew.step()
    assert crew.has('하던 동작을 이어서') and TaskType.HOLD not in {t.type for t in crew.m.task.values()}
    crew.mode('REPORT')


def test_B13_정지_명령(crew):
    go(crew, 'SWEEP')
    crew.m.stop()
    crew.step()
    assert crew.m.mode == Mode.REPORT and all(t.type == TaskType.HOLD for t in crew.m.task.values())


def test_B14_맵에_없던_물체를_한_번만_등록(crew):
    go(crew, 'SWEEP')
    for _ in range(3):
        crew.m.on_new_objects([(1, 9.5, 6., .4)])
    assert sum('[B14]' in line for line in crew.log) == 1


@pytest.mark.parametrize('label, rule', [('box', '돌아감'), ('bomb', '두 방향'), ('bag', '두 방향'), ('terrorist', '위치 보고')])
def test_B15_카메라_탐지로_종류를_붙인다(crew, label, rule):
    go(crew, 'SWEEP')
    crew.m.on_new_objects([(1, 9.5, 6., .4)])
    crew.spot('robot1', label, 9.7, 6.1)
    crew.step()
    assert crew.m.objects[1].label == label and any('[B15]' in line and rule in line for line in crew.log)


def test_B15_종류를_모르면_가서_보고_그래도_모르면_모름으로_보고(crew):
    go(crew, 'SWEEP')
    crew.m.on_new_objects([(1, 9.5, 6., .4)])
    crew.mode('VERIFY')
    assert crew.m.task[crew.m.lead].type == TaskType.OBSERVE
    crew.mode('REPORT')
    assert crew.has('모름으로 보고') and crew.has('종류 모름 1')


def test_B15_종류를_모르는_물체는_네_방향에서_본_뒤에_포기한다(crew):
    """가상 시험에서 가림막 뒤 폭탄을 두 번만 보고 놓친 문제."""
    go(crew, 'SWEEP')
    crew.m.on_new_objects([(1, 9.5, 6., .4)])
    crew.mode('VERIFY')
    crew.mode('REPORT')
    assert len(crew.m.tried) == 4


def test_B15_가서_보니_박스면_다음으로(crew):
    go(crew, 'SWEEP')
    crew.m.on_new_objects([(1, 9.5, 6., .4)])
    crew.mode('VERIFY')
    crew.spot('robot1', 'box', 9.5, 6.)
    crew.step()
    assert crew.m.mode != Mode.VERIFY and not crew.has('모름으로 보고')


def test_B14_확인하러_갔더니_없어졌으면_목록에서_뺀다(crew):
    go(crew, 'SWEEP')
    crew.m.on_new_objects([(1, 9.5, 6., .4)])
    crew.mode('VERIFY')
    crew.m.on_new_objects([])
    crew.m.now += 4.
    crew.m.on_new_objects([])
    crew.mode('REPORT')
    assert crew.has('다시 보니 없음') and not crew.m.objects


def test_늦게_온_이전_동작의_답은_무시(crew):
    go(crew, 'SWEEP')
    r = 'robot1'
    crew.answer[r, TaskType.SWEEP_STEP] = State.RUNNING
    crew.run(lambda: crew.m.task[r].type == TaskType.SWEEP_STEP, 20)
    crew.m.on_status(r, Status(crew.m.task[r].id - 1, State.DONE, crew.pose[r], (0, 0), crew.now))
    assert crew.m._state(r) == State.RUNNING


def test_로그의_분기_번호는_모두_표에_있다(crew):
    go(crew, 'SMALL_ENTRY')
    crew.step()
    crew.spot(crew.m.lead, 'terrorist', 13.2, 9.3)
    crew.mode('REPORT')
    used = {b for line in crew.log for b in re.findall(r'\[(B\d\d)\]', line)}
    assert used <= set(BRANCHES) and {'B01', 'B02', 'B03', 'B04', 'B05', 'B06', 'B07', 'B08', 'B09', 'B11', 'B12'} <= used


def test_큰_방에서_작은_방으로_갈_때는_둘이_함께_움직인다(crew):
    go(crew, 'SMALL_STACK')
    assert not any('나갈 차례' in t.role for t in crew.m.task.values())


def test_B15_테러범_옆의_폭탄을_테러범으로_넘기지_않는다(crew):
    """시연장 시험에서 폭탄을 놓친 문제. 탐지 하나는 물체 하나에만 붙고, 남은 물체는 가서 확인한다."""
    go(crew, 'SWEEP')
    crew.m.on_new_objects([(1, 9.5, 6., .2), (2, 9.5, 6.45, .3)])
    crew.spot('robot1', 'terrorist', 9.5, 6.)
    crew.step()
    assert crew.m.objects[1].label == 'terrorist' and not crew.m.objects[2].confirmed
    crew.mode('VERIFY')
    crew.spot('robot1', 'bomb', 9.5, 6.45)
    crew.step()
    assert crew.m.objects[2].label == 'bomb'


def test_B15_사람보다_큰_덩어리는_한_번_더_본다(crew):
    go(crew, 'SWEEP')
    crew.m.on_new_objects([(1, 9.5, 6.2, .7)])
    crew.spot('robot1', 'terrorist', 9.5, 6.)
    crew.mode('VERIFY')
    assert not crew.m.objects[1].confirmed
    crew.mode('REPORT')
    assert crew.m.objects[1].label == 'terrorist' and not crew.has('종류 모름') and not crew.has('모름으로 보고')


def test_B15_덩어리가_둘로_나뉘면_이름이_제자리로_간다(crew):
    """인질과 테러범이 한 덩어리였다가 나뉘며 번호가 바뀌어도 '모르는 물체'가 헛되이 남지 않는다."""
    go(crew, 'SWEEP')
    crew.m.on_new_objects([(1, 9.5, 6., .2)])
    crew.spot('robot1', 'hostage', 9.5, 6.)
    crew.step()
    crew.m.on_new_objects([(1, 9.95, 6., .2), (2, 9.5, 6., .2)])
    crew.spot('robot1', 'terrorist', 9.95, 6.)
    crew.step()
    assert crew.m.objects[1].label == 'terrorist' and crew.m.objects[2].label == 'hostage'


def test_1단계_복도를_확인하고_선포를_기다리지_않고_큰_방으로_이어진다(site):
    from conftest import Crew
    from swat_tactics.core.site import Room
    site.corridor = Room('복도', 'corridor', (0., 0., 14., 2.4), site.rooms[next(iter(site.rooms))].door, 0.)
    crew = Crew(site)
    for r in crew.m.robots:                                                    # 켜진 뒤 아직 아무 동작도 받지 않은 로봇은 '진행 중'으로 답한다
        crew.answer[r, TaskType.HOLD] = State.RUNNING
    crew.step()
    assert crew.m.declare(11., 1.5) and crew.m.mode == Mode.CORRIDOR and crew.m.mode_number == 1
    assert crew.m.declare(1., 1.) and crew.m.mode == Mode.CORRIDOR
    for _ in range(100):
        crew.step()
        if crew.m.mode != Mode.CORRIDOR:
            break
    assert crew.m.mode == Mode.STACK and '복도' in crew.m.done                    # 선포를 다시 부르지 않았다
    looked = {h[1] for h in crew.history if h[0] == 'CORRIDOR' and h[2] == TaskType.SWEEP_STEP}
    assert looked == set(crew.m.robots)                                        # 두 대가 함께 본다


def test_B02_작은_방은_문턱에서_차례로_보고_들어가며_짝은_자리를_지킨다(site):
    """실물 v13b: 짝이 들어간 뒤 코너로 옮기느라 5초 동안 방을 등졌고, 앞 로봇은 가까운 왼쪽 구석을 나중에 봤다."""
    from conftest import Crew
    from swat_tactics.core.entry import offset
    for r in (r for r in site.rooms.values() if r.kind == 'small'):
        at = lambda f, l, a: Pose(*offset(r.door, f, l), wrap(r.door.yaw + a))
        r.stack = at(-.4, .55, -.6), at(-1.1, .1, 0.)
        r.guard, r.entry = r.stack[0], (at(-.15, 0., -.6), at(-.15, 0., .7), at(.9, .3, 2.))
    crew = Crew(site)
    go(crew, 'SMALL_ENTRY')
    m, room, seen, stood = crew.m, crew.m.room, [], set()
    for _ in range(300):
        if m.mode != Mode.SMALL_ENTRY or m.task[m.lead].type == TaskType.SWEEP_STEP:
            break
        t, g = m.task[m.lead], m.task[m.follow]
        if (t.x, t.y, t.yaw) not in seen:
            seen.append((t.x, t.y, t.yaw))
        stood.add((g.type, g.x, g.y))
        crew.step()
    assert seen == [(p.x, p.y, p.yaw) for p in room.entry]
    assert stood == {(TaskType.GUARD, room.guard.x, room.guard.y)}


def test_B02_앞_로봇이_안쪽으로_가는_대로_짝이_뒤따라_들어와_엄호한다(site):
    from conftest import Crew
    from swat_tactics.core.entry import offset
    for r in (r for r in site.rooms.values() if r.kind == 'small'):
        r.cover = (Pose(*offset(r.door, .2, 0.), r.door.yaw), Pose(*offset(r.door, .9, 0.), r.door.yaw))
    crew = Crew(site)
    go(crew, 'SMALL_ENTRY')
    m = crew.m
    (a, b), lead = m.room.cover, m.lead
    at = lambda: (m.task[m.follow].x, m.task[m.follow].y)
    crew.answer[lead, TaskType.SWEEP_STEP] = State.RUNNING
    crew.run(lambda: m.task[lead].type == TaskType.SWEEP_STEP, 100)
    crew.pose[lead] = a
    crew.step()
    assert at() not in ((a.x, a.y), (b.x, b.y))                                 # 앞 로봇이 아직 통로에 있으면 밖에서 지킨다
    crew.pose[lead] = b
    crew.step(), crew.step(), crew.step()
    assert at() == (a.x, a.y)                                                   # 입구가 비면 입구까지
    crew.pose[lead] = Pose(*offset(m.room.door, 2., 0.), 0.)
    crew.step(), crew.step(), crew.step()
    assert m.mode == Mode.SMALL_ENTRY and m.task[m.follow].type == TaskType.GUARD and at() == (a.x, a.y)      # 사람이 없으면 입구에 남는다


def test_B02_폭탄이면_입구까지만_사람이면_안쪽까지(site):
    """01-02 형님 규칙: 폭탄이면 짝은 1차문까지 와서 봐 주고, 인질이나 테러범이면 앞 로봇이 들어간 곳까지 들어간다."""
    from conftest import Crew
    from swat_tactics.core.entry import offset
    for r in (r for r in site.rooms.values() if r.kind == 'small'):
        r.cover = (Pose(*offset(r.door, .2, 0.), r.door.yaw), Pose(*offset(r.door, .9, 0.), r.door.yaw))
    crew = Crew(site)
    go(crew, 'SMALL_ENTRY')
    m = crew.m
    (a, b), lead = m.room.cover, m.lead
    at = lambda: (m.task[m.follow].x, m.task[m.follow].y)
    crew.answer[lead, TaskType.SWEEP_STEP] = crew.answer[lead, TaskType.CROSS] = crew.answer[lead, TaskType.GOTO] = State.RUNNING
    crew.step()
    crew.pose[lead] = Pose(*offset(m.room.door, 2., 0.), 0.)
    crew.spot(lead, 'bomb', 13.2, 9.3)
    for _ in range(10):
        crew.step()
    assert m.mode == Mode.SMALL_ENTRY and at() == (a.x, a.y)
    crew.spot(lead, 'hostage', 13.2, 8.7)
    for _ in range(5):
        crew.step()
    assert m.mode == Mode.JOIN and (at() == (b.x, b.y) or m.task[m.follow].type == TaskType.SWEEP_STEP)


def test_B09_짝이_뒤따라_들어와_있으면_오래_안_기다린다(site):
    """가상 v15: 앞 로봇이 좁은 목에서 사람을 지켜보느라 짝이 문밖에서 15초를 다 기다린 뒤에야 들어왔다."""
    from conftest import Crew
    from swat_tactics.core.entry import offset
    for r in (r for r in site.rooms.values() if r.kind == 'small'):
        r.cover = (Pose(*offset(r.door, .2, 0.), r.door.yaw),)
    crew = Crew(site)
    go(crew, 'SMALL_ENTRY')
    crew.step()
    m = crew.m
    m.looks = []
    crew.answer[m.lead, TaskType.OBSERVE] = State.DONE
    crew.spot(m.lead, 'terrorist', 13.2, 9.3)
    crew.mode('JOIN')
    crew.pose[m.lead] = Pose(*offset(m.room.door, 1., 0.), 0.)
    start = m.now
    crew.mode('SWEEP')
    assert crew.has('들어와 등 뒤와 안쪽을 봐 줌') and m.now - start < 13.


def test_B13_한_대가_잠깐_위치를_못_읽어도_짝은_계속한다(crew):
    """실물 v14: 복도에서 한 대가 잠깐 준비 안 됨이 될 때마다 두 대가 함께 서서 32초 걸리던 복도가 67초 걸렸다."""
    go(crew, 'SWEEP')
    m = crew.m
    r = m.robots[0]
    ok = m.status[r]
    m.on_status(r, Status(ok.task_id, ok.state, Pose(0., 0., 0.), (0., 0.), m.now, False))
    assert not m._status_lost() and m._pose(r).distance(ok.pose) < .01            # 마지막 위치를 그대로 쓴다
    m.now += 3.5
    m.on_status(r, Status(ok.task_id, ok.state, Pose(0., 0., 0.), (0., 0.), m.now, False))
    assert m._status_lost()


def test_마지막_목격_위치가_방_안이면_수색에_함께_보낸다(crew):
    crew.m.start_patrol()
    room = crew.m.site.rooms['B']
    seen = ((room.bounds[0] + room.bounds[2]) / 2, (room.bounds[1] + room.bounds[3]) / 2)
    crew.m.declare(*seen)
    for _ in range(600):
        crew.step()
        if any(t.type == TaskType.SWEEP_STEP for t in crew.m.task.values()):
            break
    t = next(t for t in crew.m.task.values() if t.type == TaskType.SWEEP_STEP)
    assert (t.x, t.y) == seen


def test_인지가_연결되지_않으면_새_물체를_가서_보지_않고_모름으로_보고한다(crew):
    from swat_tactics.core.target_registry import NewObject
    m = crew.m
    m.eyes = False
    go(crew, 'SWEEP')
    x0, y0, x1, y1 = m.room.bounds
    m.objects[1] = NewObject(1, (x0 + x1) / 2, (y0 + y1) / 2, .3)
    m._after_room()
    assert m.mode != Mode.VERIFY and m.objects[1].gave_up and not m.objects[1].confirmed
    assert crew.has('객체 인지가 연결되지 않아')


def test_로봇이_지나간_자리의_새_물체는_잘못_본_것으로_친다(crew):
    go(crew, 'STACK')
    for _ in range(20):
        crew.step()
    m = crew.m
    (x, y), far = m.trail[-1], (m.trail[-1][0], m.trail[-1][1] + 3.)
    m.on_new_objects([(1, x, y, .2), (2, *far, .2)])
    assert list(m.objects) == [2]


def test_인지_모델의_이름과_기준을_받아들인다(crew):
    go(crew, 'SWEEP')
    x0, y0, x1, y1 = crew.m.room.bounds
    for i, name in enumerate(('hazard', 'box', 'gun', '처음_보는_이름')):
        for _ in range(3):
            crew.m.on_detection('robot1', name, .36, x0 + 1 + i, y0 + 1)
    assert {t.label for t in crew.m.targets.known()} == {'bag', 'box', 'gun', '처음_보는_이름'}
    for _ in range(50):
        crew.step()


def test_새_물체가_잠깐_안_보여도_목록에서_빼지_않는다(crew):
    go(crew, 'SWEEP')
    m, (x0, y0, x1, y1) = crew.m, crew.m.room.bounds
    thing = (1, x1 - .3, y1 - .3, .2)
    m.on_new_objects([thing])
    m.on_new_objects([])
    assert 1 in m.objects
    m.on_new_objects([thing])
    m.now += 4.
    m.on_new_objects([])
    assert 1 in m.objects                                                      # 다시 보였으므로 처음부터 센다
    m.now += 4.
    m.on_new_objects([])
    assert 1 not in m.objects


def test_작은_방에서_사람이_비치면_먼저_멈춰서_확인한다(crew):
    m = crew.m
    go(crew, 'SMALL_ENTRY')
    for _ in range(100):
        crew.step()
        if m.room.depth(*m._xy(m.lead)) > .1:
            break
    x0, y0, x1, y1 = m.room.bounds
    m.on_detection(m.lead, 'terrorist', .6, (x0 + x1) / 2, (y0 + y1) / 2)
    crew.step()
    assert m.mode == Mode.SMALL_ENTRY and m.task[m.lead].type == TaskType.COVER
    for _ in range(2):
        m.on_detection(m.lead, 'terrorist', .6, (x0 + x1) / 2, (y0 + y1) / 2)
    crew.step()
    assert m.mode == Mode.JOIN
