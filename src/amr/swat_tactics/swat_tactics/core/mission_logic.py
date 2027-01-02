"""두 대의 임무를 지휘하는 상태 머신. ROS 없이 돌아가므로 단위 테스트로 모든 분기를 확인할 수 있다.

모드 1 복도        CORRIDOR (사건 선포를 받으면 여기부터. 끝나면 바로 모드 2)
모드 2 큰 방       STACK -> CROSS_ENTRY -> SWEEP -> VERIFY
모드 3 작은 방     SMALL_STACK -> SMALL_ENTRY -> (JOIN) -> SWEEP -> VERIFY
끝                 REPORT
평시 순찰(PATROL)은 이 코드의 몫이 아니라 꺼 두었다.

두 대는 함께 움직이며 서로 다른 쪽을 본다. 볼 곳이 없는 로봇은 짝의 등 뒤나 이미 찾은 테러범을 지켜본다.
비무장 정찰이다. '엄호'는 짝이 못 보는 쪽을 카메라로 비추고 알리는 것을 뜻한다.
"""
import math
from dataclasses import dataclass
from enum import Enum, IntEnum

from .entry import assign_sides, cross_entry_pose, crossing_gap, solo_entry_poses, stack_pose
from .geometry import Pose, wrap
from .target_registry import OBJECTS, PEOPLE, UNKNOWN, NewObject, TargetRegistry

JOIN_RETRY = 2.              # 합류할 때 갈 자리가 없던 짝이 다시 찾아보는 간격 s
# 설계도, 코드 주석, 실행 로그가 함께 쓰는 분기 번호
BRANCHES = {
    'B01': '테러 상황 선포: 대기 / 복도 확인부터 시작',
    'B02': '방 종류: 큰 방은 교차 진입 / 작은 방은 진입 + 문밖 경계',
    'B03': '문밖 대기: 둘 다 도착 / 시간 초과',
    'B04': '먼저 들어갈 로봇: 문에 더 가까운 로봇',
    'B05': '두 번째 로봇 출발: 엇갈리는 점에서 15 cm 가 남는 순간 / 시간 초과',
    'B06': '진입 끝: 둘 다 문을 지남, 도착한 로봇부터 수색 시작',
    'B07': '한 자리를 끝냄: 다음 자리로 / 볼 곳이 없으면 짝의 등 뒤나 테러범을 지켜봄',
    'B08': '작은 방에서 테러범이나 인질 발견: 문밖 로봇 합류',
    'B09': '합류 끝: 충분히 지켜봤고 합류한 로봇이 사각지대를 확인함 / 시간 한도',
    'B10': '위험 의심 물건: 다른 방향에서 확인 / 볼 자리 없음',
    'B11': '방 수색 끝: 두 대 모두 더 볼 곳 없음',
    'B12': '다음 방으로 / 임무 끝',
    'B13': '이상 상황: 이동 실패, 상태 끊김, 재개, 정지 명령',
    'B14': '기존 맵에 없던 물체 발견: 등록',
    'B15': '그 물체의 종류: 박스 / 폭탄, 가방 / 사람 / 모름',
}

PATROL_SPEED, TACTICAL_SPEED = 50., 100.    # 최고 0.26 m/s 의 % (SR-03: 순찰 0.13, 출동 0.26)
STACK_TIMEOUT = 120.                        # 멀리 있는 방까지 가는 시간 포함
ENTRY_TIMEOUT = 40.
FOLLOW_TIMEOUT = 8.                         # 앞 로봇이 막혀도 이 시간 뒤에는 따라 들어간다
ENTERED_DEPTH = 0.10                        # 문선을 이만큼 넘으면 '문을 지났다'고 본다 m
OBSERVE_TIME = 10.                          # 앞 로봇이 찾은 사람을 지켜보는 가장 짧은 시간 s
PICK_GAP = 0.6                              # 짝이 고른 자리를 알고 나서 고르도록 두는 간격 s
BEHIND = 0.8                                # 짝의 등 뒤 이만큼 되는 곳을 비춘다 m
STARE = '주시'                              # COVER 의 room 이 이것이면 미확인 쪽을 둘러보지 않고 그 점만 본다
BODY = 0.17                                 # 로봇 반지름 m
SLOT_NEAR = 0.35                            # 문밖 자리에서 이보다 멀면 제자리로 돌려보낸다 m
GONE_TIME = 3.                              # 새 물체가 이만큼 안 보여야 목록에서 뺀다. 라이다 비교는 잠깐씩 놓친다 s
MAX_FAILS = 3                               # 자리에 연달아 이만큼 못 가면 볼 곳이 없는 것으로 친다
JOIN_TIMEOUT = 60.
CLEAR_TIMEOUT = 15.
VERIFY_TIMEOUT = 60.
LOOK_TIME = 2.5                             # 다시 확인할 자리에 선 뒤 카메라 판정을 기다리는 시간 s
SAME_SIDE = math.radians(20)                # 다시 섰을 때 방향 차이가 이보다 작으면 같은 쪽에서 본 것
PERSON_SIZE = 0.45                          # 사람 피규어로 보인 덩어리가 이보다 크면 옆에 다른 물건이 붙어 있을 수 있다 m
NAME_RULE = {'box': '장애물로 표시하고 돌아감', 'transparent_box': '장애물로 표시하고 돌아감', 'bomb': '두 방향 확인 대상, 가까이 가지 않음',
             'bag': '두 방향 확인 대상, 가까이 가지 않음', 'terrorist': '위치 보고, 작은 방이면 합류', 'hostage': '위치 보고, 작은 방이면 합류'}
COVER_GAP, COVER_AT = 0.60, 0.35            # 앞 로봇이 뒤따라 설 자리에서 이만큼 멀어지면(몸 사이 26 cm) 짝이 그 자리로 들어간다, 이만큼 가까우면 들어와 선 것으로 본다 m
STAND_OFF = 0.7                             # 다른 방향에서 볼 때 설 수 있는 쪽인지 따지는 거리 m
STATUS_TIMEOUT = 3.                         # 로봇 상태가 이만큼 끊기면 둘 다 멈춘다 s


class Mode(Enum):
    STANDBY, PATROL, CORRIDOR, STACK, CROSS_ENTRY, SWEEP, VERIFY, SMALL_STACK, SMALL_ENTRY, JOIN, REPORT = (
        'STANDBY', 'PATROL', 'CORRIDOR', 'STACK', 'CROSS_ENTRY', 'SWEEP', 'VERIFY', 'SMALL_STACK', 'SMALL_ENTRY', 'JOIN', 'REPORT')


class TaskType(IntEnum):                    # swat_interfaces/TacticalTask 의 상수와 같은 값
    HOLD, GOTO, SWEEP_STEP, COVER, GUARD, OBSERVE, CROSS = range(7)


class State(IntEnum):                       # swat_interfaces/TacticalStatus 의 상수와 같은 값
    RUNNING, DONE, FAILED, EMPTY = range(4)


@dataclass
class Task:
    type: TaskType
    x: float = 0.
    y: float = 0.
    yaw: float = 0.
    room: str = ''
    speed: float = TACTICAL_SPEED
    role: str = ''                          # 화면과 로그에 보여 줄 역할 이름
    id: int = 0


@dataclass
class Status:
    task_id: int
    state: State
    pose: Pose
    goal: tuple
    stamp: float
    ready: bool = True


class MissionLogic:
    def __init__(self, site, log=print):
        self.site, self.log = site, log
        self.robots = list(site.start)
        self.targets = TargetRegistry(site.tuning.two_view)
        self.status = {}                    # 로봇 -> 마지막 Status
        self.ready_at = {}                  # 로봇 -> 마지막으로 준비돼 있던 때
        self.task = {r: Task(TaskType.HOLD, role='대기') for r in self.robots}
        self.next_id = 0
        self.mode, self.room = Mode.STANDBY, None
        self.since = self.now = 0.
        self.done, self.skipped, self.joined = [], [], set()
        self.objects = {}                   # 기존 맵에 없던 물체: 번호 -> NewObject
        self.goal = None                    # 테러범의 마지막 목격 위치
        self.lost = None                    # 상태가 끊겨 멈춘 로봇
        self.joined_room = False
        self.paused = {}
        self.gone = {}                      # 새 물체 번호 -> 안 보이기 시작한 시각
        self.looked, self.pause_until = set(), 0.       # 처음 비친 사람을 확인하려고 멈춰 본 대상, 멈춰 있을 시각
        self.trail = []                     # 사건 뒤 두 로봇이 지나간 자리. 여기에는 물건이 있을 수 없다
        self.eyes = True                    # 객체 인지가 연결돼 있는지. mission_manager_node 가 고쳐 준다

    # ------------------------------------------------------------ 밖에서 부르는 것
    def start_patrol(self):
        if self.mode != Mode.STANDBY:
            return False
        self.leg = {r: 0 for r in self.robots}
        self._enter(Mode.PATROL)
        for r in self.robots:
            self._patrol_next(r)
        return True

    def declare(self, x, y):
        """B01. 관제 요원의 선포. 복도를 확인한 뒤 목표에 가장 가까운 큰 방으로 바로 이어서 들어간다."""
        if self.mode == Mode.REPORT:
            return False
        self.goal = (x, y)
        if self.mode not in (Mode.STANDBY, Mode.PATROL):                            # 임무 중에 관제가 새 목격 위치를 보냄: 멈추지 않고 다음 자리부터 그쪽을 먼저 본다
            self._decide('B01', '관제', f'새 목격 위치 ({x:.1f}, {y:.1f})', '하던 수색을 이어 가며 그쪽을 먼저 확인')
            return True
        self._decide('B01', '관제', f'테러 상황 선포, 목표 ({x:.1f}, {y:.1f})', '두 대 출동')
        if self.site.corridor:
            self.room = self.site.corridor
            self._start_sweep(Mode.CORRIDOR)
        else:
            self._next_room()
        return True

    def stop(self):
        self._decide('B13', '관제', '정지 명령', '두 대 모두 멈춤')
        self._enter(Mode.REPORT)
        self._hold_all('정지')

    def on_status(self, robot, status):
        if status.ready:
            self.ready_at[robot] = status.stamp
        elif robot in self.status:
            status.pose = self.status[robot].pose                                   # 위치를 잠깐 못 읽은 로봇은 그 자리에 서 있다. 마지막 위치를 그대로 쓴다
        self.status[robot] = status
        p = status.pose
        if status.ready and self.mode not in (Mode.STANDBY, Mode.PATROL) and all(math.hypot(p.x - x, p.y - y) > .05 for x, y in self.trail[-40:]):
            self.trail.append((p.x, p.y))

    def _driven(self, x, y, size):
        """로봇이 몸으로 지나간 자리면 True. 라이다가 짝이 서 있던 자리를 새 물체로 잘못 보는 일이 잦다."""
        return any(math.hypot(x - a, y - b) < BODY + size / 2 for a, b in self.trail)

    def on_detection(self, robot, label, confidence, x, y):
        """탐지는 언제든 들어온다. 여기서는 기록만 하고, 합류 판단은 update 에서 한다."""
        pose = self.status[robot].pose
        target, change = self.targets.add(label, confidence, x, y, pose.x, pose.y)
        if change == 'found':
            self.log(f'[발견][{robot}] {target.label} #{target.id} ({target.x:.1f}, {target.y:.1f}), 신뢰도 {target.confidence:.2f}')
        elif change == 'confirmed':
            self._decide('B10', robot, f'{target.label} #{target.id} 를 두 방향에서 확인', '확정해 보고, 가까이 가지 않음')

    def on_new_objects(self, objects):
        """B14. 라이다가 기존 맵에 없던 물체를 찾았다. objects: [(번호, x, y, 크기), ...]"""
        objects = [o for o in objects if not self._driven(*o[1:])]
        for i, x, y, size in objects:
            if i in self.objects:
                self.objects[i].x, self.objects[i].y, self.objects[i].size = x, y, size
            else:
                self.objects[i] = NewObject(i, x, y, size)
                self._decide('B14', '라이다', f'기존 맵에 없던 물체 N{i} ({x:.1f}, {y:.1f}), 크기 {size:.1f} m', '등록하고 카메라로 종류 확인')
        self.gone = {i: self.gone.get(i, self.now) for i in set(self.objects) - {o[0] for o in objects}}
        for i, since in self.gone.items():
            if not self.objects[i].confirmed and self.now - since >= GONE_TIME:           # 이름이 붙기 전에 사라졌으면 잘못 본 것이거나 옮겨진 것
                self._decide('B14', '라이다', f'N{i} 가 다시 보니 없음', '목록에서 뺌')
                del self.objects[i]

    def _name_objects(self):
        """B15. 새 물체 가까이에 카메라 탐지가 있으면 그 이름표를 붙인다.

        탐지 하나는 물체 하나에만 붙인다. 테러범 옆의 폭탄이 '테러범'으로 넘어가지 않게, 남은 물체는 가서 확인한다.
        """
        away = lambda o, t: math.hypot(t.x - o.x, t.y - o.y)
        held = {o.target: o for o in self.objects.values() if o.confirmed}
        for o in [o for o in self.objects.values() if not o.confirmed]:             # 한 덩어리가 둘로 나뉘면, 이름은 탐지 자리에 더 가까운 쪽이 갖는다
            for t in self.targets.known():
                if t.id in held and away(o, t) < min(self.site.tuning.name_radius, away(held[t.id], t)):
                    o.label, o.target = t.label, t.id
                    held[t.id].label, held[t.id].target = UNKNOWN, 0
                    held[t.id] = o
                    break
        used = set(held)
        for o in self.objects.values():
            if o.confirmed:
                continue
            near = [t for t in self.targets.known() if t.id not in used and math.hypot(t.x - o.x, t.y - o.y) < self.site.tuning.name_radius + o.size / 4]
            if not near:
                continue
            t = min(near, key=lambda t: math.hypot(t.x - o.x, t.y - o.y))
            if t.label in PEOPLE and o.size > PERSON_SIZE and len(near) < 2 and not o.gave_up:
                continue                                                            # 덩어리가 사람 하나보다 크다: 옆에 붙은 것이 있는지 더 본다
            o.label, o.target = t.label, t.id
            used.add(t.id)
            self._decide('B15', '카메라', f"N{o.id} 는 {'폭탄 또는 가방' if t.label in OBJECTS else t.label} #{t.id}", NAME_RULE.get(t.label, '위치 보고'))

    def update(self, now):
        """0.2초마다 부른다. 지금 상태에 맞는 함수 하나를 실행한다."""
        self.now = now
        if self._status_lost():
            return
        self._name_objects()
        getattr(self, '_' + self.mode.value.lower())()

    @property
    def mode_number(self):
        """화면에 보여 줄 모드 번호. 0 대기와 보고, 1 복도, 2 큰 방, 3 작은 방."""
        if self.mode == Mode.PATROL:
            return 1
        if self.mode in (Mode.STANDBY, Mode.REPORT) or self.room is None:
            return 0
        return {'corridor': 1, 'big': 2}.get(self.room.kind, 3)

    # ------------------------------------------------------------ 모드 1: 복도
    def _standby(self):
        pass

    def _corridor(self):
        """두 대가 서로 다른 미확인 쪽을 보며 함께 복도를 확인한다. 한 대가 먼저 끝나면 큰 방 문 쪽을 지킨다."""
        self._sweep()

    # ------------------------------------------------------------ 평시 순찰 (꺼 둠)

    def _patrol_next(self, robot):
        points = self.site.patrol[robot]
        p = points[self.leg[robot] % len(points)]
        self.leg[robot] += 1
        self._send(robot, Task(TaskType.GOTO, p.x, p.y, p.yaw, speed=PATROL_SPEED, role='순찰'))

    def _patrol(self):
        """두 대가 따로 자기 구역의 순찰 지점을 돈다."""
        for r in self.robots:
            if self._state(r) == State.FAILED:
                self._decide('B13', r, '순찰 지점에 가지 못함', '다음 지점으로')
            if self._state(r) != State.RUNNING:
                self._patrol_next(r)

    # ------------------------------------------------------------ 문밖 대기 (모드 2, 3 공통)
    def _start_stack(self):
        door = self.room.door
        self.side = assign_sides(door, {r: self._pose(r) for r in self.robots}, self.site.tuning, self.room.stack)
        # 작은 방에서 나올 때처럼 둘 다 좁은 문을 지나야 하면, 문에 가까운 로봇부터 한 대씩 보낸다
        inside = self.site.room_at(*self._xy(self.robots[0]))
        order = sorted(self.robots, key=lambda r: self._pose(r).distance(inside.door if inside else door))
        self.waiting = list(order)
        self.exit_room = inside if inside and inside.name not in (self.room.name, self.room.parent) else None     # 큰 방에서 그 안의 작은 방으로 갈 때는 나갈 문이 없다
        self.failed, self.returned = {r: 0 for r in self.robots}, 0
        self._release()

    def _release(self):
        """대기 자리로 보낸다. 앞 로봇이 방에서 나온 뒤 다음 로봇을 보낸다."""
        while self.waiting:
            r = self.waiting[0]
            ahead = [q for q in self.robots if q not in self.waiting]
            if ahead and self.exit_room and self.exit_room.depth(*self._xy(ahead[-1])) > -.45 and self.now - self.since < 25:
                self._send_once(r, Task(TaskType.HOLD, role='나갈 차례 기다림'))
                return
            p = stack_pose(self.room.door, self.side[r], self.site.tuning, self.room.stack)
            self._send(r, Task(TaskType.GOTO, p.x, p.y, p.yaw, role='문밖으로 이동'))
            self.waiting.pop(0)

    def _stacked(self):
        """B03. 둘 다 문밖에 섰으면 True. 한 대가 못 오면 방을 건너뛴다."""
        self._release()
        if self.waiting:
            return False
        for r in self.robots:
            if self._state(r) == State.FAILED:
                self.failed[r] += 1
                if self.failed[r] >= 3:
                    self._decide('B13', r, f'{self.room.name} 문밖 자리에 세 번 못 감', '이 방을 건너뛰고 보고에 남김')
                    self._skip_room()
                    return False
                self._decide('B13', r, '문밖 자리로 이동 실패', f'다시 시도 {self.failed[r]}/2')
                self._send(r, self.task[r])
        if self.room.guard and all(self._state(r) == State.DONE for r in self.robots):         # 짝에게 길을 비켜 주느라 문 앞으로 밀려난 로봇은 제자리로 돌려보낸 뒤에 들어간다
            for r in self.robots:
                p = stack_pose(self.room.door, self.side[r], self.site.tuning, self.room.stack)
                if self._pose(r).distance(p) > SLOT_NEAR and self.returned < 2:
                    self.returned += 1
                    self._send(r, Task(TaskType.GOTO, p.x, p.y, p.yaw, role='문밖으로 이동'))
                    return False
        if all(self._state(r) == State.DONE for r in self.robots):
            self._decide('B03', '두 대', f'{self.room.name} 문밖 양옆에 도착', '진입 준비 끝')
            return True
        if self.room.kind == 'small':                                               # 먼저 온 로봇은 문만 보고 서 있지 않고 짝의 등 뒤를 본다
            for r in self.robots:
                if self._state(r) == State.DONE and self._state(self._other(r)) == State.RUNNING:
                    self._watch_for(r)
        if self.now - self.since > STACK_TIMEOUT:
            self._decide('B03', '두 대', f'{STACK_TIMEOUT:.0f}초 안에 모이지 못함', '이 방을 건너뛰고 보고에 남김')
            self._skip_room()
        return False

    def _lead(self):
        """B04. 문에 더 가까운 로봇이 먼저 들어간다. 코너 경계 자리가 있는 작은 방은 반대: 코너의 로봇은 그대로 지키고, 문을 바로 보는 뒤 로봇이 곧게 들어간다. (앞, 뒤)"""
        door = self.room.door
        lead, follow = sorted(self.robots, key=lambda r: self._pose(r).distance(door))
        if self.room.guard:
            near = stack_pose(door, 1, self.site.tuning, self.room.stack), stack_pose(door, -1, self.site.tuning, self.room.stack)
            corner = min(near, key=lambda p: p.distance(self.room.guard))
            follow, lead = sorted(self.robots, key=lambda r: self._pose(r).distance(corner))
            self._decide('B04', lead, f'{follow} 이 문 옆 코너를 지키고 있음', '문 안으로 곧게 먼저 진입')
        else:
            self._decide('B04', lead, '문에 더 가까움', '먼저 진입')
        return lead, follow

    # ------------------------------------------------------------ 모드 2: 큰 방 교차 진입
    def _stack(self):
        if self._stacked():
            self.lead, self.follow = self._lead()
            self._enter(Mode.CROSS_ENTRY)
            p = cross_entry_pose(self.room.door, self.side[self.lead], self.site.tuning)
            self._send(self.lead, Task(TaskType.CROSS, p.x, p.y, p.yaw, role='먼저 진입'))
            self._send(self.follow, Task(TaskType.HOLD, role='진입 대기'))

    def _cross_entry(self):
        """두 대가 거의 동시에 엇갈려 들어간다. 만나는 점에서 부딪히지 않을 만큼만 뒤 로봇이 늦게 떠난다."""
        k, door = self.site.tuning, self.room.door
        if self.task[self.follow].type == TaskType.HOLD:
            goal = {r: cross_entry_pose(door, self.side[r], k) for r in self.robots}
            gap, need = crossing_gap(self._pose(self.lead), goal[self.lead], self._pose(self.follow), goal[self.follow])
            if gap >= need or self.now - self.since > FOLLOW_TIMEOUT:               # B05
                why = f'엇갈리는 점까지 {gap:.2f} m 차이, 부딪히지 않음' if gap >= need else f'{FOLLOW_TIMEOUT:.0f}초 동안 앞 로봇이 못 나아감'
                self._decide('B05', self.follow, f'{why} ({self.lead} 출발 {self.now - self.since:.1f}초 뒤)', '반대쪽으로 교차 진입')
                p = goal[self.follow]
                self._send(self.follow, Task(TaskType.CROSS, p.x, p.y, p.yaw, role='교차 진입'))
            return
        states = [self._state(r) != State.RUNNING for r in self.robots]
        inside = all(self.room.depth(*self._xy(r)) > ENTERED_DEPTH for r in self.robots)
        if all(states) or (inside and any(states)) or self.now - self.since > ENTRY_TIMEOUT:            # B06
            late = not any(states)
            why = f'진입이 {ENTRY_TIMEOUT:.0f}초를 넘음' if late else '두 대 모두 문을 지나 자기 쪽 구석을 봄'
            self._decide('B06', '두 대', why, '도착한 로봇부터 수색, 서로 다른 쪽을 봄')
            self._start_sweep()

    def _start_sweep(self, mode=Mode.SWEEP):
        """두 대가 함께 움직이는 수색. 하던 이동이 남은 로봇은 그것을 마친 뒤 시작한다."""
        self._enter(mode)
        self.empty, self.fails, self.picked = set(), {r: 0 for r in self.robots}, -PICK_GAP
        self.judged = {r: self.task[r].id for r in self.robots if self._state(r) == State.EMPTY}      # 앞 단계에서 '볼 곳 없음'이었던 것은 다시 찾게 한다. 그때는 짝이 길을 막고 있었을 수 있다

    def _sweep(self):
        """로봇마다 따로 다음 자리로 간다. 짝이 볼 곳은 room_search 가 빼므로 둘이 다른 쪽을 맡는다."""
        for r in self.robots:
            task, state = self.task[r], self._state(r)
            if task.type not in (TaskType.COVER, TaskType.HOLD) and state == State.RUNNING:
                continue                                                            # 움직이는 중
            if task.type == TaskType.SWEEP_STEP and self.judged.get(r) != task.id:
                self.judged[r] = task.id
                self._judge(r, state)                                               # B07
        if len(self.empty) == 2:                                                    # B11
            self._decide('B11', '두 대', f'{self.room.name} 에서 더 볼 곳이 없음', '방 수색 끝')
            self._finish_room()
            return
        for r in self.robots:
            if self.task[r].type not in (TaskType.COVER, TaskType.HOLD) and self._state(r) == State.RUNNING:
                continue
            if r in self.empty:
                self._watch_for(r)
            elif self.now - self.picked >= PICK_GAP:
                self.picked = self.now
                self._send(r, self._sweep_task('이동 수색'))

    def _judge(self, r, state):
        """B07. 한 자리의 결과를 보고 다음에 할 일을 정한다."""
        self.fails[r] = self.fails[r] + 1 if state == State.FAILED else 0
        if state == State.EMPTY or self.fails[r] >= MAX_FAILS:
            if r not in self.empty:
                what = '찾은 테러범을 지켜봄' if self._threat() else f'{self._other(r)} 의 등 뒤를 봐 줌'
                self._decide('B07', r, '더 볼 곳 없음' if state == State.EMPTY else '자리에 거듭 못 감', what)
            self.empty.add(r)
            return
        if state == State.DONE:
            self.empty.clear()                                                      # 짝이 비켜서 새로 갈 수 있게 된 곳이 있는지 다시 본다
        self._decide('B07', r, '한 자리 확인 끝' if state == State.DONE else '그 자리에 못 감', '짝이 안 보는 쪽으로 이동')

    def _threat(self):
        """이 방에서 찾은 테러범. 여럿이면 먼저 찾은 쪽."""
        return next((t for t in self.targets.known(('terrorist',)) if self.room.contains(t.x, t.y)), None)

    def _watch_for(self, r):
        """볼 곳이 없는 로봇의 일: 찾은 테러범을 지켜보고, 없으면 짝의 등 뒤를 비춘다."""
        threat, p = self._threat(), self._pose(self._other(r))
        x, y = (threat.x, threat.y) if threat else (p.x - BEHIND * math.cos(p.yaw), p.y - BEHIND * math.sin(p.yaw))
        now = self.task[r]
        if now.type != TaskType.COVER or math.hypot(now.x - x, now.y - y) > .5:
            self._send(r, Task(TaskType.COVER, x, y, role='테러범 주시' if threat else '짝 등 뒤 확인'))

    # ------------------------------------------------------------ 모드 3: 작은 방
    def _small_stack(self):
        if self._stacked():
            self.lead, self.follow = self._lead()
            self._enter(Mode.SMALL_ENTRY)
            x0, y0, x1, y1 = self.room.bounds                                       # 얕은 구석을 먼저 보고 방 안쪽을 나중에 본다. 안쪽을 봤다가 등지고 얕은 구석의 벽을 보고 다시 돌지 않게
            away = lambda p: abs(wrap(math.atan2((y0 + y1) / 2 - p.y, (x0 + x1) / 2 - p.x) - p.yaw))
            looks = solo_entry_poses(self.room.door, self.site.tuning, self.room.entry)
            self.looks = looks if self.room.entry else sorted(looks, key=away, reverse=True)
            self._next_look()
            g = stack_pose(self.room.door, self.side[self.follow], self.site.tuning, self.room.stack)
            self._send(self.follow, Task(TaskType.GUARD, g.x, g.y, g.yaw, role='문밖 경계'))
            self._decide('B02', self.follow, '작은 방은 통로가 좁음', '문밖에서 확인 안 된 문 안쪽을 지켜봄')

    def _next_look(self):
        p = self.looks.pop(0)
        first = self.room.entry or self.room.guard and self.room.depth(*self._xy(self.lead)) < 0           # 각을 쪼개는 자리들은 곧은 길로 잇는다. 길 찾기는 코너의 짝을 피해 돌아가려 한다
        self._send(self.lead, Task(TaskType.CROSS if first else TaskType.GOTO, p.x, p.y, p.yaw, role='혼자 진입'))

    def _small_entry(self):
        """한 대가 가까운 구석을 확인하고 그만큼 들어가기를 되풀이한다. 문턱에서 문 옆 구석, 들어가서 가림막 뒤, 나머지 순서. 사람을 찾으면 짝을 부른다."""
        entered = self.room.depth(*self._xy(self.lead)) > ENTERED_DEPTH
        people = [t for t in self.targets.known(PEOPLE) if t.id not in self.joined and self.room.contains(t.x, t.y)]
        if entered and people:                                                      # B08
            self._start_join(people[0])
            return
        glimpse = next((t for t in self.targets.targets if entered and not t.known and t.label in PEOPLE and t.id not in self.looked and self.room.contains(t.x, t.y)), None)
        if glimpse:                                                                 # 사람이 한두 번 비쳤다: 더 들어가지 않고 멈춰서 카메라가 알아볼 시간을 번다
            self.looked.add(glimpse.id)
            self.pause_until = self.now + LOOK_TIME
            self._decide('B08', self.lead, f'{glimpse.label} 이 비침', f'{LOOK_TIME:.1f}초 멈춰서 확인')
            self._send(self.lead, Task(TaskType.COVER, glimpse.x, glimpse.y, room=STARE, role='비친 사람 확인'))
        if self.now < self.pause_until:
            return
        self._follow_in()
        state = self._state(self.lead)
        if state == State.RUNNING:
            return
        if state == State.FAILED and not entered and not self.looks:
            self._decide('B13', self.lead, f'{self.room.name} 문을 지나지 못함', '이 방을 건너뛰고 보고에 남김')
            self._skip_room()
        elif self.looks:
            self._next_look()
        elif state == State.EMPTY:                                                  # B11
            self._decide('B11', self.lead, f'{self.room.name} 에서 더 볼 곳이 없음', '방 수색 끝')
            self._finish_room()
        else:
            self._send(self.lead, self._sweep_task('혼자 수색'))

    def _sweep_task(self, role):
        """다음 볼 자리를 고르라는 동작. 관제가 알려 준 마지막 목격 위치가 이 방 안이면 함께 보내 그쪽을 먼저 보게 한다."""
        x, y = self.goal if self.goal and self.room.contains(*self.goal) else (0., 0.)
        return Task(TaskType.SWEEP_STEP, x, y, room=self.room.name, role=role)

    def _follow_in(self):
        """B02. 짝이 앞 로봇을 따라 들어와 등 뒤와 안쪽을 본다. 문밖에서는 이미 확인한 쪽만 보인다.

        cover 의 첫 자리는 방 입구(1차문), 다음 자리는 방 안쪽이다. 입구까지는 앞 로봇이 안쪽으로 꺾어 들어가거나 폭탄이 보이면 오고,
        안쪽까지는 사람(테러범, 인질)이 있을 때만 들어간다.
        """
        lead, task, spots = self._pose(self.lead), self.task[self.follow], self.room.cover
        here = lambda label: any(self.room.contains(t.x, t.y) for t in self.targets.known(label))
        bomb, people = here(('bomb',)), here(PEOPLE)
        if task.type != TaskType.GUARD or len(self.looks) > 1 and not bomb:         # 문턱과 가림막 끝을 보는 동안에는 앞 로봇이 물러날 통로를 비워 둔다
            return
        now = next((i for i, c in enumerate(spots) if (task.x, task.y) == (c.x, c.y)), -1)
        most = len(spots) if people else 1
        clear = next((i for i, c in enumerate(spots) if lead.distance(c) <= COVER_GAP), len(spots))       # 앞 로봇이 서 있는 자리 앞까지만
        i = min(most, clear) - 1
        if i <= now:
            return
        c = spots[i]
        why = '폭탄 발견' if bomb and not people else '사람 발견' if people else f'{self.lead} 이 안쪽으로 들어감'
        self._decide('B02', self.follow, why, '방 입구까지 와서 봐 줌' if i == 0 else f'{self.lead} 이 들어간 곳까지 따라 들어가 등 뒤와 안쪽을 봐 줌')
        self._send(self.follow, Task(TaskType.GUARD, c.x, c.y, c.yaw, role='입구 경계' if i == 0 else '뒤따라 안쪽 엄호'))

    def _start_join(self, target):
        self._decide('B08', self.lead, f'{self.room.name} 안에서 {target.label} #{target.id} 발견', f'{self.follow} 도 들어와 합류')
        self._enter(Mode.JOIN)
        self.target, self.together, self.helped = target, None, False
        self.joined.add(target.id)
        angle = self._bearing(target, self.lead)
        self._send(self.lead, Task(TaskType.OBSERVE, target.x, target.y, angle, role='대상 관찰'))
        self.judged, self.fails = {}, {r: 0 for r in self.robots}

    def _join(self):
        """B08, B09. 앞 로봇은 찾은 사람을 계속 지켜보고, 짝은 들어와 앞 로봇이 못 보는 쪽과 사각지대를 확인한다."""
        partner = self.task[self.follow]
        if partner.type == TaskType.GUARD:                                          # 좁은 문에서 서로 막지 않게 차례로
            self._follow_in()
            watched = self._state(self.lead) != State.RUNNING and self.now - self.since > OBSERVE_TIME
            if watched and self.room.cover and self._pose(self.follow).distance(self.room.cover[-1]) < COVER_AT:
                self._decide('B09', '두 대', f'{self.lead} 이 {OBSERVE_TIME:.0f}초 넘게 지켜보고 {self.follow} 는 들어와 등 뒤와 안쪽을 봐 줌', '사진과 위치를 보고하고 남은 곳을 함께 수색')
                self._start_sweep()
                return
            cleared = min(self._pose(self.lead).distance(p) for p in (self.room.door, *self.room.narrow)) > self.site.tuning.join_clear
            if cleared or self.now - self.since > CLEAR_TIMEOUT:
                why = f'{self.lead} 이 문 앞을 비움' if cleared else f'{CLEAR_TIMEOUT:.0f}초 동안 문 앞이 안 비워짐'
                self._decide('B08', self.follow, why, f'안으로 들어가 {self.lead} 이 못 보는 쪽을 확인')
                self._send(self.follow, self._sweep_task('합류 수색'))
            return
        state = self._state(self.follow)
        self.helped |= state == State.DONE
        if state != State.RUNNING and self.together is None:
            self.together = self.now
        watched = self._state(self.lead) != State.RUNNING and self.now - self.since > OBSERVE_TIME
        if (self.together is not None and watched) or self.now - self.since > JOIN_TIMEOUT:
            over = self.now - self.since > JOIN_TIMEOUT
            why = f'{JOIN_TIMEOUT:.0f}초 한도' if over else f'{self.lead} 이 {OBSERVE_TIME:.0f}초 넘게 지켜보고 {self.follow} ' + ('가 사각지대를 봄' if self.helped else '는 지금 갈 수 있는 자리가 없음')
            self._decide('B09', '두 대', why, '사진과 위치를 보고하고 남은 곳을 함께 수색')
            self._start_sweep()
        elif state == State.DONE or (state != State.RUNNING and self.now - self.picked > JOIN_RETRY):      # 지켜보는 동안 짝은 이어서 본다. 앞 로봇에게 막혀 못 들어갔으면 잠시 뒤 다시 찾는다
            self.picked = self.now
            self._send(self.follow, self._sweep_task('합류 수색'))

    # ------------------------------------------------------------ 위험 의심 물건 다시 보기
    def _doubtful(self):
        """이 방과 복도에서 아직 확인이 덜 된 것: 종류를 모르는 새 물체, 한 방향에서만 본 폭탄과 가방."""
        return [t for t in list(self.objects.values()) + self.targets.known(OBJECTS) if not t.confirmed and not t.gave_up
                and (self.site.room_at(t.x, t.y) in (self.room, None))]

    def _verify(self):
        """폭탄인지 가방인지 헷갈리는 물건을 60도 넘게 다른 방향에서 한 번 더 본다. 종류를 모르는 새 물체도 가서 본다."""
        self._watch_for(self.follow)
        t = self.target
        new = isinstance(t, NewObject)
        if new and t.id not in self.objects:                                        # 가 보니 없어진 물체
            self._after_room()
            return
        state = self._state(self.lead)
        if t.confirmed:                                                             # B10 (확정 로그는 on_detection 에서 남긴다)
            self._after_room()
        elif state == State.FAILED or (state == State.DONE and self.now - self.reached > LOOK_TIME) or self.now - self.since > VERIFY_TIMEOUT:
            here = self._bearing(t, self.lead)
            repeat = state == State.DONE and any(abs(wrap(here - b)) < SAME_SIDE for b in self.tried)      # 다른 쪽으로 못 돌아 같은 쪽에 다시 섬
            self.tried.append(here)
            if self.angles and state != State.RUNNING and (new or not repeat):       # 종류를 모르는 물체는 같은 쪽에 다시 서게 되더라도 남은 방향을 마저 해 본다(모두 네 방향)
                self._look_from(self.angles.pop(0))
                return
            t.gave_up = True
            if new:
                self._name_objects()                                                # 큰 덩어리를 가서 봐도 옆에 붙은 것이 없었으면 가까운 탐지의 이름을 준다
            if new and not t.confirmed:                                             # B15
                self._decide('B15', self.lead, f'N{t.id} 를 카메라가 알아보지 못함', '모름으로 보고, 가까이 가지 않음')
            elif not new:
                self._decide('B10', self.lead, f'{t.label} #{t.id} 를 다른 방향에서 볼 자리가 없음', f'한쪽에서 {t.hits}번 가운데 {t.agree * 100:.0f}% 가 {t.label}. 의심으로 두고 미확정으로 보고')
            self._after_room()
        elif state == State.RUNNING:
            self.reached = self.now

    def _look_from(self, angle):
        self.reached = self.now
        self._send(self.lead, Task(TaskType.OBSERVE, self.target.x, self.target.y, angle, role='다른 방향에서 확인'))

    # ------------------------------------------------------------ 방 끝내기와 다음 방
    def _finish_room(self):
        self.done.append(self.room.name)
        self._after_room()

    def _skip_room(self):
        self.skipped.append(self.room.name)
        self._next_room()

    def _after_room(self):
        """방에 확인할 물건이 남았으면 먼저 확인하고, 아니면 다음 방으로 간다."""
        doubt = self._doubtful()
        if self.room.kind == 'corridor':                                            # 종류를 모르는 물체는 큰 방을 본 뒤에 가서 본다. 라이다가 짝을 새 물체로 잘못 보는 일이 있어 여기서 멈추지 않는다
            doubt = [t for t in doubt if not isinstance(t, NewObject)]
        if not self.eyes and any(isinstance(t, NewObject) for t in doubt):          # 인지가 없으면 가서 봐도 이름을 알 수 없다
            self._decide('B15', '카메라', f'객체 인지가 연결되지 않아 새 물체 {sum(isinstance(t, NewObject) for t in doubt)}개의 종류를 알 수 없음', '가서 보지 않고 모름으로 보고')
            for t in [t for t in doubt if isinstance(t, NewObject)]:
                t.gave_up = True
                doubt.remove(t)
        if not doubt:
            self._next_room()
            return
        self.target = t = doubt[0]
        self.lead = min(self.robots, key=lambda r: math.hypot(self._xy(r)[0] - t.x, self._xy(r)[1] - t.y))
        self.follow = self._other(self.lead)
        if isinstance(t, NewObject):
            self._decide('B15', self.lead, f'N{t.id} 의 종류를 아직 모름', '가서 카메라로 확인')
            first = self._bearing(t, self.lead) - math.pi / 2                       # 지금 있는 쪽부터 본다
        else:
            self._decide('B10', self.lead, f'{t.label} #{t.id} 를 한 방향에서만 봄', '다른 방향에서 다시 확인')
            first = t.directions[0]
        self._enter(Mode.VERIFY)
        self.tried = []
        turn = wrap(self._bearing(t, self.lead) - first)                            # 지금 선 쪽부터 본다. 이미 충분히 다른 방향이면 그 자리에서 돌아보기만 한다
        stand = lambda side: (t.x + STAND_OFF * math.cos(first + side), t.y + STAND_OFF * math.sin(first + side))
        side = min((math.pi / 2, -math.pi / 2), key=lambda s: (not self.room.contains(*stand(s)), abs(s - turn)))       # 벽 너머가 아닌 쪽, 그다음 가까운 쪽
        start = first + (turn if not isinstance(t, NewObject) and abs(turn) >= math.radians(t.two_view) else side)
        self.angles = [first - side, first + math.pi] + ([first] if isinstance(t, NewObject) else [])
        self._look_from(start)
        self._watch_for(self.follow)

    def _next_room(self):
        """B02, B12. 방금 끝낸 큰 방 안의 작은 방 -> 목표에 가까운 큰 방 순서."""
        seen = set(self.done) | set(self.skipped)
        inner = [r for r in self.site.rooms.values() if r.kind == 'small' and r.name not in seen and r.parent in self.done]
        outer = [r for r in self.site.rooms.values() if r.kind == 'big' and r.name not in seen]
        if not inner and not outer:
            unreachable = [r.name for r in self.site.rooms.values() if r.name not in seen]
            self.skipped += unreachable                                             # 큰 방에 못 들어가 작은 방도 못 본 경우
            count = ', '.join(f'{k} {v}' for k, v in self.targets.count().items()) or '없음'
            unknown = [o for o in self.objects.values() if not o.confirmed]
            count += f', 종류 모름 {len(unknown)}' if unknown else ''
            missed = f", 못 본 방 {', '.join(self.skipped)}" if self.skipped else ''
            self._decide('B12', '두 대', '남은 방이 없음', f'임무 끝. 발견: {count}{missed}')
            self._enter(Mode.REPORT)
            self._hold_all('보고')
            return
        distance = lambda r: math.hypot(r.door.x - self.goal[0], r.door.y - self.goal[1])
        self.room = min(inner or outer, key=distance)
        small = self.room.kind == 'small'
        self._decide('B12', '두 대', '목표에 가장 가까운 남은 방', f'{self.room.name} 으로 이동')
        self._decide('B02', '두 대', f"{self.room.name} 은 {'작은 방' if small else '큰 방'}", '한 대 진입 + 한 대 문밖 경계' if small else '두 대 교차 진입')
        self._enter(Mode.SMALL_STACK if small else Mode.STACK)
        self._start_stack()

    def _report(self):
        pass

    # ------------------------------------------------------------ 이상 상황
    def _status_lost(self):
        """B13. 한 대의 상태가 끊기면 짝도 멈추고, 돌아오면 하던 동작을 다시 보낸다."""
        if self.mode in (Mode.STANDBY, Mode.REPORT):
            return False
        late = [r for r in self.robots if self.now - self.ready_at.get(r, -99.) > STATUS_TIMEOUT]        # 0.몇 초 끊긴 것은 그 로봇만 선다. 짝까지 세우면 다시 출발하느라 몇 초씩 는다(실물 v14 복도에서 10번)
        if late and self.lost is None:
            self.lost, self.t_lost, self.paused = late, self.now, dict(self.task)
            self._decide('B13', ', '.join(late), f'상태가 {STATUS_TIMEOUT:.0f}초 넘게 끊기거나 준비 안 됨', '두 대 모두 멈추고 기다림')
            self._hold_all('짝 기다림')
        elif not late and self.lost is not None:
            self._decide('B13', ', '.join(self.lost), '상태가 돌아옴', '하던 동작을 이어서 함')
            self.since += self.now - self.t_lost                                    # 멈춘 시간은 제한 시간에서 뺀다
            for r, t in self.paused.items():
                self._send(r, t)
            self.lost = None
        return bool(late)

    # ------------------------------------------------------------ 작은 도구
    def _decide(self, branch, who, why, result):
        assert branch in BRANCHES
        self.log(f'[{branch}][{who}] {why} -> {result}')

    def _enter(self, mode):
        self.log(f'[상태] {self.mode.value} -> {mode.value}' + (f' ({self.room.name})' if self.room else ''))
        self.mode, self.since = mode, self.now

    def _send(self, robot, task):
        self.next_id += 1
        self.task[robot] = Task(**{**task.__dict__, 'id': self.next_id})

    def _send_once(self, robot, task):
        """같은 동작을 이미 하고 있으면 다시 보내지 않는다."""
        now = self.task[robot]
        if (now.type, now.role) != (task.type, task.role):
            self._send(robot, task)

    def _hold_all(self, role):
        for r in self.robots:
            self._send(r, Task(TaskType.HOLD, role=role))

    def _state(self, robot):
        """지금 보낸 동작의 결과. 이전 동작의 늦은 답은 '진행 중'으로 본다."""
        s = self.status.get(robot)
        return s.state if s and s.task_id == self.task[robot].id else State.RUNNING

    def _pose(self, robot):
        return self.status[robot].pose

    def _xy(self, robot):
        p = self._pose(robot)
        return p.x, p.y

    def _other(self, robot):
        return self.robots[1 - self.robots.index(robot)]

    def _bearing(self, target, robot):
        x, y = self._xy(robot)
        return math.atan2(y - target.y, x - target.x)
