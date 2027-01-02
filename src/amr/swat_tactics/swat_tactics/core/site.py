"""현장 정보(방, 문, 순찰 지점, 출발 자세). config/*.yaml 하나가 맵 하나에 해당한다.

맵이 바뀌면 이 파일의 코드가 아니라 yaml 만 바꾼다.
"""
import math
from dataclasses import dataclass, field
from pathlib import Path

import yaml

from .geometry import Pose, Transform

ROBOT_DIAMETER = 0.34       # TurtleBot 4 폭 m
SIDE_CLEARANCE = 0.15       # SR-14: 장애물과 15 cm 이상


@dataclass(frozen=True)
class Tuning:
    """맵 크기에 따라 달라지는 거리(m). 기본값은 넓은 맵용이고, 좁은 맵은 yaml 의 tuning 에서 줄인다."""
    stack_back: float = 0.50            # 문밖 대기: 문선에서 물러난 거리
    stack_side: float = 0.55            # 문밖 대기: 문 가운데에서 옆으로 비켜선 거리. 문 정면(노출되는 곳)을 피한다
    entry_depth: float = 0.60           # 교차 진입: 들어가서 설 깊이
    entry_side: float = 0.50            # 교차 진입: 들어가서 옆으로 비켜서는 거리
    solo_depth: float = 0.45            # 작은 방에 혼자 들어가서 설 깊이
    name_radius: float = 0.60           # 새 물체와 카메라 탐지가 이 거리 안이면 같은 것. 물건을 붙여 놓는 현장은 줄인다
    look_range: float = 3.00            # 이 거리까지 본 바닥을 '확인했다'고 친다. 줄이면 구석까지 다가가서 본다
    clearance: float = 0.27             # 볼 자리를 고를 때 로봇 가운데에서 벽까지 두는 거리
    partner_distance: float = 0.70      # 짝과 두는 거리(가운데끼리)
    keep_out: float = 1.10              # 폭탄, 가방, 사람에게 다가가지 않는 거리
    view_gap: float = 0.60              # 객체 인지가 잘 되는 가장 가까운 거리. 대상이 이보다 가까우면 보면서 물러난다(후진을 켰을 때만)
    observe_far: float = 2.40           # 대상을 관찰하는 가장 먼 거리
    observe_door: tuple = (1.40, 0.90)  # 관찰할 때 문에서 떨어지는 거리. 먼저 넓게, 자리가 없으면 좁게
    join_clear: float = 1.20            # 앞 로봇이 문에서 이만큼 떨어지면 짝이 들어온다
    two_view: float = 60.               # 폭탄과 가방을 확정하려면 두 방향이 이만큼 달라야 한다 (도)
    min_gain: float = 0.12              # 새로 보이는 넓이(m2)가 이보다 작으면 가지 않는다. 작은 틈까지 보려면 줄인다


@dataclass
class Room:
    name: str
    kind: str               # 'big' 두 대 교차 진입,  'small' 한 대 진입 + 한 대 문밖 경계,  'corridor' 들어가기 전에 두 대가 함께 확인하는 복도
    bounds: tuple           # (x0, y0, x1, y1)
    door: Pose              # 문 가운데. yaw 는 밖에서 안으로 들어가는 방향
    door_width: float
    parent: str = ''        # 작은 방이 들어 있는 큰 방
    stack: tuple = ()       # 문밖 대기 자리 (왼쪽, 오른쪽). 비우면 문 양옆으로 계산한다. 문이 벽 끝에 붙어 있을 때 직접 적는다
    guard: Pose = None      # stack 가운데 문밖 로봇이 지킬 자리(문 옆 코너). 이 자리에 온 로봇은 짝이 들어간 뒤에도 움직이지 않는다. 비우면 문에 가까운 쪽이 먼저 들어간다
    entry: tuple = ()       # 혼자 들어갈 때 차례로 서서 볼 자세. 문턱에서 문 옆 구석부터 보고 들어간다. 이미 본 쪽은 건너뛴다. 비우면 문 안쪽에서 양옆을 본다
    cover: tuple = ()       # 앞 로봇이 안쪽으로 들어가는 대로 짝이 따라 들어와 볼 자리들(바깥부터). 비우면 문밖에 남는다
    narrow: tuple = ()      # 방 안의 좁은 목 ((x, y), ...). 짝이 지나가도록 여기에는 서지 않는다

    def contains(self, x, y, margin=0.0):
        x0, y0, x1, y1 = self.bounds
        return x0 - margin <= x <= x1 + margin and y0 - margin <= y <= y1 + margin

    def depth(self, x, y):
        """문선에서 안쪽으로 들어온 깊이. 음수면 아직 문밖이다."""
        return (x - self.door.x) * math.cos(self.door.yaw) + (y - self.door.y) * math.sin(self.door.yaw)


@dataclass
class Site:
    name: str
    size: tuple                                     # (가로, 세로) m
    rooms: dict                                     # 이름 -> Room
    start: dict                                     # 로봇 -> 출발 자세(site 좌표)
    patrol: dict                                    # 로봇 -> 순찰 지점 목록
    map_file: str = ''                              # 기존 맵(map_server 형식 yaml). 현장 yaml 과 같은 폴더 기준
    warnings: list = field(default_factory=list)
    tuning: Tuning = Tuning()
    corridor: Room = None                           # 전술 1단계에서 확인할 복도. 없으면 바로 큰 방으로 간다
    map_pose: Transform = Transform()               # 현장(도면) 좌표 -> 맵 좌표. 맵을 도면에서 만들었으면 같은 좌표

    def passages(self):
        """짝이 지나가야 해서 막으면 안 되는 곳: 모든 문과 방 안의 좁은 목."""
        return [p for r in self.rooms.values() for p in (r.door, *r.narrow)]

    def areas(self):
        """확인할 곳 전부. 복도는 방이 아니므로 맨 뒤에 붙인다."""
        return {**self.rooms, **({self.corridor.name: self.corridor} if self.corridor else {})}

    def children(self, room):
        return [r for r in self.rooms.values() if r.parent == room]

    def room_at(self, x, y):
        """(x, y)가 들어 있는 방. 작은 방은 큰 방 안에 있으므로 작은 방을 먼저 본다."""
        for room in sorted(self.rooms.values(), key=lambda r: r.kind != 'small'):
            if room.contains(x, y):
                return room
        return None


def load_site(path):
    with open(path, encoding='utf-8') as f:
        d = yaml.safe_load(f)
    while 'base' in d:                                  # 같은 현장의 다른 맵: 방과 자리는 base 파일의 것을 쓴다
        with open(Path(path).resolve().parent / d.pop('base'), encoding='utf-8') as f:
            d = {**yaml.safe_load(f), **d}
    if 'robots' in d:                                   # 로봇 이름 바꾸기 (1호, 2호 순서)
        for key in ('start', 'patrol'):
            d[key] = dict(zip(d['robots'], d[key].values(), strict=True))
    site = parse_site(d)
    if site.map_file:
        site.map_file = str(Path(path).resolve().parent / site.map_file)
    return site


def parse_site(d):
    """yaml 내용을 검사해 Site 로 바꾼다. 잘못된 맵으로 로봇이 움직이지 않게 여기서 막는다."""
    pose = lambda v: Pose(float(v[0]), float(v[1]), math.radians(v[2]))
    rooms, warnings = {}, []
    for name, r in d['rooms'].items():
        door = r['door']
        room = Room(name, r['kind'], tuple(map(float, r['bounds'])),
                    Pose(float(door[0]), float(door[1]), math.radians(door[2])), float(r['door_width']), r.get('parent', ''), tuple(pose(v) for v in r.get('stack', ())), pose(r['guard']) if 'guard' in r else None, tuple(pose(v) for v in r.get('entry', ())), tuple(pose(v) for v in r.get('cover', ())), tuple(pose((*v, 0.)) for v in r.get('narrow', ())))
        if room.kind not in ('big', 'small'):
            raise ValueError(f'{name}: kind 는 big 또는 small 이어야 합니다')
        if not room.contains(room.door.x, room.door.y, .15):
            raise ValueError(f'{name}: 문이 방의 가장자리에 있지 않습니다')
        if room.depth((room.bounds[0] + room.bounds[2]) / 2, (room.bounds[1] + room.bounds[3]) / 2) <= 0:
            raise ValueError(f'{name}: 문의 방향이 방 바깥을 향합니다')
        if len(room.stack) not in (0, 2) or any(room.depth(p.x, p.y) >= 0 for p in room.stack):
            raise ValueError(f'{name}: stack 은 문밖의 두 자리여야 합니다')
        if room.guard and room.guard not in room.stack:
            raise ValueError(f'{name}: guard 는 stack 의 두 자리 가운데 하나여야 합니다')
        if room.entry and room.depth(room.entry[-1].x, room.entry[-1].y) <= 0:
            raise ValueError(f'{name}: entry 의 마지막은 방 안이어야 합니다')
        if room.door_width < ROBOT_DIAMETER + 2 * SIDE_CLEARANCE:
            warnings.append(f'{name}: 문 폭 {room.door_width:.2f} m 는 양옆 15 cm 를 지키기에 좁습니다')
        rooms[name] = room
    for r in rooms.values():
        if r.kind == 'small' and (r.parent not in rooms or rooms[r.parent].kind != 'big'):
            raise ValueError(f'{r.name}: 작은 방에는 parent(큰 방)가 있어야 합니다')
    corridor = None
    if 'corridor' in d:
        box, big = tuple(map(float, d['corridor'])), [r for r in rooms.values() if r.kind == 'big']
        corridor = Room('복도', 'corridor', box, min((r.door for r in big), key=lambda p: math.hypot(p.x - (box[0] + box[2]) / 2, p.y - (box[1] + box[3]) / 2)), 0.)
    tuning = {k: tuple(v) if isinstance(v, list) else float(v) for k, v in d.get('tuning', {}).items()}
    return Site(d['name'], tuple(map(float, d['size'])), rooms, {k: pose(v) for k, v in d['start'].items()},
                {k: [pose(v) for v in p] for k, p in d['patrol'].items()}, d.get('map', ''), warnings, Tuning(**tuning), corridor,
                Transform(*(lambda p: (p.x, p.y, p.yaw))(pose(d.get('map_pose', (0., 0., 0.))))))
