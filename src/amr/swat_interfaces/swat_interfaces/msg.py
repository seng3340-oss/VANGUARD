"""주고받는 메시지의 종류. 모두 std_msgs/String 의 data 에 JSON 으로 담아 보낸다.

팀의 /cam/detect, /detecting/end_situation 과 같은 방식이라 받는 쪽에서 메시지 패키지를 빌드하지 않아도 된다.
이 파일은 ROS 없이도 쓸 수 있다: to_json(메시지) -> 문자열, from_json(종류, 문자열) -> 메시지
"""
import json
from dataclasses import dataclass, field, fields, is_dataclass
from math import isfinite
from typing import ClassVar, get_args, get_origin, get_type_hints


@dataclass
class Stamp:
    sec: int = 0
    nanosec: int = 0


@dataclass
class Header:
    stamp: Stamp = field(default_factory=Stamp)
    frame_id: str = ''


@dataclass
class TacticalTask:
    """mission_manager -> tactical_search : 로봇 한 대가 지금 할 동작 하나"""
    HOLD: ClassVar = 0          # 그 자리에 멈춤
    GOTO: ClassVar = 1          # (x, y)로 가서 yaw 를 봄
    SWEEP_STEP: ClassVar = 2    # room 에서 아직 못 본 곳이 가장 잘 보이는 자리로 한 번 이동
    COVER: ClassVar = 3         # 제자리에서 (x, y) 쪽을 비춤 (짝의 등 뒤나 테러범을 지켜봄)
    GUARD: ClassVar = 4         # (x, y)에서 문 쪽(yaw)과 뒤쪽을 번갈아 봄 (문밖 경계)
    OBSERVE: ClassVar = 5       # 대상 (x, y)를 짝과 다른 방향에서 거리를 두고 비춤
    CROSS: ClassVar = 6         # 교차 진입: 문밖 자리에서 (x, y)까지 곧은 길로 바로 들어감
    header: Header = field(default_factory=Header)      # frame_id = site (두 로봇이 함께 쓰는 좌표)
    task_id: int = 0            # 새 동작마다 1씩 커짐. 늦게 온 결과를 걸러 내는 데 씀
    type: int = 0
    room: str = ''              # SWEEP_STEP 에서 볼 방
    x: float = 0.
    y: float = 0.
    yaw: float = 0.
    speed_percent: float = 0.   # 최고 0.26 m/s 의 몇 %인지 (순찰 50, 출동 100)


@dataclass
class TacticalStatus:
    """tactical_search -> mission_manager, 관제 : 동작의 진행 상태 (5 Hz)"""
    RUNNING: ClassVar = 0
    DONE: ClassVar = 1          # 끝남
    FAILED: ClassVar = 2        # 못 함 (Nav2 가 거듭 실패)
    EMPTY: ClassVar = 3         # SWEEP_STEP 에서 더 볼 곳이 없음
    header: Header = field(default_factory=Header)      # frame_id = site
    robot: str = ''
    task_id: int = 0
    state: int = 0
    ready: bool = False         # 지도, 위치, Nav2 가 모두 준비됨
    x: float = 0.               # 지금 자세 (site 좌표)
    y: float = 0.
    yaw: float = 0.
    goal_x: float = 0.          # 가고 있는 곳과 거기서 볼 방향. 짝은 다른 자리, 다른 쪽을 고른다
    goal_y: float = 0.
    goal_yaw: float = 0.
    note: str = ''              # 지금 하는 일 (관제 화면 표시용 글)
    position_valid: bool = False        # 아래 맵 좌표를 믿어도 되는지
    map_x: float = 0.           # 지금 자세 (맵 좌표. 관제 지도에 찍는 값)
    map_y: float = 0.
    map_yaw: float = 0.


@dataclass
class Detection:
    """amr_detector -> mission_manager : 카메라가 알아본 대상 하나 (인지 파트와의 약속)"""
    header: Header = field(default_factory=lambda: Header(frame_id='map'))      # 그 로봇의 맵 좌표
    label: str = ''             # terrorist, hostage, bomb, bag, knife, gun
    confidence: float = 0.      # 0~1
    x: float = 0.
    y: float = 0.


@dataclass
class MapObject:
    """기존 맵에 없던 물체 하나 (라이다로 찾은 것이라 종류는 아직 모른다)"""
    id: int = 0
    x: float = 0.               # site 좌표, 보이는 면의 가운데
    y: float = 0.
    size: float = 0.            # 보이는 가장 긴 쪽 길이 m


@dataclass
class MapObjects:
    """map_compare -> mission_manager : 기존 맵에 없던 물체 목록 (1 Hz)"""
    header: Header = field(default_factory=Header)
    objects: list[MapObject] = field(default_factory=list)


@dataclass
class Target:
    """여러 번의 탐지를 하나로 모은 대상"""
    id: int = 0
    label: str = ''             # terrorist, hostage, bomb, bag, box, transparent_box, unknown(라이다로만 찾아 종류를 모름)
    confirmed: bool = False     # 필요한 확인(위험 물건은 두 방향)을 마침
    hits: int = 0
    confidence: float = 0.
    x: float = 0.               # site 좌표
    y: float = 0.
    map_x: float = 0.           # 맵 좌표 (관제 지도에 찍는 값)
    map_y: float = 0.


@dataclass
class MissionState:
    """mission_manager -> 관제, tactical_search : 임무 상태 (5 Hz). 이 메시지가 0.5초 끊기면 로봇은 멈춘다"""
    header: Header = field(default_factory=Header)
    state: str = ''             # STANDBY, PATROL, STACK, CROSS_ENTRY, SWEEP, VERIFY, SMALL_STACK, SMALL_ENTRY, JOIN, REPORT
    mode: int = 0               # 0 대기/보고, 1 순찰, 2 큰 방 교차 진입, 3 작은 방 진입과 엄호
    room: str = ''
    robots: list[str] = field(default_factory=list)
    roles: list[str] = field(default_factory=list)      # robots 와 같은 순서
    rooms_done: list[str] = field(default_factory=list)
    targets: list[Target] = field(default_factory=list)


# ---------------------------------------------------------------- JSON 변환
def _plain(kind, v, name):
    """메시지 값 -> JSON 에 담을 값. numpy 숫자나 ROS 의 stamp 가 들어 있어도 정해진 종류로 맞춘다."""
    if is_dataclass(kind):
        return {f: _plain(t, getattr(v, f), f'{name}.{f}') for f, t in _spec(kind).items()}
    if get_origin(kind) is list:
        return [_plain(get_args(kind)[0], x, f'{name}[{i}]') for i, x in enumerate(v)]
    v = kind(v)
    if kind is float and not isfinite(v):
        raise ValueError(f'{name} 이 숫자가 아닙니다: {v}')
    return v


def _build(kind, v, name):
    """JSON 값 -> 메시지 값. 빠진 칸이나 종류가 다른 값은 거부하고, 모르는 칸은 무시한다."""
    if is_dataclass(kind):
        if not isinstance(v, dict):
            raise ValueError(f'{name} 은 JSON 객체여야 합니다')
        missing = [f for f in _spec(kind) if f not in v]
        if missing:
            raise ValueError(f"{name} 에 {', '.join(missing)} 이 없습니다")
        return kind(**{f: _build(t, v[f], f'{name}.{f}') for f, t in _spec(kind).items()})
    if get_origin(kind) is list:
        if not isinstance(v, list):
            raise ValueError(f'{name} 은 배열이어야 합니다')
        return [_build(get_args(kind)[0], x, f'{name}[{i}]') for i, x in enumerate(v)]
    if kind is float:
        return number(v, name)
    if type(v) is not kind:                              # True 는 정수로 치지 않는다
        raise ValueError(f'{name} 은 {kind.__name__} 이어야 합니다: {v!r}')
    return v


_cache = {}


def _spec(kind):
    if kind not in _cache:
        hints = get_type_hints(kind)
        _cache[kind] = {f.name: hints[f.name] for f in fields(kind)}
    return _cache[kind]


def number(v, name):
    if type(v) not in (int, float) or not isfinite(v):
        raise ValueError(f'{name} 은 숫자여야 합니다: {v!r}')
    return float(v)


def to_json(m):
    return json.dumps(_plain(type(m), m, type(m).__name__), ensure_ascii=False, allow_nan=False)


def load(data):
    """JSON 객체 하나를 읽는다. 잘못된 것은 모두 ValueError 로 알린다."""
    try:
        v = json.loads(data)
    except RecursionError as e:
        raise ValueError('JSON 이 너무 깊습니다') from e
    if not isinstance(v, dict):
        raise ValueError('JSON 객체여야 합니다')
    return v


def from_json(kind, data):
    return _build(kind, load(data), kind.__name__)
