"""Single-target lab state; no ROS or detector imports."""
from collections import deque, OrderedDict
from dataclasses import dataclass
import math
import uuid
from .pose_association import Person, Prop, Wrist, observe, FiveConsecutive, DEFAULT_MAX_DISTANCE_PX

TRACKING, OCCLUDED, LOST = 0, 1, 2

def stamp(ns):
    """나노초 정수 시각을 ROS 호환 sec/nanosec 구조로 변환한다."""
    sec, nano = divmod(int(ns), 1_000_000_000)
    return {"sec": sec, "nanosec": nano}

def point(xy):
    """지도 평면 좌표를 x, y, z=0.0 구조로 변환한다."""
    return {"x": float(xy[0]), "y": float(xy[1]), "z": 0.0}

@dataclass(frozen=True)
class Track:
    """단일 카메라의 추적 결과: ID, 픽셀 Bounding Box, 검출 신뢰도."""
    ident: int
    box: tuple
    confidence: float
    wrists: tuple[Wrist, ...] = ()

def valid_box(box):
    """유한한 좌표이며 폭과 높이가 양수인 Bounding Box인지 확인한다."""
    return (len(box) == 4 and all(math.isfinite(v) for v in box)
            and box[0] < box[2] and box[1] < box[3])


def nearest_track(tracks, objects):
    """Legacy BBox reference for regression tests only; not used by Session."""
    objects = [(box, conf) for box, conf in objects
               if valid_box(box) and math.isfinite(conf)]
    people = [t for t in tracks if valid_box(t.box)]
    if not objects or not people:
        return None
    box, _ = max(objects, key=lambda obj: (obj[1], tuple(-v for v in obj[0])))
    cx, cy = (box[0] + box[2]) / 2, (box[1] + box[3]) / 2
    def distance_key(track):
        x1, y1, x2, y2 = track.box
        dx = max(x1 - cx, 0, cx - x2)
        dy = max(y1 - cy, 0, cy - y2)
        # If boxes overlap, use center distance and finally ID for a stable tie-break.
        center_d2 = (cx - (x1 + x2) / 2)**2 + (cy - (y1 + y2) / 2)**2
        return (dx*dx + dy*dy, center_d2, track.ident)
    return min(people, key=distance_key)


class Session:
    """One selection per situation; never automatically switches an ID."""
    def __init__(self, lost_seconds=1., stale_seconds=.5, path_limit=300, *, pose_max_distance_px=DEFAULT_MAX_DISTANCE_PX):
        """상황의 상태, 제한된 경로 저장소, 종료 요청 캐시를 초기화한다."""
        if not 0 < stale_seconds <= lost_seconds or path_limit < 1:
            raise ValueError("invalid timeout/path limit")
        if not math.isfinite(pose_max_distance_px) or pose_max_distance_px <= 0:
            raise ValueError("pose_max_distance_px must be finite and positive")
        self.pose_max_distance_px = float(pose_max_distance_px)
        self.selection_distance_px = None
        self.lost_seconds, self.stale_seconds = lost_seconds, stale_seconds
        self.path = deque(maxlen=path_limit)
        self.active = None
        self.last_seen = None
        self.last_mono = None
        self.position = (0., 0.)
        self.valid = False
        self.observed = False
        self.confidence = 0.
        self.lost = False
        self.cache = OrderedDict()
        self.used_ids = set()
        self.selection_armed = True
        self.initial = FiveConsecutive()
        self.selection_reason = "WAIT"

    def consider(self, tracks, objects, now, ns):
        """Confirm one lab candidate from five consecutive Pose observations."""
        if self.active is not None:
            return None
        if not objects:
            self.selection_armed = True
        if not self.selection_armed:
            self.selection_reason = "WAIT_CLEAR"
            self.selection_distance_px = None
            return None
        observation = observe([Person(t.ident, t.box, t.wrists) for t in tracks],
                              [Prop(box, conf) for box, conf in objects],
                              max_distance=self.pose_max_distance_px)
        self.selection_reason = observation.reason
        self.selection_distance_px = observation.distance_px
        selected = self.initial.step(observation)
        if selected is not None and self.start(selected, now, ns, 0.0):
            self.selection_reason = "SELECTED"
            return selected
        return None

    def start(self, track_id, now, ns, confidence=1.):
        """활성 상황이 없을 때 새 상황 ID를 생성하고 이전 좌표 및 경로를 초기화한다."""
        if self.active is not None:
            return False
        ident = uuid.uuid4().int & ((1 << 53) - 1)
        while ident in self.used_ids:
            ident = uuid.uuid4().int & ((1 << 53) - 1)
        self.used_ids.add(ident)
        self.selection_armed = False
        self.active = (ident, int(track_id))
        self.last_seen, self.last_mono = ns, now
        self.position, self.valid, self.lost = (0., 0.), False, False
        self.confidence = float(confidence)
        self.observed = True
        self.path.clear()
        return True

    def update(self, now, ns, track_id, xy=None, observed=False):
        """관측 유효성, 추적 유실 및 마지막 유효 좌표와 경로를 갱신한다."""
        if self.active is None:
            return
        # 관측 실패 프레임의 좌표를 유효 위치로 재사용하지 않는다.
        self.valid = False
        self.observed = False
        if self.lost or track_id != self.active[1] or not observed:
            if now - self.last_mono >= self.lost_seconds:
                self.lost = True
            return
        if now - self.last_mono >= self.lost_seconds:
            self.lost = True
            return
        self.last_seen, self.last_mono = ns, now
        self.observed = True
        if xy is not None and len(xy) == 2 and all(math.isfinite(float(v)) for v in xy):
            self.position = tuple(map(float, xy))
            self.valid = True
            if not self.path or self.path[-1]["point"] != point(self.position):
                self.path.append({"header": {"stamp": stamp(ns), "frame_id": "map"},
                                  "point": point(self.position)})

    def snapshot(self, now, ns):
        """현재 상태를 ROS 통신 형식의 스냅샷으로 구성한다."""
        tracks = []
        if self.active is not None:
            # 상태와 좌표 유효성은 별개이며 유실 뒤에도 상황 ID는 유지된다.
            gap = now - self.last_mono
            if gap >= self.lost_seconds:
                self.lost = True
            state = LOST if self.lost else OCCLUDED if not self.observed or gap >= self.stale_seconds else TRACKING
            tracks.append(dict(situation_id=self.active[0], global_id=self.active[0],
                               position=point(self.position),
                               position_valid=bool(self.valid and state == TRACKING),
                               last_seen=stamp(self.last_seen), tracking_state=state,
                               confidence=self.confidence, path=list(self.path)))
        return {"header": {"stamp": stamp(ns), "frame_id": "map"}, "tracks": tracks}

    def end(self, situation_id):
        """일치하는 활성 상황만 종료하고 경로를 비운다."""
        if self.active is None or self.active[0] != situation_id:
            return False, "unknown or inactive situation"
        self.active, self.valid = None, False
        self.initial.reset()
        self.selection_reason = "WAIT_CLEAR"
        self.selection_distance_px = None
        self.path.clear()
        return True, "situation ended"

    def request(self, payload):
        """종료 요청의 형식·ID를 검증하고 기존 요청에 대한 응답을 재사용한다."""
        if not isinstance(payload, dict):
            return None
        rid, sid = payload.get("request_id"), payload.get("situation_id")
        try:
            if not isinstance(rid, str):
                return None
            uuid.UUID(rid)
        except (ValueError, AttributeError):
            return None
        if type(sid) is not int or not 0 <= sid < 2**53:
            return None
        # 동일 요청 재전송 시 기존 응답을 반환하여 종료 처리의 중복 실행을 막는다.
        if rid in self.cache:
            existing = self.cache[rid]
            if existing["situation_id"] == sid:
                return dict(existing)
            return dict(request_id=rid,situation_id=sid,success=False,message="request_id conflict")
        success, message = self.end(sid)
        result = dict(request_id=rid,situation_id=sid,success=success,message=message)
        self.cache[rid] = result
        if len(self.cache) > 256:
            self.cache.popitem(last=False)
        return dict(result)
