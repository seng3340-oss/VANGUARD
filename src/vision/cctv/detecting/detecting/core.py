"""Single-target lab state; no ROS or detector imports."""
from collections import deque, OrderedDict
from dataclasses import dataclass
import math
import uuid

TRACKING, OCCLUDED, LOST = 0, 1, 2

def stamp(ns):
    sec, nano = divmod(int(ns), 1_000_000_000)
    return {"sec": sec, "nanosec": nano}

def point(xy):
    return {"x": float(xy[0]), "y": float(xy[1]), "z": 0.0}

@dataclass(frozen=True)
class Track:
    ident: int
    box: tuple
    confidence: float

class Session:
    """Explicit operator activation; never automatically switches an ID."""
    def __init__(self, lost_seconds=1., stale_seconds=.5, path_limit=300):
        if not 0 < stale_seconds <= lost_seconds or path_limit < 1:
            raise ValueError("invalid timeout/path limit")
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

    def start(self, track_id, now, ns, confidence=1.):
        if self.active is not None:
            return False
        ident = uuid.uuid4().int & ((1 << 53) - 1)
        while ident in self.used_ids:
            ident = uuid.uuid4().int & ((1 << 53) - 1)
        self.used_ids.add(ident)
        self.active = (ident, int(track_id))
        self.last_seen, self.last_mono = ns, now
        self.position, self.valid, self.lost = (0., 0.), False, False
        self.confidence = float(confidence)
        self.observed = True
        self.path.clear()
        return True

    def update(self, now, ns, track_id, xy=None, observed=False):
        if self.active is None:
            return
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
        tracks = []
        if self.active is not None:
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
        if self.active is None or self.active[0] != situation_id:
            return False, "unknown or inactive situation"
        self.active, self.valid = None, False
        self.path.clear()
        return True, "situation ended"

    def request(self, payload):
        if not isinstance(payload, dict):
            return None
        rid, sid = payload.get("request_id"), payload.get("situation_id")
        try:
            if not isinstance(rid, str) or str(uuid.UUID(rid)) != rid.lower():
                return None
        except (ValueError, AttributeError):
            return None
        if type(sid) is not int or not 0 <= sid < 2**53:
            return None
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
