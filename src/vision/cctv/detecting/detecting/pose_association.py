"""R1 spatial observation and R3 five-frame initial confirmation for the mock-prop lab."""
from dataclasses import dataclass
from math import hypot, isfinite

Box = tuple[float, float, float, float]
DEFAULT_MAX_DISTANCE_PX = 50.0
WRIST_CONFIDENCE = .35


@dataclass(frozen=True)
class Wrist:
    x: float
    y: float
    confidence: float
    side: str = ""


@dataclass(frozen=True)
class Person:
    ident: int
    box: Box
    wrists: tuple[Wrist, ...] = ()


@dataclass(frozen=True)
class Prop:
    box: Box
    confidence: float


@dataclass(frozen=True)
class Observation:
    candidate: int | None
    reason: str
    distance_px: float | None = None
    runner_up_px: float | None = None


def valid_box(box):
    return len(box) == 4 and all(isfinite(x) for x in box) and box[2] > box[0] and box[3] > box[1]


def center(box):
    return ((box[0]+box[2])/2, (box[1]+box[3])/2)


def observe(people, props, *, wrist_conf=WRIST_CONFIDENCE, max_distance=DEFAULT_MAX_DISTANCE_PX, ambiguity_gap=10.):
    """V1: wrist-centered association for the controlled prop lab.

    Distances are image pixels, not physical distances. No grasp is inferred.
    Multiple props, weak/missing wrist observations, and close alternatives
    are deliberately treated as unknown rather than forced assignments.
    """
    if not (isfinite(wrist_conf) and 0 <= wrist_conf <= 1 and
            isfinite(max_distance) and max_distance > 0 and
            isfinite(ambiguity_gap) and ambiguity_gap >= 0):
        raise ValueError("Invalid spatial settings")
    if any(not valid_box(p.box) or not isfinite(p.confidence) or
           not 0 <= p.confidence <= 1 for p in props):
        return Observation(None, "INVALID_PROP")
    if not props:
        return Observation(None, "NO_PROP")
    if len(props) != 1:
        return Observation(None, "MULTIPLE_PROPS")
    if len({p.ident for p in people}) != len(people):
        return Observation(None, "DUPLICATE_ID")
    if not people:
        return Observation(None, "NO_TRACK")
    if any(not valid_box(p.box) for p in people):
        return Observation(None, "INVALID_TRACK_BOX")
    x,y=center(props[0].box)
    scored = []
    for p in people:
        wrist = [w for w in p.wrists if all(isfinite(v) for v in (w.x,w.y,w.confidence))
                 and 0 <= w.confidence <= 1 and w.confidence >= wrist_conf]
        if wrist:
            d=min(hypot(w.x-x,w.y-y) for w in wrist)
            scored.append((d,p.ident))
    if not scored:
        return Observation(None, "NO_VALID_WRIST")
    scored.sort()
    best, ident=scored[0]
    second=scored[1][0] if len(scored)>1 else None
    if best > max_distance:
        return Observation(None, "TOO_FAR",best,second)
    if second is not None and second-best <= ambiguity_gap:
        return Observation(None, "AMBIGUOUS",best,second)
    return Observation(ident, "CANDIDATE",best,second)


class FiveConsecutive:
    """Count consecutive processed frames; missing and ambiguous frames reset."""
    required = 5

    def __init__(self):
        self.reset()

    def reset(self):
        self.candidate = None
        self.count = 0

    def step(self, observation):
        if observation.candidate is None or observation.reason != "CANDIDATE":
            self.reset()
            return None
        if observation.candidate != self.candidate:
            self.candidate = observation.candidate
            self.count = 0
        self.count += 1
        return self.candidate if self.count == self.required else None
