"""영상 전체의 수치: 대상별 보인 시간과 확정된 시간, 등장할 때마다 확정까지 걸린 시간, 처리 시간."""
import statistics
from dataclasses import dataclass

from amr_camera.pipeline import Alert, FrameResult, GunState
from amr_camera.settings import FORGET_AFTER, GUN_OWNER, OBJECT_CLASSES

NAMES = {"terrorist": "테러리스트", "hostage": "인질", "bomb": "폭탄", "dangerous_item": "검은 가방", "box": "박스",
         "gun": "총"}


@dataclass
class Visit:
    """대상이 화면에 나타나서 사라질 때까지. 1초 넘게 안 보이면 새로 나타난 것으로 센다."""
    start: float
    last_seen: float
    frames: int = 0            # 보인 사진 수
    confirmed_frames: int = 0  # 그중 확정 상태인 사진 수
    confirm_after: float | None = None  # 나타난 뒤 확정까지 걸린 초


class Totals:
    """gun 은 '테러리스트가 보이는 동안 총이 확정된 상태였는지'를 센다."""

    def __init__(self, fps: float):
        self.fps, self.frames, self.times = fps, 0, {}
        self.visits = {name: [] for name in (*OBJECT_CLASSES, "gun")}

    def add(self, result: FrameResult, ms: float):
        self.frames += 1
        kind = {GunState.NO_TARGET: "테러리스트 없음", GunState.BLURRY: "흐려서 총 확인 건너뜀"}
        self.times.setdefault(kind.get(result.gun_state, "총까지 확인"), []).append(ms)
        labels = {box.label for box in result.objects}
        for name in OBJECT_CLASSES:
            if name in labels:
                self._count(name, result.time, name in result.confirmed)
        if GUN_OWNER in labels:
            self._count("gun", result.time, result.alert is Alert.GUN_CONFIRMED)

    def _count(self, name, time, confirmed):
        visits = self.visits[name]
        if not visits or time - visits[-1].last_seen > FORGET_AFTER:
            visits.append(Visit(time, time))
        visit = visits[-1]
        visit.last_seen = time
        visit.frames += 1
        visit.confirmed_frames += confirmed
        if confirmed and visit.confirm_after is None:
            visit.confirm_after = time - visit.start

    def current(self, name, time) -> Visit | None:
        visits = self.visits[name]
        return visits[-1] if visits and time - visits[-1].last_seen <= FORGET_AFTER else None

    def seconds(self, name) -> tuple[float, float]:
        """지금까지 (보인 시간, 그중 확정된 시간)"""
        visits = self.visits[name]
        return sum(v.frames for v in visits) / self.fps, sum(v.confirmed_frames for v in visits) / self.fps

    def report(self, title) -> str:
        """수치표 (summary.md)"""
        length = f"영상 {self.frames / self.fps:.1f}초, 사진 {self.frames}장, {self.fps:.0f} FPS"
        parts = [f"# {title} 수치표", length, "## 대상별 보인 시간과 확정된 시간", self._object_table(),
                 "총의 '보인 시간'은 테러리스트가 보인 시간이다. 총 자체는 가려지거나 흐려서 안 보일 수 있다.",
                 "## 테러리스트가 나온 회차별", self._visit_table(), "## 사진 한 장 처리 시간", self._time_table()]
        return "\n\n".join(parts) + "\n"

    def _object_table(self):
        rows = []
        for name, visits in self.visits.items():
            if visits:
                seen, confirmed = self.seconds(name)
                waits = [visit.confirm_after for visit in visits if visit.confirm_after is not None]
                usual, longest = (f"{statistics.median(waits):.2f}초", f"{max(waits):.2f}초") if waits else ("-", "-")
                rows.append((NAMES[name], len(visits), len(waits), f"{seen:.1f}초", f"{confirmed:.1f}초",
                             f"{100 * confirmed / seen:.0f} %", usual, longest))
        return table("대상 | 나온 횟수 | 확정한 횟수 | 보인 시간 | 확정된 시간 | 비율 | 확정까지 (보통) | 확정까지 (가장 길 때)", rows)

    def _visit_table(self):
        rows = []
        for number, (owner, gun) in enumerate(zip(self.visits[GUN_OWNER], self.visits["gun"]), 1):
            seen, confirmed = owner.frames / self.fps, gun.confirmed_frames / self.fps
            rows.append((number, f"{owner.start:.1f}초", f"{seen:.1f}초", wait_text(owner), wait_text(gun),
                         f"{confirmed:.1f}초", f"{100 * confirmed / seen:.0f} %"))
        return table("회차 | 나타난 시각 | 보인 시간 | 발견까지 | 총 확정까지 | 총이 확정된 시간 | 비율", rows)

    def _time_table(self):
        rows = []
        for kind, times in self.times.items():
            middle, slow = statistics.median(times), sorted(times)[int(0.99 * (len(times) - 1))]
            rows.append((kind, len(times), f"{middle:.1f} ms", f"{slow:.1f} ms", f"{1000 / middle:.0f}"))
        return table("경우 | 사진 수 | 보통 | 100장 중 99장은 이 안 | FPS", rows)


def table(head: str, rows) -> str:
    lines = [head, "|".join("---" for _ in head.split("|")), *(" | ".join(map(str, row)) for row in rows)]
    return "\n".join(f"|{line}|" if line.startswith("---") else f"| {line} |" for line in lines)


def wait_text(visit):
    return "확정 못 함" if visit.confirm_after is None else f"{visit.confirm_after:.2f}초"
