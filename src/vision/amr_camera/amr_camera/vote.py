"""확정 규칙: 최근 4장 중 3장에서 보여야 확정한다. 한 장의 실수로 알리지 않기 위해서다."""
from collections import deque

from .settings import FORGET_AFTER, VOTES_NEEDED, VOTES_WINDOW


class Vote:
    def __init__(self):
        self.votes = deque(maxlen=VOTES_WINDOW)
        self.last_time = float("-inf")

    def add(self, time: float, seen: bool):
        """이번 사진의 판단을 기록한다. 오래 안 보였으면 앞의 기록을 지우고 새로 센다."""
        if self.expired(time):
            self.votes.clear()
        self.last_time = time
        self.votes.append(seen)

    def miss(self, time: float):
        """물체가 이번 사진에 없음. 마지막으로 본 시각은 바꾸지 않아, 계속 없으면 기록이 만료된다."""
        if self.votes and not self.expired(time):
            self.votes.append(False)

    def expired(self, time: float) -> bool:
        return time - self.last_time > FORGET_AFTER

    def count(self, time: float) -> int:
        """최근 4장 중 보인 장수"""
        return 0 if self.expired(time) else sum(self.votes)

    def confirmed(self, time: float) -> bool:
        return self.count(time) >= VOTES_NEEDED
