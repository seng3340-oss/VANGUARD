"""시험이 함께 쓰는 재료. ROS 없이 pytest 만으로 돌아간다."""
import math
from pathlib import Path

import numpy as np
import pytest

from swat_tactics.core.geometry import Pose
from swat_tactics.core.grid import FREE, WALL, GridSpec
from swat_tactics.core.mission_logic import MissionLogic, State, Status, TaskType
from swat_tactics.core.site import load_site

SITE_FILE = Path(__file__).parents[1] / 'config' / 'temp_airport.yaml'


@pytest.fixture
def site():
    return load_site(SITE_FILE)


def true_map(spec):
    """temp_airport 의 벽과 기둥을 그린 정답 지도."""
    X, Y = spec.centers()
    g = np.full(spec.shape, FREE, np.int8)
    g[(X < .05) | (X > 13.95) | (Y < .05) | (Y > 9.95)] = WALL
    g[(abs(Y - 2.4) < .05) & (abs(X - 2.6) > .45) & (abs(X - 11.) > .45)] = WALL
    g[(abs(X - 7.) < .05) & (Y > 2.4)] = WALL
    g[(abs(Y - 7.2) < .05) & (X < 2.75)] = WALL
    g[(abs(X - 2.7) < .05) & (Y > 7.2) & (abs(Y - 8.6) > .375)] = WALL
    g[(abs(X - 11.2) < .05) & (Y > 7.2)] = WALL
    g[(abs(Y - 7.2) < .05) & (X > 11.2) & (abs(X - 12.6) > .375)] = WALL
    for x, y in ((2., 5.), (4.6, 4.9), (4.6, 7.4), (9., 4.9), (11.7, 4.9), (9.2, 7.4)):
        g[(abs(X - x) < .2) & (abs(Y - y) < .2)] = WALL
    return g


@pytest.fixture
def spec(site):
    return GridSpec.for_site(site.size)


@pytest.fixture
def world(spec):
    return true_map(spec)


class Crew:
    """로봇 두 대를 흉내 낸다. 시험에서 동작 결과를 원하는 대로 돌려줄 수 있다."""

    def __init__(self, site):
        self.log, self.now = [], 0.
        self.m = MissionLogic(site, log=self.log.append)
        self.pose = dict(site.start)
        self.answer, self.sweeps, self.silent = {}, {}, set()
        self.history = []
        self.seen_ids = {}

    def step(self, dt=.2):
        """동작을 바로 끝내는 로봇: GOTO 는 순간이동, SWEEP_STEP 은 방마다 로봇당 2번 뒤 EMPTY."""
        self.now += dt
        for r in self.m.robots:
            t = self.m.task[r]
            if self.seen_ids.get(r) != t.id:
                self.seen_ids[r] = t.id
                self.history.append((self.m.mode.value, r, t.type, t.role))
                self.state = getattr(self, 'state', {})
                self.state[r] = self._do(r, t)
            if r not in self.silent:
                p = self.pose[r]
                self.m.on_status(r, Status(t.id, self.state[r], p, (p.x, p.y), self.now))
        self.m.update(self.now)

    def _do(self, r, t):
        forced = self.answer.get((r, t.type))
        if forced is not None:
            return forced
        if t.type in (TaskType.GOTO, TaskType.CROSS, TaskType.GUARD):
            self.pose[r] = Pose(t.x, t.y, t.yaw)
        if t.type == TaskType.OBSERVE:
            self.pose[r] = Pose(t.x + 1.4 * math.cos(t.yaw), t.y + 1.4 * math.sin(t.yaw), 0.)
        if t.type == TaskType.SWEEP_STEP:
            self.sweeps[r, t.room] = n = self.sweeps.get((r, t.room), 0) + 1
            return State.EMPTY if n > 2 else State.DONE
        return State.RUNNING if t.type == TaskType.GUARD else State.DONE

    def run(self, until, limit=2000):
        for _ in range(limit):
            if until():
                return
            self.step()
        raise AssertionError('기다리던 상태가 되지 않음: ' + self.m.mode.value + '\n' + '\n'.join(self.log[-15:]))

    def mode(self, name):
        self.run(lambda: self.m.mode.value == name)

    def spot(self, robot, label, x, y, n=3):
        for _ in range(n):
            self.m.on_detection(robot, label, .9, x, y)

    def has(self, text):
        return any(text in line for line in self.log)


@pytest.fixture
def crew(site):
    c = Crew(site)
    c.step()
    return c
