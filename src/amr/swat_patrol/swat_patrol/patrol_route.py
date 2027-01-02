#!/usr/bin/env python3
"""로봇 한 대의 순찰: 정해진 지점을 차례로 지나며 일부 지점에서 360도 돌고, 마지막에 도크 앞으로 돌아온다.

patrol_node.py 가 도크에서 나온 뒤 run() 을 부른다. dock_node.py 도 이 코드로 도크 앞까지 간다.
목표 자리에 물건이 있으면 그 자리는 '볼 곳'으로 두고, 벽에 가리지 않는 근처 자리에 서서 목표를 본 뒤 돈다.
물건이 있는지는 가까이 가야 라이다에 보이므로, 이동하는 동안에도 코스트맵을 계속 확인한다.
사용하는 Nav2 액션: /{robot}/compute_path_to_pose, /{robot}/navigate_to_pose, /{robot}/spin
사용하는 토픽: /{robot}/map (벽), /{robot}/global_costmap/costmap (벽 + 라이다로 본 물건)

[함수가 이어지는 순서]
  run()                한 바퀴: 지점마다 아래를 되풀이한다
   ├ pass_by()         회전하지 않는 지점: 지나가기만 한다
   ├ go_near()         회전하는 지점: 그 자리로, 막혔으면 보이는 근처 자리로 간다
   │   ├ _path()       Nav2 에 길이 있는지 물어본다 (움직이지 않음)
   │   ├ _drive()      이동한다. 가는 중 목표가 막히면 멈춘다
   │   └ view_spots()  목표가 보이는 근처 자리를 찾는다
   └ look_around()     제자리 회전
  go()                 도크 앞으로 복귀. dock_node 가 부른다
  _action()            위 함수들이 Nav2 에 일을 시킬 때 모두 거치는 곳. 기다리기, 시간 초과, 취소를 맡는다

[다른 노드에서 받아야 하는 것] 아직 코드로 만들지 않았다. 아래에서 '필요:' 로 자리만 표시했다.
  1. 카메라 켜기/끄기, 카메라가 준비됐다는 응답     (amr_camera)
  2. 회전하는 동안의 감지 결과: 종류, 신뢰도, 위치   (vision)
  3. (완료) 비상 전환: mission_state 를 patrol_node 가 받아 halt 로 멈춘다
  4. 배터리 잔량, 도킹 여부                         (로봇: battery_state, dock_status)
  5. 순찰 상태 보고: 로봇, 몇 번째 목표, 결과
"""
import math
from pathlib import Path
import time

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose, NavigateToPose, Spin
from nav_msgs.msg import OccupancyGrid
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.qos import DurabilityPolicy, QoSProfile

# 아래 값들은 순찰 동작을 조절하는 숫자다. 좌표는 여기가 아니라 config/patrol.yaml 에 있다
CONFIG = Path(get_package_share_directory('swat_patrol')) / 'config' / 'patrol.yaml'     # 순찰 로봇, 도크 앞 자리, 목표 좌표
NAV_TRY = 3             # 한 목표로 이만큼 이동해 보고 안 되면 건너뛴다
BLOCKED_GAP = 0.20      # 목표에서 이 안에 장애물이 있으면 로봇(반지름 0.19)이 설 수 없다 m
BLOCKED_SEC = 1.0       # 이만큼 계속 막혀 있어야 막힌 것으로 본다. 잠깐 찍힌 점은 무시 s
SPOT_GAP = 0.30         # 대신 설 자리는 벽과 물건에서 이만큼 떨어진 곳 m
TARGET_SIZE = 0.35      # 목표에 놓인 물건의 크기. 이 안의 장애물은 시야를 가린다고 보지 않는다 m
SPOT_ASK = 6            # 가까운 자리부터 이만큼만 Nav2 에 길을 물어보고 비교한다
LOOK_SEC = 2.0          # 목표 쪽을 보고 멈춰 있는 시간 s
SLOW_SPIN = 'patrol_spin'        # laptop_a.launch.py 가 켜는 순찰 전용 느린 회전. 없으면 Nav2 의 spin 을 쓴다
SPIN_TIME = 30.0        # 360도 회전 제한 시간 s
TURN_SKIP = math.radians(40)     # 360도에서 최대 이만큼 덜 돈다. 카메라가 좌우로 넓게 봐서 덜 돈 쪽도 화면에 들어온다
TURN_MIN = math.radians(15)      # 다음 길과 이보다 적게 어긋났으면 따로 돌지 않고 바로 출발한다
TURN_REST = 0.5         # 회전을 마친 뒤 로봇이 완전히 설 때까지 기다리는 시간 s
DIR_DIST = 0.3          # 길의 방향을 잴 때 이만큼 떨어진 점을 본다 m
HOME_NEAR = 0.25        # 도크 앞에서 이 안이고 Nav2 소식이 끊기면 도착한 것으로 본다 m
HOME_QUIET = 5.0        # 이만큼 소식이 없으면 끊긴 것으로 본다 s


class Halted(Exception):
    """순찰을 멈춰야 해서 하던 일을 그만둠. 어느 함수 안에 있든 patrol_node 까지 한 번에 빠져나온다."""


def wait_until(node, done, timeout, stop=None):
    """done() 이 참이 될 때까지 기다린다. 0.1초씩 끊어 기다려야 Ctrl+C 가 바로 먹는다. stop() 이 참이면 그만 기다린다."""
    # 기다림을 끝낼 시각
    end = time.monotonic() + timeout
    while rclpy.ok() and not done() and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
        # stop 은 "그만 기다려도 되는지"를 알려주는 함수다. 예: 목표가 막혔는지
        if stop is not None and stop():
            break
    return done()


def wait_future(node, future, timeout, stop=None):
    """future(나중에 올 답)가 끝날 때까지 기다린다."""
    return wait_until(node, future.done, timeout, stop)


class Grid:
    """지도(OccupancyGrid)를 m 좌표로 읽는다. 지도는 작은 칸으로 되어 있고 칸마다 값이 있다.

    0: 빈 곳, 100: 벽이나 물건, -1: 모름. 코스트맵은 벽에 가까울수록 1~99 로 커진다
    """

    def __init__(self, msg):
        # res: 한 칸의 크기 m, (x0, y0): 지도 왼쪽 아래 모서리의 좌표
        i = msg.info
        self.res, self.x0, self.y0 = i.resolution, i.origin.position.x, i.origin.position.y
        # 한 줄로 온 데이터를 세로 x 가로 표로 바꾼다
        self.data = np.array(msg.data, dtype=np.int16).reshape(i.height, i.width)
        # 벽이나 물건이 있는 칸만 골라 칸 가운데의 m 좌표로 바꿔 둔다. gap() 에서 거리를 잴 때 쓴다
        rows, cols = np.nonzero(self.data == 100)
        self.walls = np.c_[self.x0 + (cols + .5) * self.res, self.y0 + (rows + .5) * self.res]

    def at(self, x, y):
        """(x, y) 가 있는 칸의 값. 지도 밖이면 -1(모름)."""
        # m 좌표를 칸 번호로 바꾼다
        row, col = int((y - self.y0) // self.res), int((x - self.x0) // self.res)
        inside = 0 <= row < self.data.shape[0] and 0 <= col < self.data.shape[1]
        return int(self.data[row, col]) if inside else -1

    def gap(self, x, y):
        """가장 가까운 벽이나 물건까지의 거리 m"""
        return float(np.hypot(self.walls[:, 0] - x, self.walls[:, 1] - y).min()) if len(self.walls) else math.inf

    def sees(self, x, y, tx, ty, skip, blocked):
        """(x, y) 에서 (tx, ty) 가 보이는지. 목표에서 skip m 안쪽은 확인하지 않는다."""
        # 두 점을 잇는 직선을 반 칸 간격으로 나눠 하나씩 확인한다. 막힌 칸이 하나라도 있으면 안 보이는 것이다
        # blocked: 칸의 값을 받아 막혔는지 알려주는 함수
        d = math.hypot(tx - x, ty - y)
        n = max(1, int(d / (self.res / 2)))
        return not any(blocked(self.at(x + (tx - x) * k / n, y + (ty - y) * k / n))
                       for k in range(n + 1) if d * (1 - k / n) >= skip)


def path_dir(path, end=False):
    """길이 시작하는 방향(라디안). end=True 면 길이 끝나는 방향. 길이 너무 짧으면 None"""
    points = path[::-1] if end else path
    for p in points[1:]:
        if math.dist(p, points[0]) >= DIR_DIST:
            a, b = (p, points[0]) if end else (points[0], p)
            return math.atan2(b[1] - a[1], b[0] - a[0])
    return None


class RoutePatrol:
    """지점 이동, 회전, 복귀를 맡는다. 노드를 새로 만들지 않고 patrol_node.py 의 노드를 빌려 쓴다."""

    def __init__(self, node, robots, maps=True):
        # maps: 지도와 코스트맵을 받을지. 막힌 자리를 알아내는 데 쓴다. 도크로 가기만 하는 dock_node 는 받지 않는다
        self.node = node
        self.log = node.get_logger()
        # 이동 한 번의 제한 시간과, 목표가 막혔을 때 떨어져서 볼 거리들. patrol.yaml 에 있으면 그 값을 쓴다
        self.nav_timeout = float(node.declare_parameter('nav_timeout_sec', 90.0).value)
        self.view_distances = list(node.declare_parameter('view_distances', [0.6, 0.8, 1.0]).value)
        # 한 번 만든 액션 연결을 계속 쓴다. 쓸 때마다 새로 만들면 연결이 덜 된 채 보내 답을 놓칠 수 있다('응답이 없습니다')
        self.clients = {}
        # 순찰을 멈춰야 하면 참을 주는 함수. patrol_node 가 임무 상태를 보는 함수로 바꿔 넣는다
        self.halt = lambda: False
        # 지금 맡은 지점 번호. 멈췄다가 이어서 할 때 여기부터 한다. 지점 수보다 크면 다 돌고 복귀하는 중이다
        self.point = 1
        self.missed = []
        # 취소가 확인되지 않은 목표. 이것이 남아 있으면 로봇이 아직 움직일 수 있다
        self.left = None
        # 마지막으로 들은 로봇의 방향(라디안). 회전할 쪽을 고를 때 쓴다
        self.yaw = {}
        # True 면 지점마다 patrol.yaml 에 적은 방향으로 맞춘다. False 면 들어온 방향 그대로 선다
        self.match_yaw = node.declare_parameter('match_yaw', False).value
        # 로봇 이름으로 찾는 표들. 지점, 회전할 번호, 도크 앞 자리, 벽 지도, 코스트맵
        self.routes, self.spins, self.homes, self.maps, self.costmaps = {}, {}, {}, {}, {}
        keep = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)     # 먼저 보낸 지도도 받는다
        for robot in robots:
            # patrol.yaml 에서 이 로봇의 좌표를 읽는다. route 는 [x, y, 방향, x, y, 방향, ...] 처럼 한 줄로 적혀 있다
            route = list(node.declare_parameter(f'{robot}.route', [0.0]).value)
            home = list(node.declare_parameter(f'{robot}.home', [0.0]).value)
            spins = list(node.declare_parameter(f'{robot}.spin_at', [0]).value)
            # 잘못 적었으면 로봇이 움직이기 전에 여기서 멈춘다
            if len(route) % 3 or len(home) != 3 or not all(1 <= n <= len(route) // 3 for n in spins):
                raise ValueError(f'{robot}: route 와 home 은 (x, y, 방향)씩, spin_at 은 지점 번호여야 합니다. config/patrol.yaml 확인')
            self.spins[robot] = spins
            # 한 줄로 적힌 값을 세 개씩 끊어 [[x, y, 방향], ...] 으로 만든다
            self.routes[robot] = [route[k:k + 3] for k in range(0, len(route), 3)]
            self.homes[robot] = home
            # Nav2 와 미리 연결해 둔다. 언도킹하는 동안 연결이 끝난다
            for name, kind in (('compute_path_to_pose', ComputePathToPose), ('navigate_to_pose', NavigateToPose), ('spin', Spin), (SLOW_SPIN, Spin)):
                self._client(robot, name, kind)
            if not maps:
                continue
            # 새 지도가 올 때마다 Grid 로 바꿔 최신 것만 저장한다. map 은 벽, costmap 은 벽 + 라이다로 본 물건이다
            node.create_subscription(OccupancyGrid, f'/{robot}/map',
                                     lambda m, r=robot: self.maps.__setitem__(r, Grid(m)), keep)
            node.create_subscription(OccupancyGrid, f'/{robot}/global_costmap/costmap',
                                     lambda m, r=robot: self.costmaps.__setitem__(r, Grid(m)), keep)

    def run(self, robot):
        """지점을 한 바퀴 돈다. 도크로 돌아가는 것은 dock_node 가 한다. 멈췄던 순찰이면 self.point 지점부터 이어서 한다."""
        # 필요: 카메라 켜기 요청을 보내고, 준비됐다는 응답을 받은 뒤 출발
        # 지도와 코스트맵이 들어올 때까지 최대 5초 기다린다. 없어도 순찰은 하지만 막힌 자리를 알아채지 못한다
        end = time.monotonic() + 5.0
        while rclpy.ok() and not (robot in self.maps and robot in self.costmaps) and time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.1)
            self._check()
        if not (robot in self.maps and robot in self.costmaps):
            self.log.warning(f'[{robot}] 지도나 코스트맵이 안 들어와, 목표가 막히면 대신 볼 자리를 찾지 못합니다.')
        # 확인하지 못한 지점 번호를 모아 마지막에 알려준다. 한 곳을 못 가도 순찰은 계속한다
        if self.point == 1:
            self.missed = []
        missed = self.missed
        # 지점을 1번부터 차례로 돈다
        for i, (x, y, yaw) in enumerate(self.routes[robot], 1):
            # 이미 돈 지점은 건너뛴다
            if i < self.point:
                continue
            self.point = i
            # 필요: 배터리 부족이면 여기서 순찰을 멈춘다
            name = f'지점 {i}/{len(self.routes[robot])}'
            # spin_at 에 없는 지점은 지나가기만 하고 다음으로 넘어간다
            if i not in self.spins[robot]:
                self.pass_by(robot, x, y, yaw, name)
                continue
            # spin_at 에 있는 지점: 먼저 그 자리로 간다. 못 가면 기록하고 다음 지점으로 넘어간다
            if not self.go_near(robot, x, y, yaw, name):
                missed.append(i)
                continue
            # 필요: 회전 시작을 vision 에 알리고, 도는 동안의 감지 결과를 받는다.
            #       사람이나 의심 물체가 있으면 관제에 알리고 비상 전환 여부를 기다린다
            # 다음에 갈 곳을 알려줘서 그쪽을 보며 회전이 끝나게 한다. 마지막 지점 다음은 도크 앞이다
            if not self.look_around(robot, (self.routes[robot] + [self.homes[robot]])[i]):
                missed.append(i)
            # 필요: 이 목표의 확인 결과를 관제에 보고

        self.point = len(self.routes[robot]) + 1
        # 필요: 카메라 끄기 요청
        if missed:
            self.log.warning(f'[{robot}] 확인하지 못한 지점: {missed}')

    def pass_by(self, robot, x, y, yaw_deg, name):
        """지나가기만 하는 지점. 막혀 있거나 못 가면 다음 지점으로 넘어간다."""
        if self.blocked(robot, x, y):
            self.log.warning(f'[{robot}] {name} 자리에 물건이 있어 건너뜀')
            return
        if not self.match_yaw:
            yaw_deg = self._arrive_dir(self._path(robot, x, y, yaw_deg), yaw_deg)
        self.log.info(f'[{robot}] {name} 지나감 ({x:.2f}, {y:.2f})')
        # _drive() 는 (도착했는지, 마지막 위치)를 준다. [0] 은 도착했는지
        if not self._drive(robot, x, y, yaw_deg, (x, y))[0]:
            self.log.warning(f'[{robot}] {name} 에 가지 못해 다음 지점으로 감')

    def go_near(self, robot, x, y, yaw_deg, name):
        """목표로 간다. 물건이 있어 못 서면 목표가 보이는 근처 자리로 간다. 돌아볼 자리에 섰으면 True."""
        here = self.homes[robot][:2]        # 지금 위치. Nav2 가 알려주면 바뀐다
        if self.blocked(robot, x, y):
            self.log.warning(f'[{robot}] {name} 자리에 물건이 있음')
        else:
            # [1단계] 원래 자리로 가 본다. 출발하기 전에 길이 있는지 먼저 물어본다
            path = self._path(robot, x, y, yaw_deg)
            if path:
                here = path[0]
                if not self.match_yaw:
                    yaw_deg = self._arrive_dir(path, yaw_deg)
                self.log.info(f'[{robot}] {name} 이동 ({x:.2f}, {y:.2f})')
                done, here = self._drive(robot, x, y, yaw_deg, here)
                # 목표가 막히면 Nav2 는 근처에 서고도 성공이라고 하므로 실제로 선 곳을 확인한다
                if done and math.dist(here, (x, y)) <= TARGET_SIZE:
                    return True
                self.log.warning(f'[{robot}] {name} 자리에 서지 못함')

        # [2단계] 원래 자리에 못 섰을 때: 목표가 보이는 근처 자리마다 길이를 물어 가까운 순서로 고른다
        spots = []
        for sx, sy in self.view_spots(robot, x, y, here):
            path = self._path(robot, sx, sy, 0.0)
            # 길의 끝이 그 자리에서 10 cm 안이어야 실제로 갈 수 있는 자리다. 길이는 점 사이 거리를 모두 더한 값이다
            if path and math.dist(path[-1], (sx, sy)) <= 0.1:
                spots.append((sum(math.dist(a, b) for a, b in zip(path, path[1:])), sx, sy))
            if len(spots) >= SPOT_ASK:
                break
        # 길이 짧은 자리부터 최대 NAV_TRY 곳을 가 본다
        for n, (_, sx, sy) in enumerate(sorted(spots)[:NAV_TRY], 1):
            self.log.info(f'[{robot}] {name} 이 보이는 자리로 이동 ({sx:.2f}, {sy:.2f}) {n}/{NAV_TRY}')
            # 그 자리에서 목표를 바라보는 방향
            face = math.degrees(math.atan2(y - sy, x - sx))
            done, here = self._drive(robot, sx, sy, face, here)
            # 도착했고 실제로 선 곳에서도 목표가 보이면 잠깐 바라본 뒤 끝낸다
            if done and self.visible(robot, *here, x, y):
                self.log.info(f'[{robot}] {name} 쪽을 {LOOK_SEC:.0f}초 봄')
                self._wait(LOOK_SEC)
                return True
        # [3단계] 어느 자리에도 못 갔지만, 지금 선 곳에서 목표가 가깝고 보이면 여기서 확인한다
        if math.dist(here, (x, y)) <= max(self.view_distances) and self.visible(robot, *here, x, y):
            self.log.warning(f'[{robot}] {name} 이 보이는 ({here[0]:.2f}, {here[1]:.2f})에서 막혀 이 자리에서 확인')
            return True
        self.log.error(f'[{robot}] {name} 을 볼 수 있는 자리로 갈 수 없음')
        return False

    def _arrive_dir(self, path, yaw_deg):
        """길을 따라 들어오는 방향(도). 이 방향으로 서면 도착해서 따로 맞추느라 돌지 않는다. 길을 모르면 적힌 방향"""
        way = path_dir(path, end=True)
        return yaw_deg if way is None else math.degrees(way)

    def blocked(self, robot, x, y):
        """그 자리에 장애물이 있어 로봇이 설 수 없는지"""
        return robot in self.costmaps and self.costmaps[robot].gap(x, y) < BLOCKED_GAP

    def visible(self, robot, x, y, tx, ty):
        """(x, y) 에서 목표까지 벽이나 다른 물건에 가리지 않는지"""
        # walls: 지도에 있는 벽, now: 지금 라이다로 본 것까지 더한 코스트맵
        walls, now = self.maps.get(robot), self.costmaps.get(robot)
        if walls is None or now is None:
            return False
        skip = 0.0 if walls.at(tx, ty) == 0 else TARGET_SIZE      # 목표가 지도에 있는 물건 위면 그 물건은 뺀다
        # 벽에도, 지금 있는 물건에도 가리지 않아야 보이는 것이다. 목표에 놓인 물건 자체는 가린 것으로 치지 않는다
        return walls.sees(x, y, tx, ty, skip, lambda v: v != 0) and now.sees(x, y, tx, ty, TARGET_SIZE, lambda v: v == 100)

    def view_spots(self, robot, x, y, here):
        """목표를 볼 수 있는 자리들. here 에서 가까운 순서"""
        if robot not in self.maps or robot not in self.costmaps:
            return []
        walls, now = self.maps[robot], self.costmaps[robot]
        # 목표를 중심으로 view_distances 거리마다 16방향(22.5도 간격)에 점을 찍어 후보로 삼는다
        ring = [(x + d * math.cos(k * math.pi / 8), y + d * math.sin(k * math.pi / 8))
                for d in self.view_distances for k in range(16)]
        # 빈 곳이고, 벽과 물건에서 SPOT_GAP 이상 떨어져 있고, 목표가 보이는 후보만 남긴다
        good = [p for p in ring if walls.at(*p) == 0 and min(walls.gap(*p), now.gap(*p)) >= SPOT_GAP
                and self.visible(robot, *p, x, y)]
        return sorted(good, key=lambda p: math.dist(p, here))

    def _path(self, robot, x, y, yaw_deg):
        """Nav2 가 계산한 길 [(x, y), ...]. 첫 점이 로봇의 지금 위치다. 길이 없으면 빈 목록"""
        # 길만 계산하는 요청이라 로봇은 움직이지 않는다. use_start=False: 지금 로봇 위치에서 출발
        goal = ComputePathToPose.Goal(goal=self._pose(x, y, yaw_deg), use_start=False)
        found = self._action(robot, 'compute_path_to_pose', ComputePathToPose, goal, 10.0, server_wait=3.0, quiet=True)
        return [(p.pose.position.x, p.pose.position.y) for p in found.path.poses] if found else []

    def _note_yaw(self, robot, m):
        """이동 중간 소식에서 로봇의 방향을 적어 둔다."""
        q = m.feedback.current_pose.pose.orientation
        self.yaw[robot] = 2 * math.atan2(q.z, q.w)

    def _drive(self, robot, x, y, yaw_deg, here):
        """이동한다. 가는 중에 그 자리가 막힌 것이 보이면 멈춘다. (도착했는지, 마지막 위치)"""
        # last: 마지막으로 들은 로봇 위치, since: 목표가 막힌 것을 처음 본 시각
        # 안쪽 함수에서 값을 바꾸려고 리스트에 담았다
        last, since = [here], [None]

        def seen(m):
            p = m.feedback.current_pose.pose.position
            last[0] = (p.x, p.y)
            self._note_yaw(robot, m)

        def stop():
            # 뚫려 있으면 시각을 지우고, 막혀 있으면 처음 본 시각을 적는다. BLOCKED_SEC 넘게 계속 막혀 있을 때만 멈춘다
            if not self.blocked(robot, x, y):
                since[0] = None
            elif since[0] is None:
                since[0] = time.monotonic()
            return since[0] is not None and time.monotonic() - since[0] >= BLOCKED_SEC

        done = self._action(robot, 'navigate_to_pose', NavigateToPose, NavigateToPose.Goal(pose=self._pose(x, y, yaw_deg)),
                            self.nav_timeout, feedback=seen, stop=stop)
        return done is not None, last[0]

    def _wait(self, seconds):
        """seconds 초 기다린다. sleep 과 달리 기다리는 동안에도 지도 같은 토픽을 계속 받는다."""
        end = time.monotonic() + seconds
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.1)
            self._check()

    def _check(self):
        """순찰을 멈춰야 하면 여기서 빠져나간다."""
        if self.halt():
            raise Halted

    def go(self, robot, x, y, yaw_deg, name):
        """정해진 자리로만 간다. 도킹하려면 정확히 서야 하는 도크 앞 복귀에 쓴다."""
        near = [None]           # 도크 앞에 있다는 소식을 마지막으로 받은 시각

        def seen(m):
            p = m.feedback.current_pose.pose.position
            self._note_yaw(robot, m)
            near[0] = time.monotonic() if math.dist((p.x, p.y), (x, y)) <= HOME_NEAR else None

        def arrived():
            """Nav2 는 끝났는데 와이파이가 느려 '도착' 답만 놓친 경우"""
            return near[0] is not None and time.monotonic() - near[0] >= HOME_QUIET

        for n in range(1, NAV_TRY + 1):
            # 처음에는 번호를 안 보여주고, 다시 시도할 때만 보여준다
            again = f' (다시 시도 {n}/{NAV_TRY})' if n > 1 else ''
            self.log.info(f'[{robot}] {name} ({x:.2f}, {y:.2f}){again}')
            near[0] = None
            self.yaw.pop(robot, None)
            goal = NavigateToPose.Goal(pose=self._pose(x, y, yaw_deg))
            # 도착했다는 답을 받았거나, 답은 놓쳤어도 도크 앞에 있으면(arrived) 성공이다
            if self._action(robot, 'navigate_to_pose', NavigateToPose, goal, self.nav_timeout, feedback=seen,
                            stop=arrived, stop_text='도착 답을 못 받았지만 도크 앞에 있어 도착으로 봄') or arrived():
                return True
        self.log.error(f'[{robot}] {name} 이동 실패')
        return False

    def _pose(self, x, y, yaw_deg):
        """지도 좌표 (x, y, 방향 도)를 Nav2 가 받는 PoseStamped 로 바꾼다."""
        # ROS 는 방향을 쿼터니언(z, w)으로 받으므로 도 -> 라디안 -> 쿼터니언으로 바꾼다
        yaw, p = math.radians(yaw_deg), PoseStamped()
        p.header.frame_id, p.header.stamp = 'map', self.node.get_clock().now().to_msg()
        p.pose.position.x, p.pose.position.y = float(x), float(y)
        p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return p

    def look_around(self, robot, after=None):
        """제자리에서 한 바퀴 둘러본다. after: 다음에 갈 곳 [x, y, 방향]. 알려주면 다음 길의 반대쪽으로 돌고, 짧은 쪽으로 되돌아 그 길을 보고 선다.

        예) 다음 길이 오른쪽 90도: 왼쪽으로 320도 돌고(오른쪽 40도를 보고 섬), 오른쪽으로 50도만 돌아 다음 길을 본다
            다음 길이 오른쪽 30도: 왼쪽으로 330도 돌면 바로 다음 길을 보고 선다
        팀 코드 tactical_search_node.py 의 send_spin() 과 같은 Nav2 액션이다.
        """
        # 2*pi 라디안 = 360도. 양수는 왼쪽, 음수는 오른쪽으로 돈다
        turn, rest = 2 * math.pi, 0.0
        way = path_dir(self._path(robot, *after)) if after and robot in self.yaw else None
        if way is not None:
            # 지금 보는 방향에서 다음 길까지의 각도 (-180~180도). 그 반대쪽으로 돈다
            left = math.remainder(way - self.yaw[robot], 2 * math.pi)
            turn = -math.copysign(2 * math.pi - min(abs(left), TURN_SKIP), left)
            # 다 돈 뒤 다음 길까지 남는 각도. remainder 가 -180~180도로 바꿔 주므로 항상 짧은 쪽이다
            rest = math.remainder(left - turn, 2 * math.pi)
        done = self._turn(robot, turn, '둘러보기')
        # 둘러본 뒤 다음 길 쪽으로 돈다. 실패해도 출발할 때 Nav2 가 맞추므로 결과는 보지 않는다
        if done and abs(rest) > TURN_MIN:
            self._turn(robot, rest, '다음 길 쪽')
        return done

    def _turn(self, robot, angle, why):
        """제자리에서 angle 라디안만큼 돌고 완전히 설 때까지 기다린다. 양수는 왼쪽, 음수는 오른쪽"""
        self.log.info(f'[{robot}] {why}: {"왼쪽" if angle > 0 else "오른쪽"}으로 {abs(math.degrees(angle)):.0f}도 회전')
        goal = Spin.Goal(target_yaw=angle, time_allowance=Duration(seconds=SPIN_TIME).to_msg())
        # 작전과 함께 켜면 Nav2 의 spin 은 빠르다(1.0 rad/s). 순찰은 천천히 살펴봐야 하므로 느린 회전이 있으면 그것을 쓴다
        name = SLOW_SPIN if self._client(robot, SLOW_SPIN, Spin).server_is_ready() else 'spin'
        done = self._action(robot, name, Spin, goal, SPIN_TIME + 5.0)
        self._wait(TURN_REST)
        return done

    def _client(self, robot, name, action_type):
        """이 액션의 연결. 처음 한 번만 만들고 다음부터는 같은 것을 준다."""
        topic = f'/{robot}/{name}'
        if topic not in self.clients:
            self.clients[topic] = ActionClient(self.node, action_type, topic)
        return self.clients[topic]

    def _action(self, robot, name, action_type, goal, timeout, server_wait=15.0, feedback=None, quiet=False,
                stop=None, stop_text='가려던 자리가 막혀 멈춤', can_halt=True):
        """액션을 보내고 끝까지 기다린다. 성공하면 결과, 아니면 None. 시간 초과, stop(), Ctrl+C 면 취소해서 로봇을 세운다.

        순찰을 멈춰야 하면(self.halt) 취소하고 Halted 로 빠져나간다. can_halt=False 면 멈추지 않고 끝까지 한다(언도킹).
        """
        # 액션 = 오래 걸리는 일을 시키고, 중간 소식과 결과를 받고, 취소도 할 수 있는 통신
        # 순서: 서버 찾기 -> 목표 보내기 -> 수락 확인 -> 결과 기다리기
        halt = self.halt if can_halt else (lambda: False)
        if halt():
            raise Halted
        client = self._client(robot, name, action_type)
        # handle: 수락된 목표(취소할 때 필요), result: 나중에 올 결과
        handle = result = None
        # 1. 서버(Nav2 나 로봇)가 켜져 있는지
        if not wait_until(self.node, client.server_is_ready, server_wait, halt):
            if halt():
                raise Halted
            self.log.error(f'[{robot}] {name} 액션 서버에 연결할 수 없습니다.')
            return None
        # 2. 목표를 보낸다
        sent = client.send_goal_async(goal, feedback_callback=feedback)
        try:
            # 3. 받았다는 답을 15초까지 기다린다
            if not wait_future(self.node, sent, 15.0, halt):
                if halt():
                    raise Halted
                self.log.error(f'[{robot}] {name} 응답이 없습니다.')
                return None
            handle = sent.result()
            # 거부됨: 서버는 있지만 일을 받을 상태가 아니다. Nav2 가 덜 켜졌을 때 자주 나온다
            if not handle.accepted:
                self.log.error(f'[{robot}] {name} 골이 거부되었습니다.')
                handle = None
                return None
            # 4. 끝날 때까지 기다린다. 못 끝났으면 stop() 때문인지 시간 초과인지 나눠서 알린다
            result = handle.get_result_async()
            if not wait_future(self.node, result, timeout, lambda: halt() or (stop is not None and stop())):
                if halt():
                    raise Halted
                if stop is not None and stop():
                    self.log.warning(f'[{robot}] {stop_text}')
                else:
                    self.log.error(f'[{robot}] {name} 시간 초과')
                return None
            # 5. 끝났으면 성공인지 본다. status 4: 성공, 5: 취소됨, 6: Nav2 가 포기함
            status = result.result().status
            if status != GoalStatus.STATUS_SUCCEEDED and not quiet:
                self.log.error(f'[{robot}] {name} 실패 (status={status})')
            return result.result().result if status == GoalStatus.STATUS_SUCCEEDED else None
        finally:
            # [중요] 시간 초과, stop(), Halted, Ctrl+C 로 나올 때도 여기를 거친다. 아직 안 끝난 목표는 취소해야 로봇이 멈춘다
            self.left = None
            if handle is None and wait_future(self.node, sent, 2.0) and sent.result().accepted:
                handle = sent.result()          # 수락 응답이 늦게 온 목표도 취소한다
            if not sent.done() or handle is not None and (result is None or not result.done()):
                self.left = sent
                self.settle()

    def settle(self):
        """남은 목표를 취소하고 끝난 것까지 확인한다. 남은 것이 없으면 True. 답이 없으면 False 이고, 다시 불러도 된다."""
        if self.left is None:
            return True
        if not wait_future(self.node, self.left, 2.0):
            return False
        handle = self.left.result()
        if handle.accepted:
            result = handle.get_result_async()
            wait_future(self.node, handle.cancel_goal_async(), 3.0)
            if not wait_future(self.node, result, 3.0):
                return False
        self.left = None
        return True
