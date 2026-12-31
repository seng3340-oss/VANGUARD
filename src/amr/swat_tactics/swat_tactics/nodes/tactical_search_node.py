"""노드 tactical_search (로봇마다 1개): mission_manager 가 준 동작 하나를 Nav2 로 수행한다.

이 노드는 cmd_vel 을 직접 내보내지 않는다. 이동은 모두 Nav2 를 거치므로 장애물 회피와 충돌 감시가 그대로 살아 있다.

구독  tactical_task, site_transform            할 동작, map -> site 변환
      /swat/map, /swat/seen, /swat/mission_state  합친 지도, 두 대가 본 곳, 임무 상태(살아 있다는 신호)
      /<짝>/tactical_status                    짝의 위치
      plan, /<짝>/plan, /<짝>/site_transform   두 로봇의 Nav2 경로. 길이 겹치면 한 대가 기다린다
      scan                                     내 라이다에 찍힌 짝. 짝까지의 거리를 직접 재서 간격을 지킨다
      oakd/rgb/camera_info                     카메라 시야각
발행  tactical_status (5 Hz), seen (1 Hz), speed_limit
      virtual_obstacles (PointCloud2, 5 Hz)   Nav2 지도에 넣을 가상 장애물: 짝의 실제 크기, 투명 박스, 위험 물건 둘레
Nav2  navigate_to_pose, spin 액션
"""
import math

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, TransformStamped
from lifecycle_msgs.msg import State as Lifecycle
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import FollowPath, NavigateToPose, Spin
from nav2_msgs.msg import SpeedLimit
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, LaserScan, PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformException, TransformListener

from swat_interfaces.msg import MissionState, TacticalStatus, TacticalTask
from swat_interfaces.ros import json_publisher, json_subscription

from ..core.entry import PASS_GAP
from ..core.geometry import Pose, wrap
from ..core.grid import NEW_OBJECT, GridSpec, from_occupancy
from ..core.keep_apart import must_wait, remaining
from ..core.partner_range import locate
from ..core.room_search import IDLE_STAY, RoomSearch
from ..core.site import load_site
from .common import LATCHED, SITE_FRAME, grid_msg, pose_from_transform, transform_from_msg

HEARTBEAT = 0.5             # mission_manager 의 신호(0.2초 간격)가 이만큼 끊기면 멈춘다. 감속까지 1초 안에 서려는 값 (SR-14)
MAX_VIEW_RATE = 1.2         # 이보다 빨리 돌 때 찍힌 화면은 흐려서 '본 것'으로 치지 않는다 rad/s
NAV_RETRY = 3               # Nav2 가 실패하면 다시 보내는 횟수
MOVE_TIMEOUT = 90.0
SEEN_RESET = 3.0            # 사건 직후 이 시간 동안은 늦게 도착한 '순찰 때 본 곳'을 받지 않는다 s
GUARD_LOOK = 4.0            # 문밖 경계에서 한 방향을 보는 시간 s
PARTNER_SIZE = 0.38         # 라이다에는 짝의 위쪽 기둥만 보일 수 있어 몸통(0.17) + 여유(0.21)로 넣는다. 정지 규칙(15 cm)보다 지도 한 칸(5 cm) 넓어야 Nav2 길이 규칙에 안 걸린다 m
RANGE_USE, FIX_KEEP = 1.6, 2.5      # 짝이 이 안에 있을 때 라이다로 재고 m, 잰 차이를 이만큼 기억한다 s
NO_ANSWER = 5.0             # Nav2 가 목표를 받았다는 답이 이만큼 없으면 다시 보낸다 s
LOOK_EVERY = 0.8            # 서 있는 동안 볼 방향을 다시 고르는 간격 s
CLEARING = ('STACK', 'CROSS_ENTRY', 'SWEEP', 'VERIFY', 'SMALL_STACK', 'SMALL_ENTRY', 'JOIN')     # 클리어하는 중인 임무 상태
YIELD_MIN, YIELD_MAX = 0.6, 8.0    # 짝에게 양보하는 시간. 짝이 이만큼 안 움직이면 다른 자리나 다른 길을 찾는다 s
VIRTUAL_Z = 0.17            # 라이다(0.193 m)와 같은 높이 칸(15~20 cm)에 찍어야 짝이 떠난 뒤 라이다가 지운다. 다른 칸이면 지나간 자국이 벽처럼 남는다
CROSS_SIZE = 0.25           # 교차 진입 때는 짝이 앞에서 움직이므로 작게 넣는다. 15 cm 는 keep_apart 가 먼저 지킨다 m
AVOID_SIZE = {'transparent_box': .25, 'bomb': .35, 'bag': .35, 'unknown': .30}     # Nav2 가 돌아갈 반지름 m
BLOCKED = '짝이 길을 막음'    # 상태의 note. 서 있던 짝이 이것을 보면 길을 비켜 준다
T = TacticalTask
S = TacticalStatus


class TacticalSearch(Node):
    def __init__(self):
        super().__init__('tactical_search')
        self.robot = self.get_namespace().strip('/')
        self.site = load_site(self.declare_parameter('site_file', '').value)
        self.partner = next(r for r in self.site.start if r != self.robot)
        self.known_map = self.declare_parameter('known_map', True).value        # False: SLAM 방식이라 새 물체를 따로 표시하지 않음
        self.search = RoomSearch(GridSpec.for_site(self.site.size), tuning=self.site.tuning)
        self.own_seen = np.zeros(self.search.spec.shape, bool)
        self.task, self.state, self.note = None, S.RUNNING, '대기'
        self.goal = None                                # 가고 있는 자리 (site 좌표)
        self.to_site = None                             # map -> site 변환
        self.partner_goal = None
        self.partner_pose, self.targets, self.avoid = None, [], []
        self.heard, self.heard_goal, self.fix, self.t_fix, self.t_scan = None, None, (0., 0.), -9., 0.    # 짝이 알려 준 자세, 라이다로 잰 차이
        self.have_map, self.t_heart, self.halted = False, None, False
        self.last_look = None
        self.nav_goal, self.token, self.busy = None, 0, False    # 진행 중인 Nav2 목표
        self.retry, self.t_send, self.t_wait = 0, 0., 0.
        self.guard_at = None
        self.idling, self.t_look = False, 0.            # 서 있는 동안 미확인 쪽으로 도는 중인지
        self.route, self.partner_plan = None, None     # 두 로봇의 Nav2 경로 (site 좌표)
        self.partner_to_site, self.driving, self.yield_at, self.yield_seen = None, False, None, None
        self.partner_blocked, self.aside, self.sent_gap = False, False, 9.
        self.mission, self.room, self.t_reset = 'STANDBY', '', -SEEN_RESET

        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.nav, self.spin_client = ActionClient(self, NavigateToPose, 'navigate_to_pose'), ActionClient(self, Spin, 'spin')
        self.follow, self.pub_plan = ActionClient(self, FollowPath, 'follow_path'), self.create_publisher(Path, 'plan', 10)
        self.nav_active, self.nav_state = False, self.create_client(GetState, 'bt_navigator/get_state')
        self.create_timer(1., self.check_nav2)
        json_subscription(self, TacticalTask, 'tactical_task', self.on_task, LATCHED)
        self.create_subscription(TransformStamped, 'site_transform', self.on_transform, LATCHED)
        self.create_subscription(OccupancyGrid, '/swat/map', self.on_map, LATCHED)
        self.create_subscription(OccupancyGrid, '/swat/seen', self.on_seen, LATCHED)
        json_subscription(self, MissionState, '/swat/mission_state', self.on_mission, 10)
        json_subscription(self, TacticalStatus, f'/{self.partner}/tactical_status', self.on_partner, 10)
        self.create_subscription(Path, 'plan', lambda m: setattr(self, 'route', self.on_plan(m, self.to_site)), 10)
        self.create_subscription(Path, f'/{self.partner}/plan', lambda m: setattr(self, 'partner_plan', self.on_plan(m, self.partner_to_site)), 10)
        self.create_subscription(TransformStamped, f'/{self.partner}/site_transform', lambda m: setattr(self, 'partner_to_site', transform_from_msg(m)), LATCHED)
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, 'oakd/rgb/camera_info', self.on_camera, qos_profile_sensor_data)
        self.pub_status = json_publisher(self, TacticalStatus, 'tactical_status', 10)
        self.pub_seen = self.create_publisher(OccupancyGrid, 'seen', LATCHED)
        self.pub_virtual = self.create_publisher(PointCloud2, 'virtual_obstacles', 1)
        self.pub_speed = self.create_publisher(SpeedLimit, 'speed_limit', 1)
        self.create_timer(0.1, self.watch)              # 본 곳 기록
        self.create_timer(0.2, self.tick)               # 동작 수행과 상태 보고
        self.create_timer(1.0, lambda: self.pub_seen.publish(grid_msg(self.own_seen * 100, self.search.spec, self.get_clock().now().to_msg())))

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # ------------------------------------------------------------ 입력
    def on_transform(self, m):
        self.to_site = transform_from_msg(m)

    def on_map(self, m):
        added = np.asarray(m.data, np.int8).reshape(m.info.height, m.info.width) == NEW_OBJECT
        self.search.set_map(from_occupancy(m.data, m.info.height, m.info.width), added if added.any() or self.known_map else None)
        self.have_map = True

    def on_seen(self, m):
        if self.now() - self.t_reset < SEEN_RESET:
            return
        self.search.seen |= np.asarray(m.data, np.int8).reshape(self.search.spec.shape) > 0

    def on_mission(self, m):
        self.t_heart = self.now()
        if self.mission in ('STANDBY', 'PATROL') and m.state not in ('STANDBY', 'PATROL'):
            self.forget_seen()
        self.mission, self.room = m.state, m.room
        self.targets = [(t.x, t.y) for t in m.targets if t.label != 'box']   # 박스는 라이다에 보여 Nav2 가 알아서 피한다
        self.avoid = [(t.x, t.y, AVOID_SIZE[t.label]) for t in m.targets if t.label in AVOID_SIZE]

    def forget_seen(self):
        """B01. 사건이 나면 순찰 때 본 곳도 다시 봐야 한다. 그 뒤에 물건이나 사람이 들어왔을 수 있다."""
        self.search.seen[:], self.own_seen[:], self.search.tries[:] = False, False, 0
        self.search.visited.clear()
        self.t_reset = self.now()
        self.get_logger().info(f'[B01][{self.robot}] 사건 발생 -> 순찰 때 본 곳을 지우고 처음부터 다시 확인')

    def on_partner(self, m):
        self.heard = Pose(m.x, m.y, m.yaw) if m.ready else None
        self.heard_goal = Pose(m.goal_x, m.goal_y, m.goal_yaw)
        self.partner_blocked = m.note == BLOCKED
        self.place_partner()

    def place_partner(self):
        """짝이 알려 준 위치에 라이다로 잰 차이를 더한다. 짝의 길과 목표도 같은 만큼 옮긴다."""
        dx, dy = self.fix if self.now() - self.t_fix < FIX_KEEP else (0., 0.)
        move = lambda p: Pose(p.x + dx, p.y + dy, p.yaw) if p else None
        self.partner_pose, self.partner_goal = move(self.heard), move(self.heard_goal)

    def on_scan(self, m):
        """내 라이다에 찍힌 짝을 찾아, 짝이 알려 준 위치와의 차이를 0.2초마다 고친다."""
        p, now = self.pose(), self.now()
        if p is None or self.heard is None or not self.have_map or now - self.t_scan < .19 or p.distance(self.heard) > RANGE_USE:
            return
        self.t_scan = now
        try:
            laser = self.to_site.pose(pose_from_transform(self.tf.lookup_transform('map', m.header.frame_id, Time.from_msg(m.header.stamp)).transform))
        except TransformException:
            return
        found = locate(m.ranges, m.angle_min, m.angle_increment, laser, self.heard, self.search.off_wall)
        if found is None:
            return
        k = .5 if now - self.t_fix < FIX_KEEP else 1.
        self.fix = tuple(o + k * (d - o) for o, d in zip(self.fix, (found.x - self.heard.x, found.y - self.heard.y)))
        self.t_fix = now
        self.place_partner()

    def partner_spots(self):
        """짝이 있는 자리와 가려는 자리. 둘 다 비켜서 고른다."""
        return [self.partner_pose, self.partner_goal] if self.partner_pose else None

    @staticmethod
    def on_plan(m, to_site):
        return [to_site.point(q.pose.position.x, q.pose.position.y) for q in m.poses] if to_site else None

    def partner_way(self):
        """짝이 지금 가고 있는 길. 서 있거나, 받은 경로가 지금 목표의 것이 아니면 None."""
        a, g, way = self.partner_pose, self.partner_goal, self.partner_plan
        if not (a and g and way):
            return None
        dx, dy = a.x - self.heard.x, a.y - self.heard.y
        way = [(x + dx, y + dy) for x, y in way]
        if a.distance(g) < .16 or math.hypot(way[-1][0] - g.x, way[-1][1] - g.y) > .35:
            return None
        return way

    def partner_line(self):
        """짝이 지나갈 길 위의 점(20 cm 간격). 그 옆에는 서지 않는다."""
        way = self.partner_way()
        return [Pose(x, y) for x, y in remaining(way, self.partner_pose, 9.)[0][::4]] if way else []

    def on_camera(self, m):
        if m.k[0] > 0:                                  # 실제 카메라 값으로 시야각을 구한다
            self.search.hfov = min(2 * math.atan(m.width / (2 * m.k[0])), math.radians(120))

    def map_pose(self):
        """그 로봇의 SLAM 지도에서의 위치. 0.7초보다 오래된 값은 믿지 않는다."""
        try:
            t = self.tf.lookup_transform('map', 'base_link', Time())
        except TransformException:
            return None
        if self.now() - Time.from_msg(t.header.stamp).nanoseconds * 1e-9 > .7:
            return None
        return pose_from_transform(t.transform)

    def pose(self):
        """현장 좌표에서의 위치."""
        p = self.map_pose()
        return self.to_site.pose(p) if p and self.to_site else None

    def check_nav2(self):
        """액션 서버가 보여도 아직 켜지는 중이면 목표를 거절한다. bt_navigator 가 active 가 될 때까지 기다린다."""
        if not self.nav_active and self.nav_state.service_is_ready():
            self.nav_state.call_async(GetState.Request()).add_done_callback(self.on_nav_state)

    def on_nav_state(self, future):
        self.nav_active = future.result().current_state.id == Lifecycle.PRIMARY_STATE_ACTIVE

    def missing(self):
        """아직 준비되지 않은 것의 이름. 모두 준비됐으면 빈 글자."""
        if not self.have_map:
            return '지도를 기다림'
        if self.pose() is None:
            return '위치(TF)를 기다림'
        if not self.nav_active or not self.nav.server_is_ready() or not self.spin_client.server_is_ready():
            return 'Nav2 를 기다림'
        return ''

    # ------------------------------------------------------------ 카메라로 본 곳
    def watch(self):
        p = self.pose()
        if p is None or not self.have_map:
            self.last_look = None
            return
        t, last = self.now(), self.last_look
        self.last_look = (p.yaw, t)
        if last is None or t <= last[1] or abs(wrap(p.yaw - last[0])) / (t - last[1]) > MAX_VIEW_RATE:
            return
        before = self.search.seen.copy()
        self.search.look(p)
        self.own_seen |= self.search.seen & ~before

    # ------------------------------------------------------------ 동작 받기
    def on_task(self, m):
        """새 동작이 오면 하던 이동을 취소하고 바로 바꾼다. 이미 받은 동작이 다시 오면 그대로 둔다."""
        same = lambda t: (t.task_id, t.type, t.room, t.x, t.y, t.yaw)
        if self.task is not None and same(self.task) == same(m):
            return
        if self.aside and m.type == T.COVER:            # 길을 비켜 주는 중이면 다 비킨 뒤에 본다
            self.task, self.state = m, S.RUNNING
            return
        self.aside = False
        self.cancel()
        self.task, self.state, self.goal, self.yield_at = m, S.RUNNING, None, None
        self.retry, self.t_wait, self.guard_at = 0, 0., None
        if m.speed_percent > 0:
            self.pub_speed.publish(SpeedLimit(percentage=True, speed_limit=float(m.speed_percent)))

    def tick(self):
        why = self.missing()
        p = self.pose()
        if not why and self.t_heart is not None and self.now() - self.t_heart > HEARTBEAT:
            why = 'mission_manager 신호 끊김'
        if why:                                         # B13. 준비가 안 됐거나 신호가 끊기면 멈춘다
            if not self.halted:
                self.get_logger().warn(f'[B13][{self.robot}] {why} -> 멈추고 기다림')
            self.cancel()
            self.halted, self.note = True, why
        else:
            if self.halted:
                self.get_logger().info(f'[B13][{self.robot}] 준비됨 -> 동작 가능')
                self.halted = False
            waiting = self.task is not None and self.keep_apart(p)
            if self.task is not None and not waiting and not self.make_way(p) and self.state == S.RUNNING:
                {T.HOLD: self.do_hold, T.GOTO: self.do_goto, T.SWEEP_STEP: self.do_sweep, T.COVER: self.do_cover,
                 T.GUARD: self.do_guard, T.OBSERVE: self.do_observe, T.CROSS: self.do_cross}[self.task.type](p)
            if self.task is not None and (waiting or self.state != S.RUNNING):
                self.look_around(p)
        self.report(p, not why)
        if p is not None:
            self.send_virtual_obstacles(p)

    def keep_apart(self, p):
        """B13. 짝과 15 cm 안으로 붙거나 길이 겹치면 Nav2 이동을 멈추고 기다린다. 기다리는 동안 True."""
        if self.partner_pose is None or self.goal is None or not (self.driving and self.busy or self.yield_at):
            self.yield_at = None
            return False
        gap = p.distance(self.partner_pose)
        why = must_wait(p, self.route, self.partner_pose, self.partner_way(), self.robot < self.partner)
        if not why and self.route is None and self.yield_at is None and gap < min(PASS_GAP, self.sent_gap - .02):
            why = '새 경로를 받기 전에 짝에게 가까워짐'
        if self.yield_at is None:
            if why:
                self.get_logger().info(f'[B13][{self.robot}] {why} -> 멈추고 양보')
                self.cancel()
                self.yield_at, self.yield_seen, self.note = self.now(), self.partner_pose, '짝에게 양보'
            return bool(why)
        if why and self.partner_pose.distance(self.yield_seen) > .15:       # 짝이 움직이는 중이면 계속 기다린다
            self.yield_at, self.yield_seen, self.note = self.now(), self.partner_pose, '짝에게 양보'
        waited = self.now() - self.yield_at
        if why and waited < YIELD_MAX or waited < YIELD_MIN:
            if waited > 1.:
                self.note = BLOCKED
            return True
        self.yield_at = None
        if self.idling:                                 # 기다리며 둘러보던 것을 멈추고 가던 길을 간다
            self.cancel()
        if why:                                         # 짝이 비켜 줄 수 없다. 새 자리를 고르거나 돌아가는 길을 다시 찾는다
            self.on_failed(f'{waited:.0f}초 기다려도 짝이 길을 막고 있음')
            if self.task.type == T.SWEEP_STEP:
                self.goal = None
        return False

    def unchecked_yaw(self, p):
        """이 자리에서 아직 확인 안 된 쪽의 방향. 클리어하는 중이 아니거나 다 확인했으면 None."""
        if self.mission not in CLEARING:
            return None
        at = (self.task.x, self.task.y)
        person = self.task.type in (T.COVER, T.OBSERVE) and any(math.dist(at, t) < .3 for t in self.targets)     # 찾은 사람은 화면에 둔 채로 고른다
        stay = 0. if self.mission == 'STACK' else IDLE_STAY         # 문 앞에서는 미확인 바닥이 조금이라도 보이면 들어갈 방향을 지킨다
        regions = [self.search.region(r, self.site.children(r.name)) for r in sorted(self.site.rooms.values(), key=lambda r: r.name != self.room)]
        for region in regions:                          # 지금 클리어하는 방이 먼저, 그 방에 남은 것이 없으면 다른 방
            yaw = self.search.idle_yaw(region, p, self.partner_pose, at if person else None, stay)
            if yaw is not None:
                return yaw
        return None

    def look_around(self, p):
        """B07. 잠깐이라도 서 있으면 이미 본 곳 말고 아직 확인 안 된 쪽을 본다. 볼 곳이 남아 있으면 True."""
        if self.busy or self.aside or self.now() < self.t_look:
            return self.idling
        self.t_look = self.now() + LOOK_EVERY
        if self.task.type == T.OBSERVE and self.mission == 'VERIFY':
            return False                                # 헷갈리는 물건을 다시 보는 중에는 그 물건만 본다
        yaw = self.unchecked_yaw(p)
        if yaw is not None and abs(wrap(yaw - p.yaw)) > math.radians(12):
            self.get_logger().info(f'[B07][{self.robot}] 서 있는 동안 {self.note} -> 아직 확인 안 된 {math.degrees(yaw):.0f}도 쪽을 봄')
            self.send_spin(wrap(yaw - p.yaw))
            self.idling = True
        return yaw is not None

    def make_way(self, p):
        """B13. 서서 보거나 문밖을 지키던 로봇이 짝의 길을 막고 있으면 가까운 자리로 비켜 준다. 비키는 동안 True."""
        if self.aside:
            if self.busy:
                return True
            self.aside, self.goal, self.state = False, None, S.RUNNING      # 비킨 자리에서 하던 일을 다시 한다
            return False
        if not self.partner_blocked or self.busy or self.task.type not in (T.COVER, T.HOLD, T.GUARD):
            return False
        spot = self.search.step_aside(p, self.partner_pose, self.partner_line())
        if spot is None or spot.distance(p) < .05:
            return False
        self.get_logger().info(f'[B13][{self.robot}] 짝이 지나갈 길을 막고 있음 -> ({spot.x:.1f}, {spot.y:.1f}) 로 비켜 줌')
        self.aside, self.goal, self.note = True, spot, '길을 비켜 줌'
        self.send_nav(spot)
        return True

    def report(self, p, ready):
        m = TacticalStatus(robot=self.robot, state=self.state, ready=ready, note=self.note, task_id=self.task.task_id if self.task else 0)
        m.header.frame_id, m.header.stamp = SITE_FRAME, self.get_clock().now().to_msg()
        if p is not None:
            m.x, m.y, m.yaw = p.x, p.y, p.yaw
            g = self.goal or p
            m.goal_x, m.goal_y, m.goal_yaw = g.x, g.y, g.yaw
            if self.to_site is not None:                 # 관제 지도에 찍을 맵 좌표
                q = self.to_site.inverse().pose(p)
                m.position_valid, m.map_x, m.map_y, m.map_yaw = True, q.x, q.y, q.yaw
        self.pub_status.publish(m)

    def send_virtual_obstacles(self, p):
        """라이다로 안 보이거나 작게 보이는 것을 원 모양 점으로 만들어 Nav2 의 장애물 층에 넣는다."""
        size = CROSS_SIZE if self.task is not None and self.task.type == T.CROSS else PARTNER_SIZE
        circles = list(self.avoid) + ([(self.partner_pose.x, self.partner_pose.y, size)] if self.partner_pose else [])
        a, points = np.linspace(0, 2 * math.pi, 24, endpoint=False), []
        for x, y, size in circles:
            size = min(size, math.hypot(x - p.x, y - p.y) - .30)                    # 내 몸 위에는 찍지 않는다. 스스로 갇히기 때문
            if size > 0:
                points += [(x + k * size * math.cos(v), y + k * size * math.sin(v)) for k in (.5, 1.) for v in a]
        inv = self.to_site.inverse()
        header = Header(frame_id='map', stamp=self.get_clock().now().to_msg())
        self.pub_virtual.publish(create_cloud_xyz32(header, [(*inv.point(x, y), VIRTUAL_Z) for x, y in points]))

    def finish(self, state, note):
        self.state, self.note = state, note
        self.t_look = self.now() + .5              # 다음 동작이 바로 오면 도는 것을 시작하지 않는다

    # ------------------------------------------------------------ 동작 여섯 가지
    def do_hold(self, p):
        self.finish(S.DONE, '멈춤')

    def do_goto(self, p):
        """정해진 자리로 간다. 기둥에 너무 붙은 자리면 가까운 빈 자리로 옮긴다."""
        if self.goal is None:
            self.goal = self.search.free_spot(Pose(self.task.x, self.task.y, self.task.yaw))
        self.follow_goal(p, '이동')

    def do_cross(self, p):
        """교차 진입. 길 찾기를 거치지 않고 곧은 길을 바로 따라간다.

        길 찾기는 앞서 가는 짝을 서 있는 장애물로 보고 돌아가는 길을 내서, 뒤 로봇이 10초 넘게 늦었다.
        짝과의 간격은 keep_apart 가 지킨다. 곧은 길이 막혔거나 한 번 실패하면 평소처럼 Nav2 로 간다.
        """
        if self.goal is None:
            self.goal = self.search.free_spot(Pose(self.task.x, self.task.y, self.task.yaw))
        way = self.search.straight(p, self.goal) if not self.busy and self.retry == 0 and p.distance(self.goal) > .3 else None
        if way:
            self.note = '곧은 길로 교차 진입'
            self.send_path(way, self.goal.yaw)
        else:
            self.follow_goal(p, '교차 진입')

    def do_sweep(self, p):
        """방에서 못 본 곳이 가장 잘 보이는 자리 하나를 골라 가서 본다."""
        if self.goal is None:
            room = self.site.rooms[self.task.room]
            region = self.search.region(room, self.site.children(room.name))
            self.goal = self.search.next_view(region, p, self.partner_spots(), self.targets, self.partner_goal if self.partner_pose else None, self.partner_line())
            if self.goal is None:
                self.finish(S.EMPTY, f'{room.name} 에서 더 볼 곳 없음 (확인 {self.search.coverage(region) * 100:.0f}%)')
                self.get_logger().info(f'[수색][{self.robot}] {self.note}')
                return
            self.get_logger().info(f'[수색][{self.robot}] {room.name} 확인 {self.search.coverage(region) * 100:.0f}% -> ({self.goal.x:.1f}, {self.goal.y:.1f}) 에서 {math.degrees(self.goal.yaw):.0f}도')
        if self.follow_goal(p, '수색'):
            self.search.arrived(p)

    def do_cover(self, p):
        """제자리에서 확인 안 된 쪽을 본다. 다 확인했으면 정해진 쪽(짝의 등 뒤나 테러범)을 비춘다. 12도 넘게 벗어났을 때만 돈다."""
        if self.unchecked_yaw(p) is not None:           # 아직 확인 안 된 곳이 남아 있으면 그쪽이 먼저 (look_around)
            self.finish(S.DONE, '미확인 쪽 주시')
            return
        turn = wrap(math.atan2(self.task.y - p.y, self.task.x - p.x) - p.yaw)
        if not self.busy and abs(turn) > math.radians(12):
            self.send_spin(turn)
        elif not self.busy:
            self.finish(S.DONE, '엄호 방향을 봄')

    def do_guard(self, p):
        """문밖 자리에서 확인 안 된 쪽(문 안쪽)을 지켜본다. 다 확인했으면 문 안쪽과 등 뒤를 번갈아 본다."""
        if self.goal is None:
            self.goal = self.search.free_spot(Pose(self.task.x, self.task.y, self.task.yaw))
        if self.guard_at is None:
            if math.hypot(p.x - self.goal.x, p.y - self.goal.y) < .25 or self.retry >= NAV_RETRY:
                self.cancel()
                self.guard_at, self.guard_back = self.now(), False
            else:
                self.follow_goal(p, '경계 자리로 이동', end=False)
        elif self.look_around(p):
            self.note, self.guard_at = '미확인 쪽 경계', self.now()
        elif not self.busy and self.now() - self.guard_at > GUARD_LOOK:
            self.guard_back, self.guard_at = not self.guard_back, self.now()
            self.note = '뒤쪽 경계' if self.guard_back else '문 안쪽 경계'
            self.send_spin(wrap(self.task.yaw + (math.pi if self.guard_back else 0.) - p.yaw))

    def do_observe(self, p):
        """대상과 1.1 m 넘게 떨어져서, 정해진 방향에 가까운 자리에서 대상을 본다."""
        if self.goal is None:
            self.goal = self.search.observe_view((self.task.x, self.task.y), self.task.yaw, p, self.partner_spots(), self.site.passages(), self.partner_line())
            if self.goal is None:
                self.finish(S.FAILED, '대상을 볼 자리가 없음')
                return
        self.follow_goal(p, '대상 관찰')

    # ------------------------------------------------------------ Nav2
    def follow_goal(self, p, note, end=True):
        """self.goal 까지 Nav2 로 간다. 도착하면 True. 실패하면 NAV_RETRY 번까지 다시 보낸다."""
        self.note = note
        if self.busy:
            if self.now() - self.t_send > MOVE_TIMEOUT:
                self.cancel()
                self.on_failed('시간 초과')
            elif self.nav_goal is None and self.now() - self.t_send > NO_ANSWER:
                self.cancel()
                self.on_failed('Nav2 의 답이 없음')
            return False
        if math.hypot(p.x - self.goal.x, p.y - self.goal.y) < .16:
            turn = wrap(self.goal.yaw - p.yaw)
            if abs(turn) > .2 and self.retry < NAV_RETRY:
                self.send_spin(turn)                    # 자리는 맞는데 방향만 다르면 제자리에서 돈다
                return False
            if end:
                self.finish(S.DONE, note + ' 끝')
            return True
        if self.retry >= NAV_RETRY:
            if end:
                self.finish(S.FAILED, note + ' 실패')
            return False
        if self.now() >= self.t_wait:
            self.send_nav(self.goal)
        return False

    def send_nav(self, site_pose):
        """현장 좌표의 목표를 그 로봇의 SLAM 지도 좌표로 바꿔 Nav2 에 보낸다."""
        q = self.to_site.inverse().pose(site_pose)
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id, goal.pose.header.stamp = 'map', self.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = float(q.x), float(q.y)
        goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(q.yaw / 2), math.cos(q.yaw / 2)
        self.route, self.driving = None, True
        self.sent_gap = p.distance(self.partner_pose) if (p := self.pose()) and self.partner_pose else 9.
        self.send(self.nav, goal)

    def send_path(self, way, yaw):
        """site 좌표의 길을 Nav2 의 controller_server 에 바로 준다. 짝도 볼 수 있게 plan 으로도 내보낸다."""
        inv, path = self.to_site.inverse(), Path()
        path.header.frame_id, path.header.stamp = 'map', self.get_clock().now().to_msg()
        for i, (x, y) in enumerate(way):
            a, b = way[min(i, len(way) - 2)], way[min(i, len(way) - 2) + 1]
            q = inv.pose(Pose(x, y, yaw if i == len(way) - 1 else math.atan2(b[1] - a[1], b[0] - a[0])))
            s = PoseStamped(header=path.header)
            s.pose.position.x, s.pose.position.y = float(q.x), float(q.y)
            s.pose.orientation.z, s.pose.orientation.w = math.sin(q.yaw / 2), math.cos(q.yaw / 2)
            path.poses.append(s)
        self.route, self.driving = way, True
        self.pub_plan.publish(path)
        self.send(self.follow, FollowPath.Goal(path=path, controller_id='FollowPath', goal_checker_id='general_goal_checker'))

    def send_spin(self, turn):
        self.driving = False
        self.send(self.spin_client, Spin.Goal(target_yaw=float(turn), time_allowance=Duration(seconds=15).to_msg()))

    def send(self, client, goal):
        self.token += 1
        self.idling = False
        token, self.busy, self.nav_goal, self.t_send = self.token, True, None, self.now()
        client.send_goal_async(goal).add_done_callback(lambda f: self.on_accept(f, token))

    def on_accept(self, future, token):
        h = future.result()
        if token != self.token:                         # 답이 오기 전에 취소한 목표
            if h.accepted:
                h.cancel_goal_async()
            return
        if not h.accepted:
            self.on_failed('Nav2 가 목표를 거절')
            return
        self.nav_goal = h
        h.get_result_async().add_done_callback(lambda f: self.on_result(f, token))

    def on_result(self, future, token):
        if token != self.token:
            return
        self.busy, self.nav_goal = False, None
        if future.result().status != GoalStatus.STATUS_SUCCEEDED:
            self.on_failed('Nav2 이동 실패')
        self.idling = False

    def on_failed(self, why):
        self.busy, self.nav_goal = False, None
        if self.idling:                                 # 둘러보기가 안 된 것은 하던 일의 실패로 치지 않는다
            self.idling, self.t_look = False, self.now() + 3.
            return
        self.retry += 1
        self.t_wait = self.now() + 1.
        self.get_logger().warn(f'[B13][{self.robot}] {why} -> ' + (f'다시 시도 {self.retry}/{NAV_RETRY - 1}' if self.retry < NAV_RETRY else '실패로 보고'))

    def cancel(self):
        """진행 중인 이동을 취소한다. Nav2 가 취소를 받으면 속도 0 을 보낸다."""
        self.token += 1
        self.busy = self.idling = False
        if self.nav_goal is not None:
            self.nav_goal.cancel_goal_async()
            self.nav_goal = None


def main():
    rclpy.init()
    try:
        rclpy.spin(TacticalSearch())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
