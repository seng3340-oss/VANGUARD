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
      virtual_wipe (PointCloud2, 5 Hz)        지난번에 그린 가상 장애물을 지우는 신호. 짝이 지나간 자국이 남지 않게 한다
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

from ..core.entry import PASS_GAP, offset
from ..core.geometry import Pose, wrap
from ..core.grid import NEW_OBJECT, GridSpec, from_occupancy
from ..core.keep_apart import CROSSING, ease_off, must_wait, remaining
from ..core.mission_logic import STARE
from ..core.partner_range import locate
from ..core.room_search import IDLE_MIN, IDLE_STAY, OUT_FAR, RoomSearch, TURN_BIG
from ..core.site import load_site
from .common import LATCHED, SITE_FRAME, grid_msg, pose_from_transform, transform_from_msg

HEARTBEAT = 0.5             # mission_manager 의 신호(0.2초 간격)가 이만큼 끊기면 멈춘다. 감속까지 1초 안에 서려는 값 (SR-14)
MAX_VIEW_RATE = 1.2         # 이보다 빨리 돌 때 찍힌 화면은 흐려서 '본 것'으로 치지 않는다 rad/s
NAV_RETRY = 3               # Nav2 가 실패하면 다시 보내는 횟수
MOVE_TIMEOUT = 90.0
SEEN_RESET = 3.0            # 사건 직후 이 시간 동안은 늦게 도착한 '순찰 때 본 곳'을 받지 않는다 s
HAND_TURN, HAND_WAIT, HAND_FIRST = math.radians(45), 1.5, 0.4     # 엄호 넘기기: 이보다 크게 돌아야 떠날 때, 짝이 미확인 쪽을 볼 때까지 이 시간까지만 지금 방향을 지킨다 s
PARTNER_SIZE = 0.38         # 라이다에는 짝의 위쪽 기둥만 보일 수 있어 몸통(0.17) + 여유(0.21)로 넣는다. 정지 규칙(15 cm)보다 지도 한 칸(5 cm) 넓어야 Nav2 길이 규칙에 안 걸린다 m
RANGE_USE, FIX_KEEP = 1.6, 2.5      # 짝이 이 안에 있을 때 라이다로 재고 m, 잰 차이를 이만큼 기억한다 s
BACK_WAIT = 2.0             # 후진 명령을 보내고 이만큼 안 움직이면 후진을 쓰지 않는다 s
STUCK = 3.0                 # 가던 중 이만큼 제자리면 물러났다 다시 가거나 다른 자리를 고른다 s
NEAR, NEAR_WAIT = .32, 1.5   # 목표까지 이만큼(m) 남기고 이 시간(초) 동안 더 못 나아가면 다 온 것으로 본다. 벽 옆 자리에서 마지막 몇 cm 를 맞추느라 오래 서지 않게 한다
HUNT = 9.                   # 이동 중 이만큼 15 cm 도 못 가면 방향만 되풀이해 맞추는 것으로 보고 다시 시작한다 s
BACK_OUT = 0.20             # 막혔을 때 물러나는 거리 m
NO_ANSWER = 5.0             # Nav2 가 목표를 받았다는 답이 이만큼 없으면 다시 보낸다 s
SMALL_LEAST = 0.008         # 작은 방을 끝내기 전에는 새로 보일 바닥이 이만큼만 돼도 가서 본다 m2 (10 cm 네모 하나쯤)
LAST_BIT = 0.02             # 방을 끝내기 전, 미확인 바닥이 이보다 넓게 남았으면 짝의 몫까지 넣어 한 번 더 찾는다 m2
PARTNER_TAKES = 0.7         # 남은 바닥의 이 비율이 짝이 볼 화면에 들어가면 짝에게 맡긴다
SCRAPS = 0.15               # 남은 미확인 바닥이 이보다 좁으면 벽 옆 틈으로 본다 m2
FACE_AHEAD, FACE_TURN = 0.30, TURN_BIG     # 떠나기 전에 길의 30 cm 앞 점을 보고, 어느 쪽으로 돌지 골라야 할 만큼 크게(140도) 어긋나면 먼저 돈다
DONE_EARLY = 0.5            # 가려던 자리에서 볼 미확인 바닥이 고를 때의 이 비율보다 적게 남으면 가지 않는다
GUARD_TURN = math.radians(20)       # 문밖 경계 중에는 이보다 작게 고쳐 돌지 않는다. 좌우로 까딱거리지 않게
GUARD_KEEP = 3.             # 문밖 경계: 미확인 쪽을 마지막으로 본 뒤 이만큼 지나야 정해진 방향으로 돌아간다 s
LOOK_EVERY = 0.8            # 서 있는 동안 볼 방향을 다시 고르는 간격 s
CLEARING = ('CORRIDOR', 'STACK', 'CROSS_ENTRY', 'SWEEP', 'VERIFY', 'SMALL_STACK', 'SMALL_ENTRY', 'JOIN')     # 클리어하는 중인 임무 상태
SWEEP_IN = ('CORRIDOR', 'CROSS_ENTRY', 'SWEEP', 'SMALL_ENTRY', 'JOIN')       # 볼 자리에 서면 거기서 보이는 틈까지 한 번에 훑는 단계
SWEEP_BOTH = ('CORRIDOR', 'CROSS_ENTRY', 'SWEEP')     # 두 대가 함께 훑어서, 가까운 쪽끼리 나눠 맡는 단계
SWEEP_MOST = math.radians(60)       # 두 대가 함께 훑을 때는 이만큼까지만 더 돈다. 더 크게 돌아야 하는 쪽은 짝이 보거나 다음 자리에서 보는 편이 빨랐다(복도 26초 -> 20초쯤)
SWEEP_TURNS = 2             # 한 자리에서 이어 훑는 횟수. 그래도 안 보이는 칸은 다른 자리에서 본다
YIELD_MAX = (2.5, 5.0, 8.0)     # 짝이 이만큼 안 움직이면 다른 자리나 다른 길을 찾는다. 거듭 막히면 더 기다린다 s. 길이 비면 기다리지 않고 바로 간다
YIELD_STILL = 2.0           # 짝이 이만큼 안 움직이면 끝까지 양보하기를 그만둔다 s
YIELD_TURN, YIELD_LOOK = math.radians(60), 1.5       # 곧 다시 갈 동안은 이 각도까지만 돌아본다. 이 시간보다 오래 서면 어디든 본다 s
FACE_WAIT = 1.0             # 서로의 몸에 막혀 마주 섰을 때 2호가 비키기까지 s. 1호는 두 배 기다린다
GO_KEEP = 4.0               # 서로 기다리다 내가 먼저 가기로 하면 이 동안은 길이 겹쳐도 간다. 15 cm 규칙은 그대로 지킨다 s
YIELDING = '짝에게 양보'
VIRTUAL_Z = 0.17            # 가상 장애물 점의 높이. 라이다(0.193 m)와 같은 높이 칸 m
MOVING_SIZE = 0.25          # 짝이 움직이는 중이거나 교차 진입 때는 곧 비켜날 자리이므로 작게 넣는다. 크게 넣으면 멀리 돌아가는 길을 찾느라 제자리에서 돈다. 15 cm 는 keep_apart 가 먼저 지킨다 m
AVOID_SIZE = {'transparent_box': .25, 'bomb': .35, 'bag': .35, 'unknown': .30}     # Nav2 가 돌아갈 반지름 m
BLOCKED = '짝이 길을 막음'    # 상태의 note. 서 있던 짝이 이것을 보면 길을 비켜 준다
SPENT = ('감', '돎', '섬', '위치 끊김')       # 한 자리까지 가는 데 쓴 시간을 나눠 적는 이름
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
        self.hand_at = self.hand_yaw = None
        self.partner_pose, self.targets, self.avoid = None, [], []
        self.heard, self.heard_goal, self.fix, self.t_fix, self.t_scan = None, None, (0., 0.), -9., 0.    # 짝이 알려 준 자세, 라이다로 잰 차이
        self.have_map, self.t_heart, self.halted = False, None, False
        self.last_look = None
        self.worth = 0.                                 # 지금 가는 자리에서 새로 보일 바닥 m2. 고를 때 센 값
        self.spent, self.t_spent, self.walked, self.last_at = dict.fromkeys(SPENT, 0.), 0., 0., None       # 이번 동작에서 간 시간, 돈 시간, 선 시간
        self.nav_goal, self.token, self.busy = None, 0, False    # 진행 중인 Nav2 목표
        self.client, self.old = None, None              # 마지막으로 쓴 액션, 새 목표로 이어받을 이동
        self.retry, self.t_send, self.t_wait = 0, 0., 0.
        self.guard_at, self.slicing, self.slices = None, False, 0
        self.swept, self.sweeping = (None, 0), False    # 한 번에 훑기: (자리, 거기서 훑은 횟수), 지금 훑는 중인지
        self.t_gap = 0.                                 # 대상과의 거리를 다음에 볼 시각
        self.turn_from, self.turn_yaw, self.wound, self.faced = None, 0., 0., None      # 한자리에서 이어서 돈 각을 세는 데 쓰는 값, 떠나기 전에 이미 방향을 맞춘 목표
        self.can_back, self.backing = self.declare_parameter('reverse', False).value, None       # 후진을 쓸지, 후진을 시작한 (자리, 시각)
        self.place = None                               # 이동 중 마지막으로 15 cm 넘게 나아간 (자세, 시각)
        self.held, self.near_goal = None, None          # 마지막으로 4 cm 넘게 움직인 (자세, 시각), 가까이 와서 다 온 것으로 본 목표
        self.still, self.backed_out = None, False       # 마지막으로 움직인 (자세, 시각), 이번 자리에서 이미 물러나 봤는지
        self.idling, self.t_look = False, 0.            # 서 있는 동안 미확인 쪽으로 도는 중인지
        self.route, self.partner_plan = None, None     # 두 로봇의 Nav2 경로 (site 좌표)
        self.partner_to_site, self.driving, self.yield_at, self.yield_seen = None, False, None, None
        self.partner_blocked, self.aside, self.sent_gap = False, False, 9.
        self.first = self.robot == next(iter(self.site.start))     # 1호. 비슷할 때 먼저 간다
        self.partner_yields, self.yield_from, self.yield_why, self.go_until, self.speed, self.eased = False, 0., '', -9., 100., 1.
        self.mission, self.room, self.t_reset = 'STANDBY', '', -SEEN_RESET

        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.nav, self.spin_client = ActionClient(self, NavigateToPose, 'navigate_to_pose'), ActionClient(self, Spin, 'spin')
        self.follow, self.pub_plan = ActionClient(self, FollowPath, 'follow_path'), self.create_publisher(Path, 'plan', 10)
        self.nav_active, self.nav_state = False, self.create_client(GetState, 'bt_navigator/get_state')
        self.create_timer(1., self.check_nav2)
        self.create_subscription(TacticalTask, 'tactical_task', self.on_task, LATCHED)
        self.create_subscription(TransformStamped, 'site_transform', self.on_transform, LATCHED)
        self.create_subscription(OccupancyGrid, '/swat/map', self.on_map, LATCHED)
        self.create_subscription(OccupancyGrid, '/swat/seen', self.on_seen, LATCHED)
        self.create_subscription(MissionState, '/swat/mission_state', self.on_mission, 10)
        self.create_subscription(TacticalStatus, f'/{self.partner}/tactical_status', self.on_partner, 10)
        self.create_subscription(Path, 'plan', lambda m: setattr(self, 'route', self.on_plan(m, self.to_site)), 10)
        self.create_subscription(Path, f'/{self.partner}/plan', lambda m: setattr(self, 'partner_plan', self.on_plan(m, self.partner_to_site)), 10)
        self.create_subscription(TransformStamped, f'/{self.partner}/site_transform', lambda m: setattr(self, 'partner_to_site', transform_from_msg(m)), LATCHED)
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, 'oakd/rgb/camera_info', self.on_camera, qos_profile_sensor_data)
        self.pub_status = self.create_publisher(TacticalStatus, 'tactical_status', 10)
        self.pub_seen = self.create_publisher(OccupancyGrid, 'seen', LATCHED)
        self.pub_virtual = self.create_publisher(PointCloud2, 'virtual_obstacles', 1)
        self.pub_wipe = self.create_publisher(PointCloud2, 'virtual_wipe', 1)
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
        """B01. 사건이 나면 그 전에 본 곳도 다시 봐야 한다. 그 뒤에 물건이나 사람이 들어왔을 수 있다."""
        self.search.seen[:], self.own_seen[:], self.search.tries[:] = False, False, 0
        self.search.visited.clear()
        self.t_reset = self.now()
        self.get_logger().info(f'[B01][{self.robot}] 사건 발생 -> 전에 본 곳을 지우고 처음부터 다시 확인')

    def on_partner(self, m):
        if m.ready:
            self.heard, self.heard_goal = Pose(m.x, m.y, m.yaw), Pose(m.goal_x, m.goal_y, m.goal_yaw)
        elif self.heard is not None:                    # 짝이 위치를 잠깐 못 읽으면 짝은 그 자리에 선다. 마지막 위치에 있는 것으로 보고 계속 피한다
            self.heard_goal = self.heard
        self.partner_blocked, self.partner_yields = m.note == BLOCKED, m.note in (YIELDING, BLOCKED)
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

    # ------------------------------------------------------------ 어디에 시간을 썼는지
    def count_time(self, p):
        """0.1초마다: 지금 가는 중인지, 제자리에서 도는 중인지, 서 있는지 센다. 실물에서 느린 이유를 로그로 알기 위한 것."""
        t, last = self.now(), self.last_at
        self.last_at = (p, t)
        if last is None or not 0 < t - last[1] < 2.:
            return
        dt, name = t - last[1], SPENT[3]
        if p is not None and last[0] is not None:
            step = p.distance(last[0])
            name = SPENT[0] if step > .04 * dt else SPENT[1] if abs(wrap(p.yaw - last[0].yaw)) > .15 * dt else SPENT[2]
            self.walked += step if name == SPENT[0] else 0.
        self.spent[name] += dt

    def tell_time(self):
        """한 자리를 마칠 때 걸린 시간을 나눠 적고 다시 센다."""
        total = self.now() - self.t_spent
        if self.t_spent and total > 3. and self.state == S.DONE and self.task.type in (T.SWEEP_STEP, T.OBSERVE, T.GOTO, T.CROSS):
            self.get_logger().info(f'[시간][{self.robot}] {self.note}: {total:.0f}초에 {self.walked:.1f} m (' + ', '.join(f'{k} {v:.0f}' for k, v in self.spent.items() if v >= .5) + ')')
        self.spent, self.t_spent, self.walked = dict.fromkeys(SPENT, 0.), self.now(), 0.

    # ------------------------------------------------------------ 카메라로 본 곳
    def watch(self):
        p = self.pose()
        self.count_time(p)
        if p and (self.turn_from is None or math.hypot(p.x - self.turn_from.x, p.y - self.turn_from.y) > .3):          # 이 자리에서 이어서 돈 각
            self.turn_from, self.wound = p, 0.
        elif p:
            self.wound += wrap(p.yaw - self.turn_yaw)
        self.turn_yaw = p.yaw if p else self.turn_yaw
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
        if m.type == T.COVER and self.task is not None and self.task.type == T.COVER and self.busy and self.idling and m.room != STARE:
            self.task, self.state = m, S.RUNNING        # 미확인 쪽으로 도는 중에 엄호할 짝의 위치만 바뀌면 끊지 않고 마저 돈다(실물에서 5초 동안 다섯 번 시작했다 끊음)
            return
        self.aside = False
        if self.busy and self.client is self.nav and self.nav_goal is not None:         # 이동에서 이동으로 이어지면 멈추지 않고 목표만 바꾼다
            self.old, self.nav_goal = self.nav_goal, None
        self.cancel()
        self.task, self.state, self.goal, self.yield_at, self.hand_at = m, S.RUNNING, None, None, None
        self.retry, self.t_wait, self.guard_at, self.slicing, self.slices = 0, 0., None, False, 0
        self.spent, self.t_spent, self.walked, self.backed_out = dict.fromkeys(SPENT, 0.), self.now(), 0., False
        if m.speed_percent > 0:
            self.speed, self.eased = float(m.speed_percent), 1.
            self.pub_speed.publish(SpeedLimit(percentage=True, speed_limit=self.speed))
        self.tick()                                     # 다음 주기(0.2초)를 기다리지 않고 바로 시작한다
        self.drop_old()

    def tick(self):
        why = self.missing()
        p = self.pose()
        self.check_back(p)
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
            if self.task is not None and (waiting or self.state != S.RUNNING) and not self.keep_view_gap(p):
                self.look_around(p)
        self.report(p, not why)
        if p is not None:
            self.send_virtual_obstacles(p)

    def keep_apart(self, p):
        """B13. 짝과 15 cm 안으로 붙거나 길이 겹치면 Nav2 이동을 멈추고 기다린다. 기다리는 동안 True."""
        if self.partner_pose is None or self.goal is None or not (self.driving and self.busy or self.yield_at):
            self.yield_at = None
            return False
        gap, now = p.distance(self.partner_pose), self.now()
        held = self.yield_at is not None and now - self.yield_at < YIELD_STILL
        first = self.first and (not held or self.partner_yields)        # 비슷하면 1호가 먼저. 이미 양보했으면 끝까지 양보한다
        if self.yield_at is not None and self.partner_blocked and self.yield_why == CROSSING:
            self.go_until = now + GO_KEEP                # 짝은 내 몸에 막혀 못 가고 나는 짝을 기다린다. 막히지 않은 내가 비켜 간다
        way = self.partner_way() if now >= self.go_until else None
        why = must_wait(p, self.route, self.partner_pose, way, first)
        if not why and self.route is None and self.yield_at is None and gap < min(PASS_GAP, self.sent_gap - .02):
            why = '새 경로를 받기 전에 짝에게 가까워짐'
        if self.yield_at is None:
            if why:
                self.get_logger().info(f'[B13][{self.robot}] {why} -> 멈추고 양보')
                self.cancel()
                self.yield_at = self.yield_from = now
                self.yield_seen, self.note, self.yield_why = self.partner_pose, YIELDING, why
            else:
                self.set_ease(ease_off(p, self.route, self.partner_pose, way, first))
            return bool(why)
        if why:
            self.yield_why = why
            if self.partner_pose.distance(self.yield_seen) > .15:       # 짝이 움직이는 중이면 계속 기다린다
                self.yield_at, self.yield_seen, self.note = now, self.partner_pose, YIELDING
            waited = now - self.yield_at
            if why != CROSSING and self.partner_blocked and now - self.yield_from > FACE_WAIT * (2 if self.first else 1) and self.step_aside(p):
                self.yield_at = None                    # 서로의 몸에 막혀 마주 섰다. 2호가 비키고, 2호가 비킬 자리가 없으면 1호가 비킨다
                return True
            if waited < YIELD_MAX[min(self.retry, len(YIELD_MAX) - 1)]:
                if why != CROSSING and waited > .6:
                    self.note = BLOCKED
                return True
        self.yield_at = None
        if self.idling:                                 # 기다리며 둘러보던 것을 멈추고 가던 길을 간다
            self.cancel()
        if why:                                         # 짝이 비켜 줄 수 없다. 새 자리를 고르거나 돌아가는 길을 다시 찾는다
            self.on_failed(f'{waited:.0f}초 기다려도 짝이 길을 막고 있음')
            self.t_wait = now
            if self.task.type == T.SWEEP_STEP:
                self.goal = None
        return False

    def set_ease(self, k):
        """B13. 짝이 먼저 지나갈 곳이 앞에 있으면 멈추지 않도록 미리 늦춘다. 10% 넘게 달라질 때만 Nav2 에 알린다."""
        if abs(k - self.eased) > .1 or (k == 1. and self.eased < 1.):
            self.eased = k
            self.pub_speed.publish(SpeedLimit(percentage=True, speed_limit=max(25., self.speed * k)))

    def unchecked_yaw(self, p):
        """이 자리에서 아직 확인 안 된 쪽의 방향. 클리어하는 중이 아니거나 다 확인했으면 None."""
        if self.mission not in CLEARING or self.task.type == T.COVER and self.task.room == STARE:
            return None
        at = (self.task.x, self.task.y)
        person = self.task.type in (T.COVER, T.OBSERVE) and any(math.dist(at, t) < .3 for t in self.targets)     # 찾은 사람은 화면에 둔 채로 고른다
        stay = 0. if self.mission == 'STACK' else IDLE_STAY         # 문 앞에서는 미확인 바닥이 조금이라도 보이면 들어갈 방향을 지킨다
        if self.task.type == T.GUARD and self.guard_at is not None and self.room in self.site.areas():                 # 문밖 경계: 문을 화면에 둔 채로 문 안쪽 미확인 바닥을 고른다
            room = self.site.areas()[self.room]
            region = self.search.region(room, self.site.children(room.name))
            yaw = self.search.idle_yaw(region, p, self.partner_pose, (room.door.x, room.door.y) if room.depth(p.x, p.y) < 0 else None)      # 뒤따라 들어온 뒤에는 문을 볼 필요가 없다
            if yaw is not None:
                return yaw
        regions = [(r.name, self.search.region(r, self.site.children(r.name))) for r in self.site.areas().values()]
        size = {name: self.search.remaining(region).sum() * self.search.spec.res ** 2 for name, region in regions}
        scraps = max(SCRAPS, .1 * max(size.values()))
        order = sorted(regions, key=lambda r: (r[0] != self.room or size[r[0]] < scraps, -size[r[0]]))      # 지금 클리어하는 방이 먼저. 틈만 남았으면 많이 남은 다른 방
        for share in (False, True):                     # 짝이 이미 다 보고 있는 방은 짝에게 맡기고 다른 미확인 쪽을 맡는다. 다른 곳이 없을 때만 함께 본다
            for _, region in order:
                yaw = self.search.idle_yaw(region, p, self.partner_pose, at if person else None, stay, share)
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
        if yaw is not None and self.yield_at is not None and self.now() - self.yield_from < YIELD_LOOK and abs(wrap(yaw - p.yaw)) > YIELD_TURN:
            return False                                # 곧 다시 간다. 크게 돌았다가 되돌아오면 그만큼 더 서 있게 된다
        if yaw is not None and abs(wrap(yaw - p.yaw)) > (GUARD_TURN if self.task.type == T.GUARD else math.radians(12)):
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
        return self.step_aside(p)

    def step_aside(self, p):
        """B13. 짝이 가려는 길 밖의 가까운 자리로 비킨다. 그런 자리가 없으면 False."""
        spot = self.search.step_aside(p, self.partner_pose, self.partner_line())
        if spot is None or spot.distance(p) < .05:
            return False
        self.get_logger().info(f'[B13][{self.robot}] 짝이 지나갈 길을 막고 있음 -> ({spot.x:.1f}, {spot.y:.1f}) 로 비켜 줌')
        self.aside, self.goal, self.note = True, spot, '길을 비켜 줌'
        if not self.go_back(p):
            self.send_nav(spot)
        return True

    def report(self, p, ready):
        m = TacticalStatus(robot=self.robot, state=self.state, ready=ready, note=self.note, task_id=self.task.task_id if self.task else 0)
        m.header.frame_id, m.header.stamp = SITE_FRAME, self.get_clock().now().to_msg()
        if p is not None:
            m.x, m.y, m.yaw = p.x, p.y, p.yaw
            g = self.goal or p
            m.goal_x, m.goal_y, m.goal_yaw = g.x, g.y, g.yaw
        self.pub_status.publish(m)

    def send_virtual_obstacles(self, p):
        """라이다로 안 보이거나 작게 보이는 것을 원 모양 점으로 만들어 Nav2 의 장애물 층에 넣는다."""
        moving = self.partner_pose and self.partner_goal and self.partner_pose.distance(self.partner_goal) > .16
        size = MOVING_SIZE if moving or self.task is not None and self.task.type == T.CROSS else PARTNER_SIZE
        circles = list(self.avoid) + ([(self.partner_pose.x, self.partner_pose.y, size)] if self.partner_pose else [])
        a, points = np.linspace(0, 2 * math.pi, 24, endpoint=False), []
        for x, y, size in circles:
            size = min(size, math.hypot(x - p.x, y - p.y) - .30)                    # 내 몸 위에는 찍지 않는다. 스스로 갇히기 때문
            if size > 0:
                points += [(x + k * size * math.cos(v), y + k * size * math.sin(v)) for k in (.5, 1.) for v in a]
        inv = self.to_site.inverse()
        header = Header(frame_id='map', stamp=self.get_clock().now().to_msg())
        a = np.linspace(0, 2 * math.pi, 900, endpoint=False)                        # 내 둘레의 큰 원까지 광선을 쏘아 지난번에 그린 것을 모두 지운다
        self.pub_wipe.publish(create_cloud_xyz32(Header(frame_id='base_link', stamp=header.stamp), np.c_[5.9 * np.cos(a), 5.9 * np.sin(a), np.full(900, VIRTUAL_Z)]))
        self.pub_virtual.publish(create_cloud_xyz32(header, [(*inv.point(x, y), VIRTUAL_Z) for x, y in points]))

    def finish(self, state, note):
        self.state, self.note = state, note
        self.tell_time()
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
        first = (self.task.x, self.task.y) if (self.task.x, self.task.y) != (0., 0.) else None       # 관제가 알려 준 마지막 목격 위치
        if self.goal is not None and any(math.dist(t, (self.goal.x, self.goal.y)) < self.site.tuning.keep_out for t in self.targets):
            self.get_logger().info(f'[B07][{self.robot}] 가려던 자리 가까이에서 대상을 찾음 -> 거리를 두고 다른 자리에서 봄')
            self.change_goal()
        room = self.site.areas()[self.task.room]
        region = self.search.region(room, self.site.children(room.name))
        if self.goal is not None and self.busy and not self.sweeping and self.new_floor(region) < DONE_EARLY * self.worth:
            self.get_logger().info(f'[B07][{self.robot}] 거기서 볼 곳을 오는 길에 이미 다 봄 -> 멈추지 않고 다음 자리로')
            self.change_goal()
        if self.goal is None:
            mine = self.mission in SWEEP_BOTH and self.partner_busy()
            self.goal = self.search.next_view(region, p, self.partner_spots(), self.targets, self.partner_goal if self.partner_pose else None, self.partner_line(), first, self.can_back, turn_around=room.kind == 'small', own_side=mine)
            left = self.search.remaining(region).sum() * self.search.spec.res ** 2
            if self.goal is None and left > LAST_BIT and not self.partner_takes(region):     # 짝이 볼 곳과 짝의 길을 빼고 나니 없는 것일 수 있다. 끝내기 전에 그 둘을 빼지 않고 한 번 더 찾는다
                least = SMALL_LEAST if room.kind == 'small' and left < 2 * SCRAPS else None      # 위험한 물건을 숨기기 쉬운 작은 방은 좁은 구석까지 마저 본다
                self.goal = self.search.next_view(region, p, self.partner_spots(), self.targets, first=first, back=self.can_back, least=least, own_side=mine)
                if self.goal is None and least:         # 새 물체로 보인 자국이 길목을 막은 것일 수 있다. 진짜로 막혔으면 Nav2 가 못 간다고 알려 준다
                    self.goal = self.search.next_view(region, p, self.partner_spots(), self.targets, first=first, back=self.can_back, least=least, squeeze=True, own_side=mine)
                self.get_logger().info(f'[B07][{self.robot}] 확인 안 된 바닥이 {left:.2f} m2 남음 -> ' + ('짝의 몫까지 넣어 볼 자리를 찾음' if self.goal else '지금은 갈 수 있는 자리가 없음'))
            if self.goal is None:
                self.finish(S.EMPTY, f'{room.name} 에서 더 볼 곳 없음 (확인 {self.search.coverage(region) * 100:.0f}%)')
                self.get_logger().info(f'[수색][{self.robot}] {self.note}')
                return
            name = '각 쪼개기' if self.slice_first(p, region, room.kind == 'big') else '수색'
            self.worth = min(self.new_floor(region), self.site.tuning.min_gain)
            self.get_logger().info(f'[{name}][{self.robot}] {room.name} 확인 {self.search.coverage(region) * 100:.0f}% -> ({self.goal.x:.1f}, {self.goal.y:.1f}) 에서 {math.degrees(self.goal.yaw):.0f}도')
        if self.follow_goal(p, '수색'):
            if self.swept[0] == (self.goal.x, self.goal.y):                         # 훑고 나면 처음 본 방향이 지금 방향과 다르다. 그쪽도 본 것으로 적어 두어야 같은 자리를 다시 고르지 않는다
                self.search.arrived(Pose(p.x, p.y, self.goal.yaw), not self.slicing)
            self.search.arrived(p, not self.slicing)

    def partner_busy(self):
        """짝이 아직 볼 자리로 가거나 도는 중이면 True."""
        a, b = self.partner_pose, self.partner_goal
        return a is not None and b is not None and (a.distance(b) > .2 or abs(wrap(a.yaw - b.yaw)) > .25)

    def partner_takes(self, region):
        """남은 미확인 바닥이 대부분 짝이 지금 가서 볼 화면 안에 있으면 True. 같은 틈을 보려고 둘이 함께 크게 돌지 않는다. 짝이 보고 나면 임무 쪽이 다시 찾게 한다."""
        a, b = self.partner_pose, self.partner_goal
        if not self.partner_busy():
            return False
        left = self.search.remaining(region)
        return (left & self.search.floor_view(b)).sum() > PARTNER_TAKES * left.sum()

    def change_goal(self):
        """가던 자리를 버린다. 이동은 새 목표가 이어받으므로 멈추지 않는다."""
        if self.busy and self.client is self.nav and self.nav_goal is not None:
            self.old, self.nav_goal = self.nav_goal, None
        self.cancel()
        self.goal, self.slicing, self.sweeping = None, False, False

    def new_floor(self, region):
        """가려는 자리에서 새로 보일 미확인 바닥의 넓이 m2."""
        return float((self.search.floor_view(self.goal) & self.search.remaining(region)).sum()) * self.search.spec.res ** 2

    def slice_first(self, p, region, strict=False):
        """B07. 각 쪼개기: 가는 길에 미확인 사각이 옆으로 열리면 그쪽을 먼저 보는 자리로 목표를 바꾼다. 바꿨으면 True."""
        there = self.partner_pose and self.partner_goal and self.partner_pose.distance(self.partner_goal) < .3       # 짝이 이미 서서 보고 있는 곳만 뺀다
        corner = self.search.slice_view(region, p, self.goal, self.partner_spots(), self.partner_pose if there else None, self.targets, strict)
        self.slicing = corner is not None
        self.goal = corner or self.goal
        return self.slicing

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
        """문밖 자리에서 확인 안 된 쪽(문 안쪽)을 지켜본다. 다 확인했으면 문 안쪽을 본다."""
        if self.goal is None:
            self.goal = self.search.free_spot(Pose(self.task.x, self.task.y, self.task.yaw))
        if self.guard_at is None:
            if math.hypot(p.x - self.goal.x, p.y - self.goal.y) < .16 or self.retry >= NAV_RETRY:
                self.cancel()
                self.guard_at = self.now()
            elif not self.busy and self.retry == 0 and (way := self.through_door(p)):
                self.note = '경계 자리로 이동'
                self.send_path(way, self.goal.yaw)
            else:
                self.follow_goal(p, '경계 자리로 이동', end=False)
        elif self.look_around(p):
            self.note, self.guard_at = '미확인 쪽 경계', self.now()
        elif not self.busy and self.now() - self.guard_at > GUARD_KEEP and abs(turn := wrap(self.task.yaw - p.yaw)) > GUARD_TURN:      # 다 확인했어도 문 안쪽을 계속 본다. 이미 확인한 등 뒤는 돌아보지 않는다
            self.note = '문 안쪽 경계'
            self.send_spin(turn)

    def through_door(self, p):
        """문밖에서 문 앞을 거쳐 방 안의 자리까지 곧은 길 두 개. 길 찾기에 맡기면 칸막이 끝을 넓게 도느라 몇 초 동안 방을 등진다. 막혔으면 None."""
        room = self.site.areas().get(self.room)
        if room and room.depth(p.x, p.y) >= 0:
            return self.search.straight(p, self.goal)   # 이미 들어와 있으면 안쪽 자리까지 곧게
        if room is None or room.depth(self.goal.x, self.goal.y) <= 0:
            return None
        mid = Pose(*offset(room.door, -.25, 0.), room.door.yaw)
        a, b = self.search.straight(p, mid), self.search.straight(mid, self.goal)
        return a + b[1:] if a and b else None

    def do_observe(self, p):
        """대상과 1.1 m 넘게 떨어져서, 정해진 방향에 가까운 자리에서 대상을 본다."""
        if self.goal is None:
            self.goal = self.search.observe_view((self.task.x, self.task.y), self.task.yaw, p, self.partner_spots(), self.site.passages(), self.partner_line())
            if self.goal is None:
                self.finish(S.FAILED, '대상을 볼 자리가 없음')
                return
            room = self.site.areas().get(self.room)
            if room and self.mission != 'VERIFY' and self.slices < 2 and self.slice_first(p, self.search.region(room, self.site.children(room.name))):
                self.slices += 1
                self.get_logger().info(f'[각 쪼개기][{self.robot}] 대상 쪽으로 가기 전에 ({self.goal.x:.1f}, {self.goal.y:.1f}) 에서 {math.degrees(self.goal.yaw):.0f}도')
        if not self.slicing:
            self.follow_goal(p, '대상 관찰')
        elif self.follow_goal(p, '가는 길의 사각 확인', end=False) or self.retry >= NAV_RETRY:       # 봤거나 못 가면 대상 쪽으로 이어서 간다
            self.search.arrived(p, False)
            self.slicing, self.goal, self.retry = False, None, 0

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
            elif self.driving and self.close_enough(p):
                self.cancel()
                self.near_goal = (self.goal.x, self.goal.y)
                self.get_logger().info(f'[B13][{self.robot}] 자리 바로 앞에서 더 못 나아감 -> 여기를 그 자리로 보고 방향만 맞춤')
            elif self.driving and self.stuck(p):
                self.get_free(p)
            return False
        if math.hypot(p.x - self.goal.x, p.y - self.goal.y) < (NEAR if self.near_goal == (self.goal.x, self.goal.y) else .16):
            turn = wrap(self.goal.yaw - p.yaw)
            if abs(turn) > .2 and self.retry < NAV_RETRY and self.swept[0] != (self.goal.x, self.goal.y) and not self.no_need(p):
                self.send_spin(turn)                    # 자리는 맞는데 방향만 다르면 제자리에서 돈다
                return False
            if self.sweep_here(p):
                return False
            if end:
                self.finish(S.DONE, note + ' 끝')
            return True
        if self.retry >= NAV_RETRY:
            if end:
                self.finish(S.FAILED, note + ' 실패')
            return False
        if self.now() >= self.t_wait and not (self.retry == 0 and self.go_back(p)) and not self.hand_over(p) and not self.face_way(p):
            self.send_nav(self.goal)
        return False

    def sweep_here(self, p):
        """B07. 한 번에 훑기: 볼 자리에 섰으면 떠나기 전에, 거기서 보이는 미확인 바닥을 작은 틈까지 이어 돌아 다 본다. 돌기 시작했으면 True."""
        self.sweeping = False
        room = self.site.areas().get(self.room)
        if room is None or self.mission not in SWEEP_IN or self.task.type == T.OBSERVE and not self.slicing:
            return False
        key = (self.goal.x, self.goal.y)
        count = self.swept[1] if self.swept[0] == key else 0
        there = self.partner_pose and self.partner_goal and self.partner_pose.distance(self.partner_goal) < .3
        share = self.partner_goal if self.partner_pose and self.mission in SWEEP_BOTH else None
        region = self.search.region(room, self.site.children(room.name))
        turn = self.search.sweep_turn(region, p, self.partner_pose if there else None, share, SWEEP_MOST if share else 2 * math.pi) if count < SWEEP_TURNS else None
        if turn is None:
            return False
        self.get_logger().info(f'[B07][{self.robot}] 이 자리에서 보이는 틈이 남음 -> {math.degrees(turn):.0f}도 이어 돌아 한 번에 확인')
        self.swept, self.sweeping = (key, count + 1), True
        self.send_spin(turn, free=False)
        return True

    def face_way(self, p):
        """B07. 갈 길이 거의 등 뒤면, 떠나기 전에 미확인 쪽을 훑는 방향으로 먼저 돈다. 돌기 시작했으면 True. 목표 하나에 한 번만 한다.

        길을 따라가는 제어기는 언제나 가까운 쪽으로만 돈다.
        """
        key = (self.goal.x, self.goal.y, self.retry)
        way = self.search.way(p, self.goal, self.partner_pose) if self.faced != key else []
        self.faced = key
        ahead = next((q for q in way if math.hypot(q[0] - p.x, q[1] - p.y) > FACE_AHEAD), (self.goal.x, self.goal.y))
        turn = wrap(math.atan2(ahead[1] - p.y, ahead[0] - p.x) - p.yaw)
        if not way or abs(turn) < FACE_TURN:
            return False
        self.send_spin(turn)
        return True

    def close_enough(self, p):
        """B13. 대기 자리나 경계 자리 바로 앞에서 NEAR_WAIT 초 동안 더 못 나아갔는지. 볼 자리는 몇십 cm 차이로 틈이 안 보일 수 있어 끝까지 간다."""
        if self.task.type not in (T.GOTO, T.GUARD) or self.mission == 'PATROL':
            return False
        if self.held is None or p.distance(self.held[0]) > .04 or abs(wrap(p.yaw - self.held[0].yaw)) > .5:       # 가기 전에 방향을 맞추는 중이면 세지 않는다
            self.held = (p, self.now())
        return math.hypot(p.x - self.goal.x, p.y - self.goal.y) < NEAR and self.now() - self.held[1] > NEAR_WAIT

    def stuck(self, p):
        """가던 중 STUCK 초 동안 움직이지도 돌지도 않았거나, HUNT 초 동안 제자리에서 좌우로만 돌았는지."""
        if self.place is None or p.distance(self.place[0]) > .15:
            self.place = (p, self.now())
        if self.still is None or p.distance(self.still[0]) > .05 or abs(wrap(p.yaw - self.still[0].yaw)) > .15:
            self.still = (p, self.now())
        return self.now() - self.still[1] > STUCK or self.now() - self.place[1] > HUNT

    def get_free(self, p):
        """B13. 모서리나 물건에 너무 붙어 Nav2 가 서 버리면, 처음에는 보던 쪽을 보며 조금 물러났다 다시 가고, 또 막히면 다른 자리를 고른다."""
        back = Pose(p.x - BACK_OUT * math.cos(p.yaw), p.y - BACK_OUT * math.sin(p.yaw), p.yaw)
        partner = [(self.partner_pose.x, self.partner_pose.y)] if self.partner_pose else []
        way = self.search.back_way(p, back, self.targets + partner) if self.can_back and not self.backed_out else None
        self.cancel()
        if way:
            self.get_logger().info(f'[B13][{self.robot}] {STUCK:.0f}초 동안 못 나아감 -> {BACK_OUT * 100:.0f} cm 물러났다 다시 감')
            self.backed_out = True
            self.send_path(way, p.yaw, 'Back')
            self.backing = (p, self.now())
            return
        way = self.search.way_out(p, self.goal, self.targets + partner) if not self.backed_out else None
        if way:                                         # 모서리에 바짝 붙으면 Nav2 는 어느 쪽으로도 못 가고 선다. 같은 명령을 다시 보내도 소용이 없어, 벽에서 멀어지는 쪽으로 직접 뺀다
            self.get_logger().info(f'[B13][{self.robot}] {STUCK:.0f}초 동안 못 나아감 -> 벽에서 떨어지는 쪽으로 {OUT_FAR * 100:.0f} cm 나갔다 다시 감')
            self.backed_out = True
            self.send_path(way, 0., 'Out')
            return
        self.on_failed(f'{STUCK:.0f}초 동안 못 나아감')
        self.t_wait = self.now()
        if self.task.type == T.SWEEP_STEP and self.retry >= 2:
            self.goal, self.slicing, self.backed_out = None, False, False

    def keep_view_gap(self, p):
        """B08. 서서 보고 있는 대상이 카메라가 알아보기에 너무 가까우면, 대상을 본 채로 천천히 물러난다. 물러나기 시작했으면 True."""
        if not self.can_back or self.busy or self.mission not in CLEARING or self.task.type not in (T.COVER, T.OBSERVE) or self.now() < self.t_gap:
            return False
        self.t_gap = self.now() + 1.
        gap, partner = self.site.tuning.view_gap, [(self.partner_pose.x, self.partner_pose.y)] if self.partner_pose else []
        spots = self.targets + ([(self.task.x, self.task.y)] if self.task.room == STARE else [])
        near = min(spots, key=lambda t: math.hypot(t[0] - p.x, t[1] - p.y), default=None)
        way = near and self.search.back_off(p, near, gap, self.targets + partner)
        if not way:
            return False
        self.get_logger().info(f'[B08][{self.robot}] 대상까지 {math.hypot(near[0] - p.x, near[1] - p.y):.2f} m, 알아보기에 너무 가까움 -> 보면서 {math.dist(way[0], way[-1]):.2f} m 물러남')
        self.send_path(way, p.yaw, 'Back')
        self.backing = (p, self.now())
        return True

    def go_back(self, p):
        """B07. 가까운 뒤쪽 자리면 돌지 않고, 보던 쪽을 계속 보면서 물러난다. 물러나기 시작했으면 True."""
        partner = [(q.x, q.y) for q in (self.partner_pose, self.partner_goal) if q]
        way = self.search.back_way(p, self.goal, self.targets + partner) if self.can_back else None
        if way is None:
            return False
        (x0, y0), (x1, y1) = way[0], way[-1]
        self.get_logger().info(f'[후진][{self.robot}] {math.dist(way[0], way[-1]):.1f} m 뒤 -> 돌지 않고 보던 쪽을 보며 물러남')
        self.send_path(way, wrap(math.atan2(y1 - y0, x1 - x0) + math.pi), 'Back')
        self.backing = (p, self.now())
        return True

    def check_back(self, p):
        """후진 명령을 보냈는데 로봇이 안 움직이면(Create 3 의 안전 설정이 막는 경우) 후진을 끄고 원래 방식으로 간다."""
        if self.backing is None or p is None:
            return
        start, t = self.backing
        if not self.busy or not self.driving or p.distance(start) > .06:
            self.backing = None
        elif self.now() - t > BACK_WAIT:
            self.get_logger().warn(f'[후진][{self.robot}] {BACK_WAIT:.0f}초 동안 뒤로 안 움직임 -> 후진을 끄고 돌아서 감. /{self.robot}/_do_not_use/motion_control 의 safety_override 가 backup_only 인지 확인할 것')
            self.can_back, self.backing = False, None
            self.cancel()
            if self.aside:
                self.send_nav(self.goal)

    def unchecked(self):
        """클리어할 방 전체에서 아직 확인 안 된 바닥."""
        return np.logical_or.reduce([self.search.remaining(self.search.region(r, self.site.children(r.name))) for r in self.site.areas().values()])

    def no_need(self, p):
        """방 안에서 도착한 뒤 돌아볼 쪽을 오는 길에 이미 다 봤으면 True. 확인한 벽을 보려고 돌지 않는다."""
        if self.mission not in ('CROSS_ENTRY', 'SMALL_ENTRY') or self.task.type not in (T.GOTO, T.CROSS):
            return False
        room = self.site.areas().get(self.room)
        if self.mission == 'SMALL_ENTRY' and room and room.depth(p.x, p.y) < 0:
            return False                                # 문턱에서는 멀리서 봤던 구석도 가까이에서 다시 확인하고 들어간다. 그 뒤로 누가 옮겨 왔을 수 있다
        return not self.covers(Pose(p.x, p.y, self.goal.yaw))

    def covers(self, pose):
        """이 자세의 화면에 아직 확인 안 된 바닥이 있는지."""
        return (self.search.visible(pose, self.search.hfov) & self.unchecked()).sum() * self.search.spec.res ** 2 > IDLE_MIN

    def hand_over(self, p):
        """B07. 엄호 넘기기: 내가 미확인 쪽을 보고 있다가 크게 돌아 떠날 때, 짝이 그쪽을 보기 시작할 때까지 잠깐 지킨다. 지키는 동안 True.

        둘이 한꺼번에 돌아서 아무도 안 보는 순간을 줄인다. 함께 떠날 때는 1호가 먼저 돌고 2호가 그동안 본다.
        """
        if self.hand_at is None:
            self.hand_at, self.hand_yaw = self.now(), None
        if self.partner_pose is None or self.retry or self.mission not in CLEARING or self.mission == 'VERIFY' or self.now() - self.hand_at > HAND_WAIT:
            return False
        if abs(wrap(math.atan2(self.goal.y - p.y, self.goal.x - p.x) - p.yaw)) < HAND_TURN or not self.covers(p):
            return False
        still = self.hand_yaw is not None and abs(wrap(self.partner_pose.yaw - self.hand_yaw)) < .1
        self.hand_yaw = self.partner_pose.yaw
        if (still or self.first) and self.covers(self.partner_pose) and self.now() - self.hand_at >= (0. if self.first else HAND_FIRST):
            return False
        self.note = '짝이 볼 때까지 미확인 쪽 엄호'
        return True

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

    def send_path(self, way, yaw, controller='FollowPath'):
        """site 좌표의 길을 Nav2 의 controller_server 에 바로 준다. 짝도 볼 수 있게 plan 으로도 내보낸다."""
        inv, path = self.to_site.inverse(), Path()
        path.header.frame_id, path.header.stamp = 'map', self.get_clock().now().to_msg()
        for i, (x, y) in enumerate(way):
            a, b = way[min(i, len(way) - 2)], way[min(i, len(way) - 2) + 1]
            q = inv.pose(Pose(x, y, yaw if i == len(way) - 1 or controller == 'Back' else math.atan2(b[1] - a[1], b[0] - a[0])))
            s = PoseStamped(header=path.header)
            s.pose.position.x, s.pose.position.y = float(q.x), float(q.y)
            s.pose.orientation.z, s.pose.orientation.w = math.sin(q.yaw / 2), math.cos(q.yaw / 2)
            path.poses.append(s)
        self.route, self.driving = way, True
        self.pub_plan.publish(path)
        self.send(self.follow, FollowPath.Goal(path=path, controller_id=controller, goal_checker_id='general_goal_checker'))

    def send_spin(self, turn, free=True):
        """제자리 회전. 크게 돌 때는 미확인 쪽을 훑는 방향으로, 한자리에서 360도를 이어 돌지 않게 돈다."""
        p = self.pose()
        if p and free and self.mission in CLEARING:
            turn = self.search.turn_side(p, turn, self.unchecked(), self.wound)
        self.driving = False
        self.send(self.spin_client, Spin.Goal(target_yaw=float(turn), time_allowance=Duration(seconds=15).to_msg()))

    def send(self, client, goal):
        if client is not self.nav:
            self.drop_old()
        self.old, self.client = None, client            # NavigateToPose 는 새 목표를 받으면 하던 목표를 스스로 바꾼다
        self.token += 1
        self.idling = False
        self.still = self.place = self.held = None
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
        if self.task is not None and self.state == S.RUNNING:
            self.tick()                                 # 다음 주기를 기다리지 않고 이어서 한다

    def on_failed(self, why):
        self.busy, self.nav_goal = False, None
        if self.idling:                                 # 둘러보기가 안 된 것은 하던 일의 실패로 치지 않는다
            self.idling, self.t_look = False, self.now() + 3.
            return
        self.retry += 1
        self.t_wait = self.now() + 1.
        self.get_logger().warn(f'[B13][{self.robot}] {why} -> ' + (f'다시 시도 {self.retry}/{NAV_RETRY - 1}' if self.retry < NAV_RETRY else '실패로 보고'))

    def drop_old(self):
        """새 동작이 이동이 아니었으면 전에 하던 이동을 취소한다."""
        if self.old is not None:
            self.old.cancel_goal_async()
            self.old = None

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
