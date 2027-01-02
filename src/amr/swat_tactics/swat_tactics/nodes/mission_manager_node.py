"""노드 mission_manager (1개): 임무 상태 머신을 돌려 두 로봇에게 동작을 하나씩 준다.

판단은 모두 core/mission_logic.py 에 있고, 이 파일은 ROS 메시지와 그 판단부를 이어 준다.

구독  /robotN/tactical_status   동작 결과와 위치
      /robotN/detections        amr_detector 의 판정(그 로봇의 map 좌표)
      /robotN/site_transform    map -> site 변환
      /swat/new_objects         기존 맵에 없던 물체 (map_compare)
발행  /robotN/tactical_task     지금 할 동작 (바뀔 때마다)
      /swat/mission_state       임무 상태와 대상 목록 (5 Hz, 관제 화면과 로봇 안전 정지가 함께 씀)
서비스 /swat/declare_emergency (목표 x, y): 복도 확인 -> 큰 방 -> 작은 방을 이어서 한다,  /swat/stop (Trigger)
      /swat/patrol_stopped (Trigger): patrol_node 가 순찰을 멈췄다고 알림. 선포를 받으면 EMERGENCY 로 알리고, 이것을 받은 뒤 두 로봇을 도크에서 꺼내 출동한다
      /swat/release (Trigger): 상황 해제. 수색이 끝난(REPORT) 뒤 관제가 부른다. RETURN 으로 알리고 한 대씩 도킹시킨 다음 STANDBY 로 돌아간다
액션  /robotN/leave_dock, /robotN/go_dock   도크에서 나오기와 돌아가기. dock_node(swat_patrol)가 한다
"""
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_srvs.srv import Trigger

from swat_interfaces.msg import Detection, MapObjects, MissionState, TacticalStatus, TacticalTask, Target
from swat_interfaces.srv import DeclareEmergency

from ..core.geometry import Pose, Transform
from ..core.mission_logic import MissionLogic, Mode, State, Status
from ..core.site import load_site
from .dock_queue import GO, LEAVE, DockQueue
from .common import LATCHED, SITE_FRAME, transform_from_msg

READY_WAIT = 10.0           # 도크에서 나온 뒤 이만큼 지나도 준비가 안 되면 화면에 경고한다 s
PATROL_WAIT = 10.0          # 선포 뒤 순찰이 멈췄다는 연락이 이만큼 없으면 화면에 경고한다 s. 출동은 하지 않는다
RESEND = 1.0                # 로봇이 새 동작을 받았다는 답을 기다리는 시간 s


class MissionManager(Node):
    def __init__(self):
        super().__init__('mission_manager')
        site = load_site(self.declare_parameter('site_file', '').value)
        for w in site.warnings:
            self.get_logger().warn(w)
        self.site, self.phase, self.t_phase = site, '', 0.      # phase: 출동 전후에 하는 일. 아래 set_phase 참고
        self.logic = MissionLogic(site, log=self.get_logger().info)
        self.sent = {}                                  # 로봇 -> (마지막으로 보낸 동작 번호, 보낸 시각)
        self.tf = {}
        self.eyes = None                                # 객체 인지가 연결돼 있는지
        self.map_pose = site.map_pose if self.declare_parameter('known_map', True).value else Transform()    # 현장 좌표 -> 맵 좌표
        self.pub_task = {}
        for r in self.logic.robots:
            self.pub_task[r] = self.create_publisher(TacticalTask, f'/{r}/tactical_task', LATCHED)
            self.create_subscription(TacticalStatus, f'/{r}/tactical_status', lambda m, r=r: self.on_status(r, m), 10)
            self.create_subscription(Detection, f'/{r}/detections', lambda m, r=r: self.on_detection(r, m), 10)
            self.create_subscription(TransformStamped, f'/{r}/site_transform', lambda m, r=r: self.tf.update({r: transform_from_msg(m)}), LATCHED)
        self.create_subscription(MapObjects, '/swat/new_objects', self.on_objects, 10)
        self.goal = None                                # 선포를 받았지만 아직 출동하지 않은 목표(현장 좌표)
        self.been_ready = set()                         # 위치와 Nav2 가 한 번이라도 준비된 로봇
        self.docks = DockQueue(self, self.logic.robots)
        self.pub_state = self.create_publisher(MissionState, '/swat/mission_state', 10)
        if self.declare_parameter('enable_patrol', False).value:                    # 평시 순찰은 다른 노드의 몫
            self.create_service(Trigger, '/swat/start_patrol', self.on_patrol)
        self.create_service(DeclareEmergency, '/swat/declare_emergency', self.on_declare)
        self.create_service(Trigger, '/swat/stop', self.on_stop)
        self.create_service(Trigger, '/swat/patrol_stopped', self.on_patrol_stopped)
        self.create_service(Trigger, '/swat/release', self.on_release)
        self.create_timer(0.2, self.tick)
        self.get_logger().info(f'{site.name}: 방 {len(site.rooms)}개. /swat/declare_emergency 를 부르면 복도 확인부터 시작합니다.')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # ------------------------------------------------------------ 입력
    def on_status(self, robot, m):
        if m.ready:
            self.been_ready.add(robot)
        self.logic.on_status(robot, Status(m.task_id, State(m.state), Pose(m.x, m.y, m.yaw), (m.goal_x, m.goal_y), self.now(), m.ready))

    def on_detection(self, robot, m):
        """탐지 좌표를 현장 좌표로 바꿔 넘긴다. 그 로봇의 위치를 모르면 버린다."""
        s = self.logic.status.get(robot)
        if robot in self.tf and s is not None and s.ready:
            self.logic.on_detection(robot, m.label, m.confidence, *self.tf[robot].point(m.x, m.y))

    def on_objects(self, m):
        self.logic.on_new_objects([(o.id, o.x, o.y, o.size) for o in m.objects])

    def ready(self):
        """두 로봇이 모두 지도, 위치, Nav2 를 갖췄는지."""
        return all(r in self.logic.status and self.logic.status[r].ready for r in self.logic.robots)

    def on_patrol(self, _, res):
        res.success = self.ready() and self.logic.start_patrol()
        res.message = '순찰을 시작합니다.' if res.success else '두 로봇이 아직 준비되지 않았거나 이미 임무 중입니다.'
        return res

    def on_declare(self, req, res):
        """관제 요원만 부른다. 로봇이 스스로 선포하지 않는다."""
        if self.logic.mode == Mode.STANDBY or self.phase == 'RETURN':       # 바로 출동하지 않는다. 순찰을 멈추고 도크에서 나온 뒤에 한다
            # 도킹 중이면 라이다가 꺼져 준비가 안 돼 있다. dock_node 가 있으면 나와서 준비된다
            # 단, 한 번도 준비된 적이 없으면 받지 않는다. 위치를 잡기 전에 도크에서 나오면 AMCL 이 그동안 움직인 것을 모른다
            res.success = self.ready() or self.docks.available(LEAVE) and self.been_ready >= set(self.logic.robots)
            if res.success:
                self.goal = self.map_pose.inverse().point(req.x, req.y)
                if self.phase == 'RETURN':                                  # 복귀하던 중이면 순찰은 이미 멈춰 있다
                    self.reset()
                    self.leave_docks()
                elif not self.phase:
                    self.set_phase('PATROL_STOP')
                self.publish_state()                    # 0.2초를 기다리지 않고 바로 알린다
            res.message = '순찰을 멈추고 도크에서 나온 뒤 출동합니다.' if res.success else '두 로봇의 위치와 Nav2 가 아직 준비되지 않았거나 dock_node 가 연결되지 않았습니다. 잠시 뒤 다시 선포하세요.'
            self.get_logger().info(f'[관제] 선포: {res.message}')
            return res
        busy = self.logic.mode not in (Mode.STANDBY, Mode.PATROL)
        res.success = self.ready() and self.logic.declare(*self.map_pose.inverse().point(req.x, req.y))
        start = '두 대가 복도부터 확인합니다.' if self.logic.site.corridor else '두 대가 출동합니다.'
        res.message = ('새 목격 위치를 먼저 확인합니다.' if busy else start) if res.success else '두 로봇이 아직 준비되지 않았거나 임무가 끝났습니다.'
        return res

    def on_patrol_stopped(self, _, res):
        """순찰이 멈췄다는 연락. 출동 준비를 시작한다. 답을 못 받아 다시 온 연락에도 성공으로 답한다."""
        if self.phase == 'PATROL_STOP':
            self.get_logger().info('[순찰] 멈췄다는 연락을 받음')
            self.leave_docks()
        res.success = bool(self.phase) or self.logic.mode != Mode.STANDBY
        res.message = '확인했습니다.' if res.success else '비상 상황이 아닙니다.'
        return res

    def on_release(self, _, res):
        """관제의 상황 해제. 사람이 결과를 확인하고 부른다. 로봇이 스스로 해제하지 않는다."""
        if self.phase or self.logic.mode != Mode.REPORT:
            res.success, res.message = False, '수색이 끝난(REPORT) 뒤에만 해제할 수 있습니다.'
        elif not self.docks.available(GO):
            res.success, res.message = False, 'dock_node 가 꺼져 있어 복귀할 수 없습니다.'
        else:
            # 출발 자리(도크 옆)에 가까운 로봇부터 보낸다. 먼 로봇이 지나갈 길을 비워 준다
            where = self.logic.status
            far = lambda r: where[r].pose.distance(self.site.start[r]) if r in where else 0.
            self.docks.start(GO, sorted(self.logic.robots, key=far))
            self.set_phase('RETURN')
            self.publish_state()
            res.success, res.message = True, '한 대씩 도크로 돌아갑니다.'
        self.get_logger().info(f'[관제] 상황 해제: {res.message}')
        return res

    # ------------------------------------------------------------ 출동 준비와 복귀
    def set_phase(self, phase):
        """'' 없음 | PATROL_STOP 순찰이 멈추기를 기다림 -> LEAVE 도크에서 나옴 -> READY 위치와 Nav2 준비를 기다림 -> 출동 | RETURN 도크로 복귀"""
        self.phase, self.t_phase = phase, self.now()

    def leave_docks(self):
        """두 로봇을 도크에서 꺼낸다. 이미 나와 있으면 dock_node 가 바로 성공으로 답한다."""
        if self.docks.available(LEAVE):
            self.docks.start(LEAVE, self.logic.robots)
            self.set_phase('LEAVE')
        else:                                           # dock_node 없이 쓰는 경우. 로봇이 이미 도크 밖이어야 한다
            self.get_logger().warn('[도킹] dock_node 가 꺼져 있어 도크에서 나오는 단계를 건너뜀')
            self.set_phase('READY')

    def reset(self):
        """다음 상황을 받을 수 있게 임무를 처음으로 되돌린다. 동작 번호는 이어서 센다(로봇이 옛 동작과 헷갈리지 않게)."""
        old, self.logic = self.logic, MissionLogic(self.site, log=self.get_logger().info)
        self.logic.next_id, self.logic.status, self.logic.eyes = old.next_id, old.status, old.eyes

    def step_phase(self):
        """0.2초마다. 지금 단계가 끝났으면 다음 단계로 넘어간다."""
        late, warn = self.now() - self.t_phase, lambda text: self.get_logger().warn(text, throttle_duration_sec=5.)
        if self.phase == 'PATROL_STOP' and late > PATROL_WAIT:
            warn('[순찰] 멈췄다는 연락이 없어 출동하지 않음. 로봇이 멈춘 것을 눈으로 확인하고 /swat/patrol_stopped 를 부르면 출동합니다.')
        elif self.phase == 'LEAVE' and self.docks.step(self.now()):
            if self.docks.failed:
                self.get_logger().error(f"[도킹] {', '.join(self.docks.failed)} 이(가) 도크에서 나오지 못해 다시 시킴. 그만두려면 /swat/stop")
                self.docks.start(LEAVE, self.docks.failed)
            else:
                self.set_phase('READY')
        elif self.phase == 'READY':
            if self.ready():
                goal, self.goal = self.goal, None
                self.set_phase('')
                self.logic.declare(*goal)
            elif late > READY_WAIT:
                warn('[출동] 두 로봇의 지도, 위치, Nav2 가 준비되기를 기다림')
        elif self.phase == 'RETURN' and self.docks.step(self.now()):
            self.set_phase('')
            if self.docks.failed:
                self.get_logger().error(f"[도킹] {', '.join(self.docks.failed)} 이(가) 도킹하지 못함. 길을 확인하고 /swat/release 를 다시 부르세요.")
            else:
                self.reset()
                self.get_logger().info('[상태] 두 대 모두 도킹함 -> STANDBY. 다음 상황을 받을 수 있습니다.')

    def on_stop(self, _, res):
        self.goal = None                                # 출동 준비나 복귀 중이면 취소한다
        self.docks.cancel()
        self.set_phase('')
        self.logic.stop()
        self.send_tasks()
        res.success, res.message = True, '두 대 모두 멈췄습니다.'
        return res

    # ------------------------------------------------------------ 0.2초마다
    def tick(self):
        eyes = any(self.count_publishers(f'/{r}/detections') for r in self.logic.robots)
        if eyes != self.eyes:
            self.eyes = self.logic.eyes = eyes
            self.get_logger().info('[인지] ' + ('객체 인지가 연결됨' if eyes else '객체 인지가 연결되지 않음 -> 사람 앞에서 멈추거나 물건 종류를 확인하는 동작은 하지 않음'))
        self.step_phase()
        if self.logic.mode != Mode.STANDBY:
            self.logic.update(self.now())
        self.send_tasks()
        self.publish_state()

    def send_tasks(self):
        """번호가 바뀐 동작을 보낸다. 로봇이 1초 안에 그 번호로 답하지 않으면 못 받은 것으로 보고 다시 보낸다."""
        for r, t in self.logic.task.items():
            last, when = self.sent.get(r, (0, 0.))
            s = self.logic.status.get(r)
            if t.id == 0 or t.id == last and (s is None or s.task_id == t.id or self.now() - when < RESEND):
                continue
            if t.id == last:
                self.get_logger().warn(f'[B13][{r}] 동작 {t.id}번을 못 받음 -> 다시 보냄', throttle_duration_sec=10.)
            m = TacticalTask(task_id=t.id, type=int(t.type), room=t.room, x=float(t.x), y=float(t.y), yaw=float(t.yaw), speed_percent=float(t.speed))
            m.header.frame_id, m.header.stamp = SITE_FRAME, self.get_clock().now().to_msg()
            self.pub_task[r].publish(m)
            self.sent[r] = (t.id, self.now())

    def publish_state(self):
        g, m = self.logic, MissionState()
        m.header.frame_id, m.header.stamp = SITE_FRAME, self.get_clock().now().to_msg()
        m.state, m.mode, m.room = g.mode.value, g.mode_number, g.room.name if g.room else ''
        if self.phase:
            m.state = 'RETURN' if self.phase == 'RETURN' else 'EMERGENCY'
        m.robots, m.roles, m.rooms_done = g.robots, [g.task[r].role for r in g.robots], g.done
        m.targets = [Target(id=t.id, label=t.label, confirmed=t.confirmed, hits=t.hits, confidence=float(t.confidence), x=float(t.x), y=float(t.y)) for t in g.targets.known()]
        m.targets += [Target(id=o.id, label=o.label, x=float(o.x), y=float(o.y)) for o in g.objects.values() if not o.confirmed]
        for t in m.targets:
            t.map_x, t.map_y = map(float, self.map_pose.point(t.x, t.y))
        self.pub_state.publish(m)


def main():
    rclpy.init()
    try:
        rclpy.spin(MissionManager())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
