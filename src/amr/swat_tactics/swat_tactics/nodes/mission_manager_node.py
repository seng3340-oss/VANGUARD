"""노드 mission_manager (1개): 임무 상태 머신을 돌려 두 로봇에게 동작을 하나씩 준다.

판단은 모두 core/mission_logic.py 에 있고, 이 파일은 ROS 메시지와 그 판단부를 이어 준다.

구독  /robotN/tactical_status   동작 결과와 위치
      /robotN/detections        amr_detector 의 판정(그 로봇의 map 좌표)
      /robotN/site_transform    map -> site 변환
      /swat/new_objects         기존 맵에 없던 물체 (map_compare)
발행  /robotN/tactical_task     지금 할 동작 (바뀔 때마다)
      /swat/mission_state       임무 상태와 대상 목록 (5 Hz, 관제 화면과 로봇 안전 정지가 함께 씀)
명령  /swat/start_patrol, /swat/stop, /swat/declare_emergency (목표 x, y): JSON 요청과 <토픽>/response. 앞의 둘은 Trigger 서비스로도 받음
"""
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_srvs.srv import Trigger

from swat_interfaces.msg import Detection, MapObjects, MissionState, TacticalStatus, TacticalTask, Target
from swat_interfaces.ros import CommandServer, DECLARE_EMERGENCY, START_PATROL, STOP, json_publisher, json_subscription

from ..core.geometry import Pose, Transform
from ..core.mission_logic import MissionLogic, Mode, State, Status
from ..core.site import load_site
from .common import LATCHED, SITE_FRAME, transform_from_msg

RESEND = 1.0                # 로봇이 새 동작을 받았다는 답을 기다리는 시간 s


class MissionManager(Node):
    def __init__(self):
        super().__init__('mission_manager')
        site = load_site(self.declare_parameter('site_file', '').value)
        for w in site.warnings:
            self.get_logger().warn(w)
        self.logic = MissionLogic(site, log=self.get_logger().info)
        self.sent = {}                                  # 로봇 -> (마지막으로 보낸 동작 번호, 보낸 시각)
        self.tf = {}
        self.map_pose = site.map_pose if self.declare_parameter('known_map', True).value else Transform()    # 현장 좌표 -> 맵 좌표
        self.pub_task = {}
        for r in self.logic.robots:
            self.pub_task[r] = json_publisher(self, TacticalTask, f'/{r}/tactical_task', LATCHED)
            json_subscription(self, TacticalStatus, f'/{r}/tactical_status', lambda m, r=r: self.on_status(r, m), 10)
            json_subscription(self, Detection, f'/{r}/detections', lambda m, r=r: self.on_detection(r, m), 10)
            self.create_subscription(TransformStamped, f'/{r}/site_transform', lambda m, r=r: self.tf.update({r: transform_from_msg(m)}), LATCHED)
        json_subscription(self, MapObjects, '/swat/new_objects', self.on_objects, 10)
        self.pub_state = json_publisher(self, MissionState, '/swat/mission_state', 10)
        self.create_service(Trigger, '/swat/start_patrol', self.on_patrol)
        self.create_service(Trigger, '/swat/stop', self.on_stop)
        self.commands = [CommandServer(self, t, h) for t, h in ((START_PATROL, self.on_patrol), (DECLARE_EMERGENCY, self.on_declare), (STOP, self.on_stop))]
        self.create_timer(0.2, self.tick)
        self.get_logger().info(f'{site.name}: 방 {len(site.rooms)}개. /swat/start_patrol 을 부르면 순찰을 시작합니다.')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # ------------------------------------------------------------ 입력
    def on_status(self, robot, m):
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
        res.success = self.ready() and self.logic.declare(*self.map_pose.inverse().point(req.x, req.y))
        res.message = '두 대가 출동합니다.' if res.success else '두 로봇이 아직 준비되지 않았거나 이미 임무 중입니다.'
        return res

    def on_stop(self, _, res):
        self.logic.stop()
        self.send_tasks()
        res.success, res.message = True, '두 대 모두 멈췄습니다.'
        return res

    # ------------------------------------------------------------ 0.2초마다
    def tick(self):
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
