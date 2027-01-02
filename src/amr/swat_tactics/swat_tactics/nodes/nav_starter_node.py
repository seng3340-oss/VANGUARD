"""노드 nav_starter (로봇마다 1개): 위치 추정과 Nav2 를 차례로 켠다. 켜지다 멈추면 그 자리부터 다시 켠다.

왜 필요한가: Nav2 의 lifecycle_manager 는 '켜라'는 요청의 답을 한 번 놓치면 끝없이 기다린다. 실물 robot8 에서 여러 번 났다.
이 노드는 답을 놓치면 그 노드의 실제 상태를 다시 물어보고 이어 간다. 그래서 lifecycle_manager 는 autostart 를 끄고 쓴다.
맵도 한 번만 오는 신호라 놓칠 수 있다. 놓치면 길 찾기가 끝까지 안 되므로, 맵이 들어갔는지 보고 아니면 planner_server 만 다시 켠다.
순서: map_server, amcl -> 위치(TF)가 나올 때까지 기다림(도킹 중이면 라이다가 꺼져 나오지 않는다) -> Nav2
"""
import rclpy
from lifecycle_msgs.msg import State, Transition
from lifecycle_msgs.srv import ChangeState, GetState
from nav2_msgs.srv import GetCostmap
from nav_msgs.srv import GetMap
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

LOCALIZATION = ['map_server', 'amcl']
NAVIGATION = ['controller_server', 'planner_server', 'behavior_server', 'velocity_smoother', 'collision_monitor', 'bt_navigator']
EXTRA = ['smoother_server', 'route_server', 'waypoint_follower', 'docking_server']     # slam 방식(turtlebot4 의 launch)에서만 켜진다
OPTIONAL = set(EXTRA)                                                                  # 버전에 따라 없을 수 있다
ANSWER = 4.                 # 답을 기다리는 시간 s


class NavStarter(Node):
    def __init__(self):
        super().__init__('nav_starter')
        self.robot = self.get_namespace().strip('/')
        self.known_map = self.declare_parameter('known_map', True).value
        self.scan = False
        self.create_subscription(LaserScan, 'scan', lambda m: setattr(self, 'scan', True), qos_profile_sensor_data)
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)

    def say(self, text, warn=False):
        if warn:                                        # 한 줄에서 등급을 바꿔 쓰면 rclpy 가 오류를 낸다
            self.get_logger().warn(f'[켜기][{self.robot}] {text}')
        else:
            self.get_logger().info(f'[켜기][{self.robot}] {text}')

    def ask(self, kind, service, request, wait=ANSWER):
        """답이 없으면 None. 기다리느라 멈추지 않는다."""
        client = self.create_client(kind, service)
        try:
            if not client.wait_for_service(wait):
                return None
            f = client.call_async(request)
            rclpy.spin_until_future_complete(self, f, timeout_sec=wait)
            return f.result() if f.done() else None
        finally:
            self.destroy_client(client)

    def state(self, name, wait=ANSWER):
        r = self.ask(GetState, f'{name}/get_state', GetState.Request(), wait)
        return None if r is None else r.current_state.id

    def pause(self, seconds):
        end = self.get_clock().now().nanoseconds + seconds * 1e9
        while rclpy.ok() and self.get_clock().now().nanoseconds < end:
            rclpy.spin_once(self, timeout_sec=.1)

    def bring(self, name):
        """name 이 active 가 될 때까지 상태를 보며 한 단계씩 올린다."""
        missed = 0
        while rclpy.ok():
            now = self.state(name, 8. if name in OPTIONAL else ANSWER)
            if now == State.PRIMARY_STATE_ACTIVE:
                return True
            if now is None:
                missed += 1
                if name in OPTIONAL and missed > 1:
                    self.say(f'{name} 은 없음 -> 건너뜀')
                    return False
                if missed % 5 == 0:
                    self.say(f'{name} 이 아직 안 보임 -> 계속 기다림', True)
                continue
            if now == State.PRIMARY_STATE_FINALIZED:
                self.say(f'{name} 이 꺼져 있음 -> launch 를 다시 켜야 함', True)
                return False
            step = {State.PRIMARY_STATE_UNCONFIGURED: Transition.TRANSITION_CONFIGURE, State.PRIMARY_STATE_INACTIVE: Transition.TRANSITION_ACTIVATE}.get(now)
            if step is None:                            # 바뀌는 중
                self.pause(.5)
                continue
            q = ChangeState.Request()
            q.transition.id = step
            r = self.ask(ChangeState, f'{name}/change_state', q, 10.)
            if r is None:
                self.say(f'{name} 의 답을 놓침 -> 실제 상태를 보고 이어서 켬', True)
            elif not r.success:
                self.say(f'{name} 이 아직 못 켜짐 -> 2초 뒤 다시', True)
                self.pause(2.)
        return False

    def map_loaded(self):
        """길 찾기 지도의 크기가 기존 맵과 같은지. 맵을 못 받으면 기본 크기(5 x 5 m)로 남는다. 답이 없으면 None."""
        known, cost = self.ask(GetMap, 'map_server/map', GetMap.Request()), self.ask(GetCostmap, 'global_costmap/get_costmap', GetCostmap.Request())
        if known is None or cost is None:
            return None
        a, b = known.map.info, cost.map.metadata
        return (a.width, a.height) == (b.size_x, b.size_y)

    def check_map(self, name='planner_server'):
        """맵이 길 찾기 지도에 들어갈 때까지 확인한다. 8초가 지나도 없으면 planner_server 만 껐다 켜서 맵을 다시 받는다."""
        while rclpy.ok():
            for _ in range(8):
                if self.map_loaded():
                    self.say('길 찾기 지도에 맵이 들어감')
                    return
                self.pause(1.)
            self.say('길 찾기 지도가 맵을 못 받음 -> planner_server 를 다시 켜서 받음', True)
            for step in (Transition.TRANSITION_DEACTIVATE, Transition.TRANSITION_CLEANUP):
                q = ChangeState.Request()
                q.transition.id = step
                self.ask(ChangeState, f'{name}/change_state', q, 10.)
            self.bring(name)

    def run(self):
        if self.known_map:
            for name in LOCALIZATION:
                self.bring(name)
            self.say('위치 추정 켜짐')
        n = 0
        while rclpy.ok() and not self.tf.can_transform('map', 'base_link', Time()):
            self.pause(1.)
            n += 1
            if n % 10 == 0:
                self.say(f'라이다 신호가 안 옴 -> 도킹 중이면 언도킹할 것. 이미 풀었으면 ros2 topic hz /{self.robot}/scan 으로 로봇과의 연결부터 볼 것' if not self.scan else '위치(TF)가 아직 안 나옴 -> 처음 위치에 놓였는지, 오도메트리가 나오는지 볼 것', True)
        for name in NAVIGATION if self.known_map else NAVIGATION[:5] + EXTRA + NAVIGATION[5:]:
            if self.bring(name) and name == 'planner_server' and self.known_map:
                self.check_map()
        self.say('Nav2 켜짐')


def main():
    rclpy.init()
    try:
        node = NavStarter()
        node.run()                                      # 다 켜면 스스로 끝난다. 남아 있으면 통신 상대만 하나 늘어난다
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
