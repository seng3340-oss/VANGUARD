#!/usr/bin/env python3
"""평시 순찰을 진행하는 노드. 평시에만 순찰하고, 비상이면 멈춘 뒤 매니저에게 알린다.

실행: ros2 launch swat_patrol patrol.launch.py              매니저와 함께 (dock_node 도 같이 켜진다. 로봇이 움직인다)
      ros2 launch swat_patrol patrol.launch.py alone:=true  매니저 없이 순찰만 한 바퀴

한 바퀴 (run_cycle 함수). 한 단계라도 실패하면 다음 단계로 가지 않는다
  1. 도크에서 나오기   dock_node 의 leave_dock
  2. 지점 순찰         patrol_route.py 의 route.run()
  3. 도크로 돌아가기   dock_node 의 go_dock

매니저(mission_manager)와 주고받는 것
  받음  /swat/mission_state    토픽. 평시(STANDBY, PATROL)면 순찰하고, 다른 값이면 멈춘다. 0.5초 끊겨도 멈춘다
  보냄  /swat/patrol_stopped   서비스(Trigger). 비상이라 멈췄을 때 '다 멈췄다'고 알린다. 매니저는 이것을 받고 출동시킨다

상황이 끝나 평시로 돌아오고 로봇이 도킹돼 있으면 1번 지점부터 다시 순찰한다.
미리 켜 둘 것: 로컬라이제이션(내 위치), Nav2(이동)
"""
import sys
import time

from irobot_create_msgs.action import Dock, Undock
from irobot_create_msgs.msg import DockStatus
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from std_srvs.srv import Trigger
from swat_interfaces.msg import MissionState

from .patrol_route import CONFIG, Halted, RoutePatrol, wait_future, wait_until

PEACE = ('STANDBY', 'PATROL')   # 평시. 임무 상태가 이 중 하나일 때만 순찰하고, 다른 값은 모두 비상으로 본다
SILENCE = 0.5           # 임무 상태가 이만큼 안 오면 매니저가 꺼졌거나 통신이 끊긴 것으로 보고 멈춘다 s
SETTLE = 0.5            # 취소한 뒤 로봇이 감속해서 완전히 설 시간 s
LEAVE_TIME = 120.0      # 도크에서 나오는 제한 시간 s
DOCK_TIME = 600.0       # 도크로 돌아가는 제한 시간 s. 이동을 몇 번 다시 하는 시간까지 넣었다


class PatrolNode(Node):
    """순찰을 진행하는 노드. 이동과 회전은 RoutePatrol, 도킹과 언도킹은 dock_node 에 맡긴다."""

    def __init__(self) -> None:
        super().__init__('patrol_node')
        # 파라미터: patrol.yaml 이나 명령줄(-p robot:=robot8)에서 바꿀 수 있는 값. 여기 적은 값은 기본값이다
        self.robot = self.declare_parameter('robot', 'robot2').value    # 순찰은 이 로봇 1대만 한다
        # True 면 매니저 없이 순찰만 한 바퀴 하고 끝낸다. 순찰만 따로 시험할 때 쓴다
        self.alone = self.declare_parameter('alone', False).value
        # 지점 이동과 회전을 맡는 객체. patrol.yaml 의 좌표도 여기서 읽는다
        self.route = RoutePatrol(self, [self.robot])

        self.mission = ''           # 매니저가 마지막으로 보낸 임무 상태. 아직 못 받았으면 빈 글자
        self.heard = 0.0            # 그것을 받은 시각
        self.docked = None          # 로봇이 도크에 꽂혀 있는지. 아직 모르면 None
        self.create_subscription(MissionState, '/swat/mission_state', self._on_mission, 10)
        self.create_subscription(DockStatus, f'/{self.robot}/dock_status', self._on_dock, qos_profile_sensor_data)
        self.nav_state = self.create_client(GetState, f'/{self.robot}/bt_navigator/get_state')    # Nav2 에서 마지막에 켜지는 노드
        self.stopped = self.create_client(Trigger, '/swat/patrol_stopped')
        if not self.alone:
            self.route.halt = self._must_stop       # 이동, 회전, 도킹을 기다리는 동안 계속 확인한다

    def _on_mission(self, m) -> None:
        """임무 상태를 받을 때마다 불린다. 바뀔 때만 화면에 남긴다."""
        if m.state != self.mission:
            self.get_logger().info(f'임무 상태: {m.state}')
        self.mission, self.heard = m.state, time.monotonic()

    def _on_dock(self, m) -> None:
        self.docked = m.is_docked

    def _danger(self) -> bool:
        """비상인지. 평시가 아닌 상태는 모두 비상으로 본다."""
        return self.mission != '' and self.mission not in PEACE

    def _must_stop(self) -> bool:
        """순찰을 멈춰야 하는지: 비상이거나, 매니저 신호가 끊겼거나, 아직 한 번도 못 받았다."""
        return self._danger() or time.monotonic() - self.heard > SILENCE

    def _nav_ready(self) -> bool:
        """Nav2 가 다 켜졌는지. 켜지기 전에 도크에서 나오면 위치를 잃거나 길 한가운데서 못 움직인다."""
        if not self.nav_state.service_is_ready():
            return False
        future = self.nav_state.call_async(GetState.Request())
        if wait_future(self, future, 1.0):
            return future.result().current_state.id == State.PRIMARY_STATE_ACTIVE
        self.nav_state.remove_pending_request(future)
        return False

    def run_cycle(self) -> bool:
        """순찰 한 바퀴. 도킹까지 끝났으면 True, 중간에 실패했으면 False. 멈춰야 하면 Halted 로 빠져나간다."""
        # 1. 도크에서 나온다. 이미 밖이면(멈췄다가 이어서 할 때) 라이다만 확인한다. 반쯤 나온 채 서면 안 되므로 끝까지 한다
        if self.route._action(self.robot, 'leave_dock', Undock, Undock.Goal(), LEAVE_TIME, can_halt=False) is None:
            self.get_logger().error('도크에서 나오지 못했습니다. dock_node 화면을 확인하세요.')
            return False
        # 2. 지점을 차례로 돈다
        self.route.run(self.robot)
        # 3. 도크로 돌아간다
        if self.route._action(self.robot, 'go_dock', Dock, Dock.Goal(), DOCK_TIME) is None:
            self.get_logger().error('도크로 돌아가지 못했습니다. dock_node 화면을 확인하세요.')
            return False
        self.route.point = 1
        self.get_logger().info('순찰이 완료되었습니다.')
        return True

    def serve(self) -> bool:
        """평시면 순찰하고, 비상이면 멈춘 뒤 매니저에게 알리고 기다린다. 한 바퀴를 마치면 켜진 채 비상을 기다린다."""
        log = self.get_logger()
        lap_over = False            # 이번 순찰이 끝났는지
        ready = False               # Nav2 가 켜지고 로봇이 도크에 있는 것을 확인했는지. 처음 한 번만 본다
        emergency = False           # 비상을 겪었는지. 평시로 돌아오고 도킹까지 확인해야 풀린다
        reported = False            # 이번 비상에 멈췄다고 알렸는지
        told = ''                   # 같은 안내를 되풀이하지 않으려고 마지막 안내를 기억한다

        def say(text):
            nonlocal told
            if text != told:
                log.info(text)
            told = text

        while rclpy.ok():
            if self._danger():
                emergency = True
                if not reported:
                    reported = self._report_stopped()
                    if reported:
                        say('매니저가 확인했습니다. 상황이 끝나고 도킹할 때까지 기다립니다.')
            elif self._must_stop():
                say('매니저(mission_manager)의 신호를 기다립니다.')
            elif emergency:
                # 평시로 돌아왔다. 로봇이 방 안에 있을 수도 있으므로 도킹된 것을 확인한 뒤에만 다시 시작한다
                reported = False
                if self.docked:
                    emergency = lap_over = False
                    self.route.point = 1
                    say('상황이 끝났습니다. 1번 지점부터 다시 순찰합니다.')
                else:
                    say('평시로 돌아왔지만 로봇이 도킹돼 있지 않아 순찰하지 않습니다.')
            elif not ready:
                if not self._nav_ready():
                    say('Nav2 가 다 켜지기를 기다립니다.')
                elif not self.docked:
                    say('로봇이 도킹돼 있지 않아 순찰을 시작하지 않습니다.')
                else:
                    ready = True
            elif not lap_over:
                told = ''
                try:
                    ok = self.run_cycle()
                    lap_over = True
                    say(('한 바퀴를 마쳤습니다.' if ok else '순찰을 끝내지 못했습니다.') + ' 비상 연락을 받으려고 계속 켜 둡니다. 끄려면 Ctrl+C')
                except Halted:
                    log.warning('비상 상황이라 순찰을 멈춥니다.' if self._danger() else '매니저 신호가 끊겨 멈춥니다. 돌아오면 이어서 합니다.')
                continue
            rclpy.spin_once(self, timeout_sec=0.1)
        return False

    def _report_stopped(self) -> bool:
        """로봇이 멈춘 것을 확인하고 매니저에게 알린다. 답을 받을 때까지 1초마다 다시 보낸다. 비상이 풀리면 False."""
        while rclpy.ok() and self._danger():
            # 취소가 확인되지 않았으면 로봇이 아직 움직일 수 있으므로 멈췄다고 알리지 않는다
            if not self.route.settle():
                self.get_logger().error('이동 취소가 확인되지 않아 멈췄다고 알리지 못합니다. 다시 취소합니다.')
                continue
            wait_until(self, lambda: False, SETTLE)
            answer = None
            if self.stopped.service_is_ready():
                future = self.stopped.call_async(Trigger.Request())     # Trigger 는 보낼 내용이 없다. 부르는 것이 곧 '멈췄다'는 뜻이다
                if wait_future(self, future, 1.0):
                    answer = future.result()
                else:
                    self.stopped.remove_pending_request(future)
            if answer is not None and answer.success:
                return True
            self.get_logger().warning('멈췄다고 알렸지만 매니저의 확인을 못 받았습니다. 다시 보냅니다.')
            wait_until(self, lambda: False, 1.0 - SETTLE)
        return False


def main(args=None) -> None:
    """프로그램 시작점. 성공하면 종료 코드 0, 실패하면 1."""
    # 실행 명령에 '--params-file patrol.yaml' 을 자동으로 붙인다. 설정 파일을 먼저 읽고, 명령줄에서 준 값(-p robot:=robot8 등)이 있으면 그것을 쓴다
    argv = sys.argv if args is None else args
    # NO: Ctrl+C 를 rclpy 가 가로채지 않게 한다. 그래야 아래 except 로 와서 취소할 틈이 생긴다
    rclpy.init(args=[*argv[:1], '--ros-args', '--params-file', str(CONFIG), '--', *argv[1:]], signal_handler_options=SignalHandlerOptions.NO)
    node = PatrolNode()
    ok = False
    try:
        ok = node.run_cycle() if node.alone else node.serve()
    except KeyboardInterrupt:
        # 여기 오기 전에 _action() 이 하던 이동이나 도킹을 이미 취소했다
        node.get_logger().warning('사용자에 의해 중단되었습니다.')
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    # 다른 프로그램이 성공했는지 알 수 있게 종료 코드를 남긴다
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
