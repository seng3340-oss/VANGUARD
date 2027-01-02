#!/usr/bin/env python3
"""도킹과 언도킹을 맡는 노드. 로봇 두 대를 이 노드 하나가 맡고, 한 번에 한 대씩만 한다.

실행: ros2 run swat_patrol dock_node     (부르기 전에는 로봇을 움직이지 않는다)

받는 일 (액션: 오래 걸리고, 중간에 취소할 수 있는 요청)
  /robotN/leave_dock   도크에서 나오기   라이다 끄기 -> 언도킹 -> 라이다 데이터 확인
  /robotN/go_dock      도크로 돌아가기   도크 앞으로 이동 -> 도크 쪽으로 방향 맞추기 -> 도킹

부르는 곳
  patrol_node       순찰을 시작할 때 leave_dock, 마칠 때 go_dock
  mission_manager   비상 출동 전에 leave_dock, 상황 해제 뒤에 go_dock

이미 나와 있으면 leave_dock 은, 이미 꽂혀 있으면 go_dock 은 움직이지 않고 성공으로 답한다. 그래서 여러 번 불러도 된다.
터미널에서 직접 부르기: ros2 action send_goal /robot2/go_dock irobot_create_msgs/action/Dock "{}"
"""
from collections import deque
import math
import sys
import time

from irobot_create_msgs.action import Dock, Undock
from irobot_create_msgs.msg import DockStatus
import rclpy
from rclpy.action import ActionServer, CancelResponse
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
import rclpy.task
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Empty

from .patrol_route import CONFIG, Halted, RoutePatrol, wait_future, wait_until

LIDAR_WAIT = 20.0       # 언도킹 뒤 라이다 데이터를 기다리는 시간 s
POSE_WAIT = 3.0         # 라이다가 들어온 뒤 AMCL 이 위치를 다시 잡을 시간 s
STATUS_WAIT = 5.0       # 켠 뒤 로봇의 도킹 상태를 기다리는 시간 s
UNDOCK_TIME = 40.0      # 언도킹 제한 시간 s
DOCK_TIME = 120.0       # 도킹 제한 시간 s
DOCK_TRY = 2            # 도킹을 못 하면 도크 앞으로 다시 가서 이만큼 해 본다
DOCKED_SURE = 3.0       # 꽂힌 상태가 이만큼 이어졌는데 답이 없으면 답을 놓친 것으로 본다 s
LIDAR_QUIET = 8.0       # 켤 때 라이다 노드는 보이는데 데이터가 이만큼 없으면 꺼진 것으로 본다 s
FACE_DOCK = math.radians(8)     # 도크 앞에서 방향이 이보다 어긋나면 돌아서 맞춘다


class DockNode(Node):
    def __init__(self):
        super().__init__('dock_node')
        robots = list(self.declare_parameter('robots', ['robot2', 'robot8']).value)
        # 이동과 회전은 순찰과 같은 코드를 쓴다. 도크 앞 자리(home)도 patrol.yaml 에서 읽는다. 지도는 필요 없어 받지 않는다
        self.route = RoutePatrol(self, robots, maps=False)
        self.log = self.get_logger()
        self.docked, self.since = {}, {}        # 로봇 -> 꽂혀 있는지, 그렇게 바뀐 시각
        self.jobs, self.results = deque(), {}   # 할 일 목록, 끝난 일의 결과
        self.current = None                     # 지금 일을 시키고 있는 로봇
        self.servers = []
        for r in robots:
            self.create_subscription(DockStatus, f'/{r}/dock_status', lambda m, r=r: self._on_status(r, m.is_docked), qos_profile_sensor_data)
            for name, kind, work in (('leave_dock', Undock, self._leave), ('go_dock', Dock, self._go)):
                # 요청이 오면 목록에만 넣는다. 실제 일은 run() 이 하나씩 꺼내 하므로 두 로봇이 도크 앞에서 엉키지 않는다
                self.servers.append(ActionServer(
                    self, kind, f'/{r}/{name}', lambda h, k=kind: self._finish(h, k), cancel_callback=lambda h: CancelResponse.ACCEPT,
                    handle_accepted_callback=lambda h, r=r, n=name, w=work: self.jobs.append((h, r, n, w))))
        # True 면 켤 때 도크에 꽂힌 로봇의 라이다가 꺼져 있으면 켠다. 도크에서 위치를 잡은 뒤에 나와야 AMCL 이 움직인 것을 안다
        self.waking = {}
        if self.declare_parameter('lidar_on_start', False).value:
            self.waking = {r: self._watch_lidar(r) for r in robots}
            self.create_timer(0.5, self._wake_lidars)
        self.log.info(f'준비됨: {", ".join(robots)} 의 leave_dock, go_dock')

    def _on_status(self, robot, docked):
        if self.docked.get(robot) != docked:
            self.docked[robot], self.since[robot] = docked, time.monotonic()

    def _watch_lidar(self, robot):
        """라이다가 켜져 있는지 보려고 잠깐 받는다. seen: 라이다 노드를 처음 본 시각, sent: 켜라고 한 시각"""
        w = {'seen': None, 'sent': None, 'on': False, 'client': self.create_client(Empty, f'/{robot}/start_motor')}
        w['sub'] = self.create_subscription(LaserScan, f'/{robot}/scan', lambda m: w.update(on=True), qos_profile_sensor_data)
        return w

    def _wake_lidars(self):
        """켜져 있는 라이다에 또 켜라고 하면 라이다 노드가 죽는다. 그래서 노드가 보이는데 데이터가 없는 것을 확인한 뒤 한 번만 보낸다."""
        now = time.monotonic()
        for r, w in list(self.waking.items()):
            busy = any(j[1] == r for j in self.jobs) or self.current == r
            if w['on'] or busy or self.docked.get(r) is False or w['sent'] and now - w['sent'] > LIDAR_WAIT:
                if w['on']:
                    self.log.info(f'[{r}] 라이다 켜져 있음')
                elif self.docked.get(r) is False:
                    self.log.warning(f'[{r}] 도크 밖에 있어 라이다를 켜지 않음. 위치 추정은 도크에서 시작해야 맞으므로 도킹한 뒤 launch 를 다시 켜세요.')
                elif w['sent']:
                    self.log.error(f'[{r}] 라이다를 켰지만 데이터가 없습니다. 로봇에서 turtlebot4.service 를 다시 켜세요.')
                self.destroy_subscription(w['sub'])
                self.destroy_client(w['client'])
                del self.waking[r]
            elif not w['sent']:
                if not self.count_publishers(f'/{r}/scan') or r not in self.docked or not w['client'].service_is_ready():
                    w['seen'] = None
                elif w['seen'] is None:
                    w['seen'] = now
                elif now - w['seen'] > LIDAR_QUIET:
                    self.log.info(f'[{r}] 라이다가 꺼져 있어 켬')
                    w['sent'] = now
                    w['client'].call_async(Empty.Request())

    def run(self):
        """요청을 온 순서대로 하나씩 한다."""
        while rclpy.ok():
            if not self.jobs:
                rclpy.spin_once(self, timeout_sec=0.1)
                continue
            handle, robot, name, work = self.jobs.popleft()
            self.current = robot
            self.log.info(f'[{robot}] {name} 시작')
            ok = False
            # 부른 쪽이 취소하면 하던 이동을 멈춘다
            self.route.halt = lambda: handle.is_cancel_requested
            try:
                ok = work(robot)
            except Halted:
                while rclpy.ok() and not self.route.settle():       # 로봇이 멈춘 것을 확인한 뒤에 취소됐다고 답한다
                    self.log.error(f'[{robot}] 이동 취소가 확인되지 않아 다시 취소합니다.')
            self.log.info(f'[{robot}] {name} ' + ('완료' if ok else '취소됨' if handle.is_cancel_requested else '실패'))
            self.current = None
            self.results[bytes(handle.goal_id.uuid)] = ok
            handle.execute()                    # 이제 _finish() 가 불려 결과를 돌려준다

    def _finish(self, handle, kind):
        ok = self.results.pop(bytes(handle.goal_id.uuid))
        handle.succeed() if ok else handle.canceled() if handle.is_cancel_requested else handle.abort()
        return kind.Result()

    def _leave(self, robot):
        """도크에서 나온다. 반쯤 나온 채 서면 안 되므로 도중에 취소가 와도 끝까지 한다."""
        self.route.halt = lambda: False
        wait_until(self, lambda: robot in self.docked, STATUS_WAIT)
        if self.docked.get(robot) is False:
            self.log.info(f'[{robot}] 이미 도크 밖에 있음')
        else:
            if not self._lidar_off(robot):
                return False
            # 답을 놓쳤어도 도크에서 나온 상태면 성공으로 본다
            if self.route._action(robot, 'undock', Undock, Undock.Goal(), UNDOCK_TIME) is None and self.docked.get(robot) is not False:
                return False
        return self._lidar_ready(robot)

    def _go(self, robot):
        """도크 앞으로 가서 도킹한다."""
        wait_until(self, lambda: robot in self.docked, STATUS_WAIT, self.route.halt)
        x, y, yaw = self.route.homes[robot]
        for n in range(1, DOCK_TRY + 1):
            if self.docked.get(robot):
                self.log.info(f'[{robot}] 도크에 꽂혀 있음')
                return True
            # 도크 앞까지 와야 도킹한다. 멀리서 도킹하면 도크를 못 찾는다
            if not self.route.go(robot, x, y, yaw, '도크 앞 복귀'):
                return False
            # Nav2 설정에 따라 방향을 안 맞추고 도착할 수 있어 여기서 확인한다
            off = math.remainder(math.radians(yaw) - self.route.yaw.get(robot, math.radians(yaw)), 2 * math.pi)
            if abs(off) > FACE_DOCK:
                self.route._turn(robot, off, '도크 쪽')
            done = self.route._action(robot, 'dock', Dock, Dock.Goal(), DOCK_TIME, stop_text='도킹 답을 못 받았지만 꽂혀 있음',
                                      stop=lambda: bool(self.docked.get(robot)) and time.monotonic() - self.since[robot] > DOCKED_SURE)
            # 상태(dock_status)는 결과보다 늦게 온다. 결과가 꽂혔다고 하면 그대로 믿고, 아니면 상태가 바뀌는지 잠깐 더 본다
            if (done is not None and done.is_docked) or wait_until(self, lambda: self.docked.get(robot), DOCKED_SURE, self.route.halt):
                return True
            self.log.warning(f'[{robot}] 도킹 실패 {n}/{DOCK_TRY}')
        return False

    def _lidar_off(self, robot):
        """언도킹하면 로봇이 라이다를 스스로 켠다. 이미 켜져 있으면 라이다 노드가 죽으므로 먼저 끈다."""
        client = self.create_client(Empty, f'/{robot}/stop_motor')
        try:
            # 서비스가 보일 때까지 15초, 부른 뒤 답이 올 때까지 10초 기다린다. 둘 다 되어야 성공이다
            if wait_until(self, client.service_is_ready, 15.0) and wait_future(self, client.call_async(Empty.Request()), 10.0):
                self.log.info(f'[{robot}] 라이다 끔 (언도킹하면 자동으로 켜짐)')
                return True
        finally:
            self.destroy_client(client)
        self.log.error(f'[{robot}] 라이다 노드가 응답하지 않아 출발하지 않습니다. 로봇에서 turtlebot4.service 를 다시 켜세요.')
        return False

    def _lidar_ready(self, robot):
        """라이다 데이터가 들어올 때까지 기다린다. 없으면 위치를 알 수 없어 실패로 답한다."""
        got = rclpy.task.Future()               # 첫 데이터가 오면 완료되는 표시
        sub = self.create_subscription(LaserScan, f'/{robot}/scan', lambda m: got.done() or got.set_result(True), qos_profile_sensor_data)
        try:
            ok = wait_future(self, got, LIDAR_WAIT)
        finally:
            self.destroy_subscription(sub)      # 계속 받으면 와이파이만 차지한다
        if not ok:
            self.log.error(f'[{robot}] 라이다 데이터가 {LIDAR_WAIT:.0f}초 동안 없습니다.')
            return False
        self.log.info(f'[{robot}] 라이다 확인')
        self.route._wait(POSE_WAIT)             # 라이다가 꺼진 동안 움직였으므로 AMCL 이 위치를 다시 맞출 시간을 준다
        return True


def main(args=None):
    argv = sys.argv if args is None else args
    # NO: Ctrl+C 를 눌러도 하던 이동을 취소할 틈이 있게 rclpy 가 먼저 종료하지 않도록 한다
    rclpy.init(args=[*argv[:1], '--ros-args', '--params-file', str(CONFIG), '--', *argv[1:]], signal_handler_options=SignalHandlerOptions.NO)
    node = DockNode()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
