"""mission_manager 가 dock_node(swat_patrol)에 도킹과 언도킹을 시키는 부분. 한 대씩 차례로 한다."""
from functools import partial

from action_msgs.msg import GoalStatus
from irobot_create_msgs.action import Dock, Undock
from rclpy.action import ActionClient

LEAVE, GO = 'leave_dock', 'go_dock'
LIMIT = {LEAVE: 120., GO: 600.}     # 한 대의 제한 시간 s. 답을 놓쳤을 때도 이만큼 뒤에 다시 시킨다(이미 끝났으면 바로 성공으로 답한다)
TRIES = 2


class DockQueue:
    def __init__(self, node, robots):
        self.node, self.log = node, node.get_logger()
        self.client = {(r, n): ActionClient(node, k, f'/{r}/{n}') for r in robots for n, k in ((LEAVE, Undock), (GO, Dock))}
        self.kind = {LEAVE: Undock, GO: Dock}
        self.token, self.handle, self.active, self.left, self.failed = 0, None, None, [], []

    def available(self, name):
        """dock_node 가 켜져 있는지"""
        return all(c.server_is_ready() for (_, n), c in self.client.items() if n == name)

    def start(self, name, robots):
        self.cancel()
        self.name, self.left, self.failed, self.tries = name, list(robots), [], dict.fromkeys(robots, 0)

    def cancel(self):
        """하던 일을 멈춘다. 늦게 오는 답은 번호(token)가 달라 무시한다."""
        self.token += 1
        if self.handle is not None:
            self.handle.cancel_goal_async()
        self.handle, self.active, self.left = None, None, []

    def step(self, now):
        """자주 불러 준다. 모두 끝났으면 True. 못 한 로봇은 failed 에 남는다."""
        if self.active is not None:
            if now - self.since > LIMIT[self.name]:
                left = self.left
                robot = self.active
                self.cancel()
                self.left = left
                self._done(robot, False)
            return False
        if not self.left:
            return True
        self.active, self.since = self.left.pop(0), now
        self.token += 1
        self.log.info(f'[도킹][{self.active}] {self.name} 시킴')
        self.client[self.active, self.name].send_goal_async(self.kind[self.name].Goal()).add_done_callback(partial(self._sent, self.token, self.active))
        return False

    def _sent(self, token, robot, future):
        handle = future.result()
        if token != self.token:                     # 그사이 취소했다
            if handle.accepted:
                handle.cancel_goal_async()
        elif not handle.accepted:
            self._done(robot, False)
        else:
            self.handle = handle
            handle.get_result_async().add_done_callback(lambda f: token == self.token and self._done(robot, f.result().status == GoalStatus.STATUS_SUCCEEDED))

    def _done(self, robot, ok):
        self.active = self.handle = None
        self.log.info(f'[도킹][{robot}] {self.name} ' + ('끝남' if ok else '실패'))
        if not ok:
            self.tries[robot] += 1
            (self.left if self.tries[robot] < TRIES else self.failed).append(robot)     # 길이 막혔을 수 있으니 다른 로봇을 먼저 하고 다시 해 본다
