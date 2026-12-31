#!/usr/bin/env python3
import time

from action_msgs.msg import GoalStatus
from std_msgs.msg import Bool, String
from rclpy.executors import ExternalShutdownException
from irobot_create_msgs.action import Dock, Undock
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node


class MultiRobotDockCycle(Node):
    def __init__(self, node_name: str = 'multi_robot_dock_cycle') -> None:
        super().__init__(node_name)

        self.declare_parameter('robots', ['robot2', 'robot8'])
        self.declare_parameter('hold_sec', 3.0)
        self.declare_parameter('action_timeout_sec', 120.0)

        self.motion_clients = {}
        self.robots = list(self.get_parameter('robots').get_parameter_value().string_array_value)
        self.hold_sec = float(self.get_parameter('hold_sec').get_parameter_value().double_value)
        self.action_timeout_sec = float(
            self.get_parameter('action_timeout_sec').get_parameter_value().double_value
        )

    def motion_client(self, robot, action_name, action_type):
        path = f'/{robot}/{action_name}'
        if path not in self.motion_clients:
            self.motion_clients[path] = ActionClient(self, action_type, path)
        return self.motion_clients[path]

    def send_action(self, robot: str, action_name: str, action_type) -> bool:
        action_path = f'/{robot}/{action_name}'
        client = self.motion_client(robot, action_name, action_type)

        self.get_logger().info(f'[{robot}] {action_name} 액션 서버 대기 중 ({action_path})...')
        if not client.wait_for_server(timeout_sec=15.0):
            self.get_logger().error(f'[{robot}] {action_name} 액션 서버에 연결할 수 없습니다.')
            return False

        goal_msg = action_type.Goal()
        self.get_logger().info(f'[{robot}] {action_name} 골 전송')
        send_future = client.send_goal_async(goal_msg)
        rclpy.spin_until_future_complete(self, send_future, timeout_sec=15.0)

        goal_handle = send_future.result()
        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().error(f'[{robot}] {action_name} 골이 거부되었습니다.')
            return False

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(
            self, result_future, timeout_sec=self.action_timeout_sec
        )

        if not result_future.done():
            self.get_logger().error(f'[{robot}] {action_name} 타임아웃이 발생했습니다.')
            return False

        result_wrap = result_future.result()
        status = result_wrap.status if result_wrap is not None else -1
        if status == GoalStatus.STATUS_SUCCEEDED and result_wrap.result.is_docked == (action_name == 'dock'):
            self.get_logger().info(f'[{robot}] {action_name} 완료 (SUCCEEDED)')
            return True

        self.get_logger().error(f'[{robot}] {action_name} 실패 (status={status})')
        return False

    def run_cycle(self) -> bool:
        for idx, robot in enumerate(self.robots):
            if not self.send_action(robot, 'undock', Undock):
                return False

            if self.hold_sec > 0.0:
                self.get_logger().info(f'[{robot}] 도킹 전 {self.hold_sec:.1f}초 대기...')
                time.sleep(self.hold_sec)

            if not self.send_action(robot, 'dock', Dock):
                return False

            if idx < len(self.robots) - 1 and self.hold_sec > 0.0:
                self.get_logger().info(f'다음 로봇 전환 전 {self.hold_sec:.1f}초 대기...')
                time.sleep(self.hold_sec)

        self.get_logger().info('모든 로봇의 언독/도킹 시퀀스가 완료되었습니다.')
        return True


class CommandPatrol(MultiRobotDockCycle):
    """Receive Task Manager commands for the base in this node's namespace."""

    def __init__(self):
        super().__init__('patrol')
        self.robot = self.get_namespace().strip('/')
        if not self.robot:
            raise ValueError('patrol requires a robot namespace, e.g. /robot2')
        self.moves = {'dock': Dock, 'undock': Undock}
        self.active = None
        self.cycle = None
        self.results = {}
        self.output = self.create_publisher(String, 'task/result', 10)
        self.readiness = self.create_publisher(Bool, 'task/ready', 1)
        self.create_subscription(String, 'task/command', self.receive_command, 10)
        self.create_timer(0.5, self.publish_readiness)

    def publish_readiness(self):
        ready = self.active is None and all(
            self.motion_client(self.robot, move, kind).server_is_ready()
            for move, kind in self.moves.items())
        self.readiness.publish(Bool(data=ready))

    def reply(self, cycle, move, result):
        self.output.publish(String(data=f'{cycle} {move} {result}'))

    def receive_command(self, msg):
        fields = msg.data.split()
        if len(fields) != 2 or fields[1] not in self.moves:
            return
        cycle, move = fields
        if self.active == (cycle, move):
            return
        if cycle == self.cycle and move in self.results:
            self.reply(cycle, move, self.results[move])
            return
        if self.active or (move == 'dock' and
                           (cycle != self.cycle or self.results.get('undock') != 'done')):
            self.reply(cycle, move, 'failed')
            return
        if cycle != self.cycle:
            self.cycle = cycle
            self.results.clear()
        self.active = (cycle, move)

    def run_commands(self):
        while rclpy.ok():
            rclpy.spin_once(self)
            if self.active is None:
                continue
            cycle, move = self.active
            # send_action spins while waiting for feedback; call it outside a callback.
            try:
                ok = self.send_action(self.robot, move, self.moves[move])
            except (RuntimeError, ValueError) as error:
                self.get_logger().error(str(error))
                ok = False
            result = 'done' if ok else 'failed'
            self.results[move] = result
            self.active = None
            self.reply(cycle, move, result)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CommandPatrol()
    try:
        node.run_commands()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
