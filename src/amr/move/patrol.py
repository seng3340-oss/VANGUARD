#!/usr/bin/env python3
import sys
import time

from irobot_create_msgs.action import Dock, Undock
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node


class MultiRobotDockCycle(Node):
    def __init__(self) -> None:
        super().__init__('multi_robot_dock_cycle')

        self.declare_parameter('robots', ['robot2', 'robot8'])
        self.declare_parameter('hold_sec', 3.0)
        self.declare_parameter('action_timeout_sec', 120.0)

        self.robots = list(self.get_parameter('robots').get_parameter_value().string_array_value)
        self.hold_sec = float(self.get_parameter('hold_sec').get_parameter_value().double_value)
        self.action_timeout_sec = float(
            self.get_parameter('action_timeout_sec').get_parameter_value().double_value
        )

    def _send_action(self, robot: str, action_name: str, action_type) -> bool:
        action_path = f'/{robot}/{action_name}'
        client = ActionClient(self, action_type, action_path)

        self.get_logger().info(f'[{robot}] {action_name} 액션 서버 대기 중 ({action_path})...')
        if not client.wait_for_server(timeout_sec=15.0):
            self.get_logger().error(f'[{robot}] {action_name} 액션 서버에 연결할 수 없습니다.')
            client.destroy()
            return False

        goal_msg = action_type.Goal()
        self.get_logger().info(f'[{robot}] {action_name} 골 전송')
        send_future = client.send_goal_async(goal_msg)
        rclpy.spin_until_future_complete(self, send_future, timeout_sec=15.0)

        goal_handle = send_future.result()
        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().error(f'[{robot}] {action_name} 골이 거부되었습니다.')
            client.destroy()
            return False

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(
            self, result_future, timeout_sec=self.action_timeout_sec
        )

        if not result_future.done():
            self.get_logger().error(f'[{robot}] {action_name} 타임아웃이 발생했습니다.')
            client.destroy()
            return False

        result_wrap = result_future.result()
        status = result_wrap.status if result_wrap is not None else -1
        # action_msgs/msg/GoalStatus.STATUS_SUCCEEDED == 4
        if status == 4:
            self.get_logger().info(f'[{robot}] {action_name} 완료 (SUCCEEDED)')
            client.destroy()
            return True

        self.get_logger().error(f'[{robot}] {action_name} 실패 (status={status})')
        client.destroy()
        return False

    def run_cycle(self) -> bool:
        for idx, robot in enumerate(self.robots):
            if not self._send_action(robot, 'undock', Undock):
                return False

            if self.hold_sec > 0.0:
                self.get_logger().info(f'[{robot}] 도킹 전 {self.hold_sec:.1f}초 대기...')
                time.sleep(self.hold_sec)

            if not self._send_action(robot, 'dock', Dock):
                return False

            if idx < len(self.robots) - 1 and self.hold_sec > 0.0:
                self.get_logger().info(f'다음 로봇 전환 전 {self.hold_sec:.1f}초 대기...')
                time.sleep(self.hold_sec)

        self.get_logger().info('모든 로봇의 언독/도킹 시퀀스가 완료되었습니다.')
        return True


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MultiRobotDockCycle()
    ok = False
    try:
        ok = node.run_cycle()
    except KeyboardInterrupt:
        node.get_logger().warn('사용자에 의해 중단되었습니다.')
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()