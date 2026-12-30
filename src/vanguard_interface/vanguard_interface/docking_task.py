"""ROS nodes for a two-base, operator-started docking equipment test."""
from functools import partial
from time import monotonic
from uuid import uuid4

import rclpy
from action_msgs.msg import GoalStatus
from irobot_create_msgs.action import Dock, Undock
from irobot_create_msgs.msg import DockStatus
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Empty, String

from .cam_sub import subscribe_detection

ROBOTS = ('robot2', 'robot8')
ACTIONS = {'undock': Undock, 'dock': Dock}


class TaskManager(Node):
    def __init__(self):
        super().__init__('task_manager')
        self.timeout = self.declare_parameter('motion_timeout_sec', 150.0).value
        if self.timeout <= 0:
            raise ValueError('motion_timeout_sec must be positive')
        self.phase = 'idle'
        self.cycle = ''
        self.deadline = 0.0
        self.done = set()
        self.docked = {}
        self.commands = {}
        self.camera_active = None
        self.events = self.create_publisher(String, 'task/status', 10)
        for robot in ROBOTS:
            self.commands[robot] = self.create_publisher(String, f'{robot}/task/command', 10)
            self.create_subscription(String, f'{robot}/task/result', partial(self.result, robot), 10)
            self.create_subscription(DockStatus, f'{robot}/dock_status',
                                     partial(self.status, robot), qos_profile_sensor_data)
        subscribe_detection(self, on_detection=self.camera_status)
        self.create_subscription(Empty, 'equipment_test/start', self.start_test, 10)
        self.create_timer(0.1, self.tick)

    def camera_status(self, snapshot):
        active = bool(snapshot['tracks'])
        if active != self.camera_active:
            self.camera_active = active
            self.get_logger().info(f'CCTV session active={active}')

    def status(self, robot, msg):
        self.docked[robot] = (msg.is_docked, monotonic())

    def both(self, docked):
        return all(r in self.docked and self.docked[r][0] == docked
                   and monotonic() - self.docked[r][1] < 5 for r in ROBOTS)

    def report(self, state):
        message = f'{self.cycle} {state}'
        self.events.publish(String(data=message))
        self.get_logger().info(message)

    def start_test(self, _):
        if self.phase != 'idle':
            return
        if not self.both(True) or not all(p.get_subscription_count() for p in self.commands.values()):
            self.get_logger().warning('Test did not start: check dock status and both AMR adapters')
            return
        self.cycle = uuid4().hex
        self.command('undock')

    def command(self, move):
        self.phase = move
        self.done.clear()
        self.deadline = monotonic() + self.timeout
        self.report(move)
        for pub in self.commands.values():
            pub.publish(String(data=f'{self.cycle} {move}'))

    def result(self, robot, msg):
        fields = msg.data.split()
        if len(fields) != 3 or fields[:2] != [self.cycle, self.phase]:
            return
        if fields[2] == 'done':
            self.done.add(robot)
        elif fields[2] == 'failed':
            self.fault(f'{robot} failed')

    def fault(self, detail):
        self.report(f'fault {self.phase} {detail}')
        self.phase = 'fault'

    def tick(self):
        if self.phase in ACTIONS:
            if len(self.done) == len(ROBOTS) and self.both(self.phase == 'dock'):
                if self.phase == 'undock':
                    self.phase = 'holding'
                    self.deadline = monotonic() + 15
                    self.report('holding')
                else:
                    self.report('both_docked')
                    self.phase = 'idle'
            elif monotonic() >= self.deadline:
                self.fault(f'timeout; successful replies={sorted(self.done)}')
        elif self.phase == 'holding' and monotonic() >= self.deadline:
            self.command('dock')


class DockAdapter(Node):
    def __init__(self):
        super().__init__('dock_adapter')
        self.motion = {move: ActionClient(self, action, move) for move, action in ACTIONS.items()}
        self.output = self.create_publisher(String, 'task/result', 10)
        self.create_subscription(String, 'task/command', self.command, 10)
        self.active = None
        self.last_cycle = None
        self.results = {}

    def reply(self, key, result):
        self.output.publish(String(data=f'{key[0]} {key[1]} {result}'))

    def command(self, msg):
        fields = msg.data.split()
        if len(fields) != 2 or fields[1] not in ACTIONS:
            return
        key = tuple(fields)
        cycle, move = key
        if self.active == key:
            return
        if cycle == self.last_cycle and move in self.results:
            self.reply(key, self.results[move])
            return
        if self.active or not self.motion[move].server_is_ready():
            self.reply(key, 'failed')
            return
        if move == 'dock' and (cycle != self.last_cycle or self.results.get('undock') != 'done'):
            self.reply(key, 'failed')
            return
        if cycle != self.last_cycle:
            self.last_cycle = cycle
            self.results.clear()
        self.active = key
        try:
            self.motion[move].send_goal_async(ACTIONS[move].Goal()).add_done_callback(self.accepted)
        except Exception as error:
            self.failed(error)

    def accepted(self, future):
        try:
            goal = future.result()
            if goal.accepted:
                goal.get_result_async().add_done_callback(self.completed)
            else:
                self.finish('failed')
        except Exception as error:
            self.failed(error)

    def completed(self, future):
        try:
            response = future.result()
            ok = (response.status == GoalStatus.STATUS_SUCCEEDED
                  and response.result.is_docked == (self.active[1] == 'dock'))
            self.finish('done' if ok else 'failed')
        except Exception as error:
            self.failed(error)

    def failed(self, error):
        self.get_logger().error(str(error))
        self.finish('failed')

    def finish(self, result):
        key = self.active
        self.active = None
        self.results[key[1]] = result
        self.reply(key, result)


def run(node_cls):
    rclpy.init()
    node = node_cls()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def task_main():
    run(TaskManager)


def adapter_main():
    run(DockAdapter)
