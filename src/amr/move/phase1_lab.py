"""One isolated ROS cycle with the CCTV fake source and two simulated Create 3 bases."""
import json
import multiprocessing
import os
import time
from functools import partial
from uuid import uuid4

import rclpy
from detecting.node import Detecting
from irobot_create_msgs.action import Dock, Undock
from rclpy.action import ActionServer
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from vanguard_interface.cam_sub import subscribe_detection
from vanguard_interface.task_client import EndSituationClient

from patrol import MultiRobotDockCycle

ROBOTS = ('robot2', 'robot8')
HOLD_SEC = 15.0


def init_lab(scope):
    # Each invocation owns its camera stream, session and simulated action servers.
    topics = ('/cam/detect', '/cam1/rgb/compressed', '/detecting/end_situation',
              '/detecting/end_situation/response')
    args = ['--ros-args']
    for topic in topics:
        args.extend(['-r', f'{topic}:=/{scope}{topic}'])
    rclpy.init(args=args)


def run_robot(scope, name, peer):
    init_lab(scope)
    # Reuse the AMR team's per-robot action client, outside subscription callbacks.
    node = MultiRobotDockCycle(node_name=f'phase1_{name}')
    try:
        deadline = time.monotonic() + 65
        situation = None
        peer_ready = {}
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        output = node.create_publisher(String, f'/{scope}/{name}/undocked', qos)

        def receive(snapshot):
            nonlocal situation
            if situation is None and snapshot['tracks']:
                situation = snapshot['tracks'][0]['situation_id']

        def peer_update(msg):
            report = json.loads(msg.data)
            peer_ready[report['situation_id']] = report['completed_at']

        subscribe_detection(node, on_detection=receive)
        node.create_subscription(String, f'/{scope}/{peer}/undocked', peer_update, qos)
        end_client = EndSituationClient(node) if name == ROBOTS[0] else None

        def wait_until(predicate):
            while not predicate():
                if time.monotonic() >= deadline:
                    raise TimeoutError(f'{name}: cycle timed out')
                rclpy.spin_once(node, timeout_sec=0.05)

        wait_until(lambda: situation is not None)
        endpoint = f'{scope}/{name}'
        if not node.send_action(endpoint, 'undock', Undock):
            raise RuntimeError(f'{name}: undock failed')
        completed_at = time.monotonic()
        output.publish(String(data=json.dumps({
            'situation_id': situation, 'completed_at': completed_at,
        })))
        wait_until(lambda: situation in peer_ready)
        # Both clients run on this host, so their monotonic timestamps share a clock.
        dock_at = max(completed_at, peer_ready[situation]) + HOLD_SEC
        wait_until(lambda: time.monotonic() >= dock_at)
        pending = end_client.request_end(situation) if end_client else None
        if not node.send_action(endpoint, 'dock', Dock):
            raise RuntimeError(f'{name}: dock failed')
        if pending:
            wait_until(pending.future.done)
            response = pending.future.result()
            if not response['success']:
                raise RuntimeError(response['message'])
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


class LabBases(Node):
    """Two initially docked bases; record accepted transitions to verify the cycle."""

    def __init__(self, scope):
        super().__init__('phase1_lab_bases')
        self.docked = dict.fromkeys(ROBOTS, True)
        self.transitions = {name: [] for name in ROBOTS}
        self.servers = []
        for name in ROBOTS:
            for move, action in [('dock', Dock), ('undock', Undock)]:
                self.servers.append(ActionServer(
                    self, action, f'/{scope}/{name}/{move}',
                    partial(self.execute_move, name, move, action)))

    def execute_move(self, name, move, action, goal):
        target = move == 'dock'
        if self.docked[name] == target:
            goal.abort()
        else:
            self.docked[name] = target
            self.transitions[name].append((move, time.monotonic()))
            goal.succeed()
        return action.Result(is_docked=self.docked[name])

    def verify(self):
        for name, transitions in self.transitions.items():
            if [move for move, _ in transitions] != ['undock', 'dock']:
                raise RuntimeError(f'{name}: unexpected transitions {transitions}')
        last_undock = max(events[0][1] for events in self.transitions.values())
        first_dock = min(events[1][1] for events in self.transitions.values())
        elapsed = first_dock - last_undock
        if elapsed < HOLD_SEC:
            raise RuntimeError(f'dock started early: {elapsed:.3f}s')
        self.get_logger().info(f'PASS: both docked; common hold {elapsed:.3f}s')


def main():
    # The operator shell may point at a fleet discovery server.
    for variable in ('ROS_DISCOVERY_SERVER', 'ROS_STATIC_PEERS', 'ROS_LOCALHOST_ONLY'):
        os.environ.pop(variable, None)
    os.environ.update(ROS_DOMAIN_ID='99', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    scope = f'phase1_lab_{uuid4().hex}'
    init_lab(scope)
    camera = Detecting()  # package defaults: fake source, JSON topics
    bases = LabBases(scope)
    executor = SingleThreadedExecutor()
    executor.add_node(bases)
    executor.add_node(camera)
    children = []
    try:
        context = multiprocessing.get_context('spawn')
        for name, peer in (ROBOTS, ROBOTS[::-1]):
            process = context.Process(target=run_robot, args=(scope, name, peer))
            process.start()
            children.append(process)
        deadline = time.monotonic() + 75
        while any(p.is_alive() for p in children):
            if any(p.exitcode not in (None, 0) for p in children):
                raise RuntimeError('AMR client failed')
            if time.monotonic() >= deadline:
                raise TimeoutError('lab cycle timed out')
            executor.spin_once(timeout_sec=0.05)
        if any(p.exitcode != 0 for p in children):
            raise RuntimeError('AMR client failed')
        bases.verify()
    finally:
        for process in children:
            if process.is_alive():
                process.terminate()
            process.join()
        executor.shutdown()
        camera.close()
        camera.destroy_node()
        bases.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
