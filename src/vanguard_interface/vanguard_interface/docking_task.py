"""Two-base docking coordinator and an isolated synthetic-camera simulation."""
from functools import partial
from time import monotonic
from uuid import uuid4

import rclpy
from irobot_create_msgs.msg import DockStatus
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Bool, Empty, String

from .cam_sub import subscribe_detection
from .cctv_protocol import TRACKING

ROBOTS = ('robot2', 'robot8')
MOVES = ('undock', 'dock')


class DockCycle:
    """Shared command/result state machine for the equipment test and in-memory bases."""

    def __init__(self, timeout, send, publish_status):
        self.timeout = timeout
        self.send = send
        self.publish_status = publish_status
        self.phase = 'idle'
        self.cycle = ''
        self.deadline = 0.0
        self.done = set()
        self.docked = {}

    def status(self, robot, is_docked):
        self.docked[robot] = (is_docked, monotonic())

    def both(self, docked):
        return all(r in self.docked and self.docked[r][0] == docked
                   and monotonic() - self.docked[r][1] < 5 for r in ROBOTS)

    def report(self, state):
        self.publish_status(f'{self.cycle} {state}')

    def begin(self):
        self.cycle = uuid4().hex
        self.command('undock')

    def command(self, move):
        self.phase = move
        self.done.clear()
        self.deadline = monotonic() + self.timeout
        self.report(move)
        for robot in ROBOTS:
            self.send(robot, f'{self.cycle} {move}')

    def result(self, robot, data):
        fields = data.split()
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
        if self.phase in MOVES:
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


class TaskManager(Node):
    def __init__(self):
        super().__init__('task_manager')
        self.handled_situations = set()
        timeout = self.declare_parameter('motion_timeout_sec', 150.0).value
        if timeout <= 0:
            raise ValueError('motion_timeout_sec must be positive')
        self.commands = {}
        self.camera_active = None
        self.patrol_ready = {}
        self.events = self.create_publisher(String, 'task/status', 10)
        self.job = DockCycle(timeout, self.send_command, self.report)
        for robot in ROBOTS:
            self.commands[robot] = self.create_publisher(String, f'{robot}/task/command', 10)
            self.create_subscription(String, f'{robot}/task/result', partial(self.result, robot), 10)
            self.create_subscription(Bool, f'{robot}/task/ready', partial(self.readiness, robot), 1)
            self.create_subscription(DockStatus, f'{robot}/dock_status',
                                     partial(self.status, robot), qos_profile_sensor_data)
        subscribe_detection(self, on_detection=self.camera_status)
        self.create_subscription(Empty, 'equipment_test/start', self.start_test, 10)
        self.create_timer(0.1, self.job.tick)

    def send_command(self, robot, data):
        self.commands[robot].publish(String(data=data))

    def report(self, message):
        self.events.publish(String(data=message))
        self.get_logger().info(message)

    def camera_status(self, snapshot):
        active = bool(snapshot['tracks'])
        if active != self.camera_active:
            self.camera_active = active
            self.get_logger().info(f'CCTV session active={active}')
        if self.job.phase != 'idle':
            return
        # The docking cycle only consumes the event ID. Commands carry no target or pose.
        situations = {t['situation_id'] for t in snapshot['tracks'] if t['tracking_state'] == TRACKING}
        if situations.difference(self.handled_situations) and self.bases_ready():
            self.handled_situations.update(situations)
            self.get_logger().info(f'/cam/detect started a docking cycle: {sorted(situations)}')
            self.job.begin()

    def readiness(self, robot, msg):
        self.patrol_ready[robot] = monotonic() if msg.data else float('-inf')

    def status(self, robot, msg):
        self.job.status(robot, msg.is_docked)

    def result(self, robot, msg):
        self.job.result(robot, msg.data)

    def bases_ready(self):
        ready = all(monotonic() - self.patrol_ready.get(r, float('-inf')) < 2
                    and self.commands[r].get_subscription_count() for r in ROBOTS)
        return ready and self.job.both(True)

    def start_test(self, _):
        if self.job.phase != 'idle':
            return
        if not self.bases_ready():
            self.get_logger().warning('Test did not start: check dock status and both patrol nodes and their action servers')
            return
        self.job.begin()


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


def simulate_fake_cycle(slower='robot8', *, record_api=None, preview=False):
    """Exercise TaskManager and two installed patrol executables on private ROS endpoints."""
    import json
    import os
    import signal
    import subprocess
    from contextlib import ExitStack
    from pathlib import Path

    from ament_index_python.packages import get_package_prefix
    from detecting.node import Detecting
    from irobot_create_msgs.action import Dock, Undock
    from rclpy.action import ActionServer
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.task import Future

    if slower not in ROBOTS:
        raise ValueError('unknown simulated base')
    for key in ('ROS_DISCOVERY_SERVER', 'ROS_STATIC_PEERS', 'ROS_LOCALHOST_ONLY', 'ROS_SUPER_CLIENT'):
        os.environ.pop(key, None)
    os.environ.update(ROS_DOMAIN_ID='99', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    namespace = '/docking_sim_' + uuid4().hex
    args = ['--ros-args', '-r', '__ns:=' + namespace, '-p', 'mode:=fake', '-p', 'interface:=json']
    for topic in ('/cam/detect', '/cam1/rgb/compressed', '/detecting/end_situation',
                  '/detecting/end_situation/response', '/rosout'):
        args.extend(['-r', f'{topic}:={namespace}{topic}'])

    if record_api:
        args.extend(['-p', 'task_only:=true', '-p', 'api_url:=' + record_api])
    patrol = Path(get_package_prefix('vanguard_amr')) / 'lib/vanguard_amr/patrol'
    processes = []
    docked = dict.fromkeys(ROBOTS, True)
    received = {}
    samples = 0
    frames = 0
    situation_id = None

    def stop(process):
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=4)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()

    def record(topic, payload):
        stamp = monotonic()
        received.setdefault(topic, []).append((stamp, payload))
        print(f'TOPIC {stamp:.6f} {topic} {payload}', flush=True)

    def observe(topic, message):
        record(topic, message.data)

    def detect(snapshot):
        nonlocal samples, situation_id
        for track in snapshot['tracks']:
            if track['tracking_state'] != TRACKING:
                continue
            situation_id = track['situation_id']
            samples += 1
            if samples == 1:
                record('cam/detect', 'TRACKING')
            break

    def values(topic):
        return [v for _, v in received.get(topic, ())]

    def spin_until(predicate, timeout):
        deadline = monotonic() + timeout
        while not predicate():
            if monotonic() >= deadline or any(p.poll() is not None for p in processes):
                raise RuntimeError(f'Simulation stopped: {manager.job.phase=}, {received=}')
            executor.spin_once(timeout_sec=0.05)

    # An async virtual base lets the other patrol finish while this goal is pending.
    def motion(robot, move, action_type):
        async def execute(goal):
            record(f'{robot}/action_goal', move)
            if docked[robot] != (move == 'undock'):
                goal.abort()
                return action_type.Result(is_docked=docked[robot])
            finished = Future()
            def finish():
                timer.cancel()
                finished.set_result(True)
            delay = 1.0 if move == 'undock' and robot == slower else 0.15
            timer = probe.create_timer(delay, finish)
            try:
                await finished
            finally:
                probe.destroy_timer(timer)
            docked[robot] = move == 'dock'
            publish_sensors()
            goal.succeed()
            return action_type.Result(is_docked=docked[robot])
        return execute

    with ExitStack() as cleanup:
        rclpy.init(args=args)
        cleanup.callback(rclpy.try_shutdown)
        camera = Detecting()
        cleanup.callback(camera.destroy_node)
        cleanup.callback(camera.close)
        manager = TaskManager()
        cleanup.callback(manager.destroy_node)
        probe = Node('virtual_bases_and_topic_probe')
        cleanup.callback(probe.destroy_node)
        executor = SingleThreadedExecutor()
        cleanup.callback(executor.shutdown)
        executor.add_node(manager)
        executor.add_node(probe)
        if record_api:
            from .events import EventsNode
            recorder = EventsNode()
            cleanup.callback(recorder.destroy_node)
            cleanup.callback(recorder.close)
            executor.add_node(recorder)
        if preview:
            import cv2
            import numpy as np
            from .cam_sub import subscribe_webcam
            title = 'VANGUARD | Synthetic CCTV'
            cv2.namedWindow(title, cv2.WINDOW_NORMAL)
            cv2.resizeWindow(title, 540, 405)
            cv2.moveWindow(title, 15, 35)
            cleanup.callback(cv2.destroyAllWindows)

            def show_frame(message):
                nonlocal frames
                frame = cv2.imdecode(np.frombuffer(message.data, dtype=np.uint8), cv2.IMREAD_COLOR)
                if frame is None:
                    return
                cv2.imshow(title, frame)
                cv2.waitKey(1)
                frames += 1

            subscribe_webcam(probe, 'cam1', on_image=show_frame)
        subscribe_detection(probe, on_detection=detect)
        probe.create_subscription(Empty, 'equipment_test/start',
                                  lambda msg: record('equipment_test/start', 'received'), 10)
        probe.create_subscription(String, 'task/status', partial(observe, 'task/status'), 10)
        sensors = {}
        def publish_sensors():
            for robot, pub in sensors.items():
                pub.publish(DockStatus(is_docked=docked[robot]))

        for robot in ROBOTS:
            sensors[robot] = probe.create_publisher(DockStatus, f'{robot}/dock_status', qos_profile_sensor_data)
            for suffix in ('task/command', 'task/result'):
                topic = f'{robot}/{suffix}'
                probe.create_subscription(String, topic, partial(observe, topic), 10)
            for move, action_type in [('dock', Dock), ('undock', Undock)]:
                server = ActionServer(probe, action_type, f'{robot}/{move}', motion(robot, move, action_type))
                cleanup.callback(server.destroy)
            process = subprocess.Popen([str(patrol), '--ros-args', '-r', f'__ns:={namespace}/{robot}',
                                        '-r', f'/rosout:={namespace}/rosout'])
            processes.append(process)
            cleanup.callback(stop, process)
        probe.create_timer(0.1, publish_sensors)

        def discovered():
            return (manager.bases_ready() and camera.detect_pub.get_subscription_count() == 2 + int(bool(record_api))
                    and all(manager.commands[r].get_subscription_count() == 2 + int(bool(record_api))
                            and probe.count_publishers(f'{r}/task/result') == 1 for r in ROBOTS))
        spin_until(discovered, 25)
        if received or probe.count_publishers('equipment_test/start'):
            raise RuntimeError('Unexpected traffic before synthetic detection')
        # Spin the camera only once the independent probe can see the complete exchange.
        executor.add_node(camera)
        spin_until(lambda: any(v.endswith(' both_docked') for v in values('task/status'))
                   and all(len(values(f'{r}/task/result')) >= 2 for r in ROBOTS), 35)
        # Keep the same situation on the wire past completion to check deduplication.
        samples_at_end = samples
        spin_until(lambda: samples >= samples_at_end + 5, 5)
        states = ['undock', 'holding', 'dock', 'both_docked']
        cycle = manager.job.cycle
        if (values('equipment_test/start') or probe.count_publishers('equipment_test/start')
                or values('task/status') != [f'{cycle} {state}' for state in states]):
            raise RuntimeError(f'Unexpected start or state sequence: {received}')
        for robot in ROBOTS:
            cmd = received[f'{robot}/task/command']
            res = received[f'{robot}/task/result']
            if (values(f'{robot}/action_goal') != list(MOVES)
                    or values(f'{robot}/task/command') != [f'{cycle} {m}' for m in MOVES]
                    or values(f'{robot}/task/result') != [f'{cycle} {m} done' for m in MOVES]
                    or not (cmd[0][0] < res[0][0] < cmd[1][0] < res[1][0])):
                raise RuntimeError(f'Unexpected patrol exchange for {robot}: {cmd}, {res}')
        completed = {r: received[f'{r}/task/result'][0][0] for r in ROBOTS}
        last = max(completed, key=completed.get)
        gap = min(received[f'{r}/task/command'][1][0] for r in ROBOTS) - completed[last]
        if last != slower or gap < 15 or not all(docked.values()):
            raise RuntimeError(f'Unexpected last base, hold or final sensor state: {last}, {gap}, {docked}')
        if preview and not frames:
            raise RuntimeError('No synthetic CCTV frames displayed')
        # Close the synthetic CCTV session after both bases have returned.
        from .task_client import END_SITUATION_REQUEST_TOPIC, END_SITUATION_RESPONSE_TOPIC
        replies = []
        probe.create_subscription(String, END_SITUATION_RESPONSE_TOPIC,
                                  lambda msg: replies.append(json.loads(msg.data)), 10)
        end = probe.create_publisher(String, END_SITUATION_REQUEST_TOPIC, 10)
        spin_until(lambda: end.get_subscription_count() >= 1 + int(bool(record_api))
                   and camera.end_response.get_subscription_count() >= 1 + int(bool(record_api)), 5)
        request_id = str(uuid4())
        end.publish(String(data=json.dumps(dict(request_id=request_id, situation_id=situation_id))))
        spin_until(lambda: any(r.get('request_id') == request_id and r.get('success') is True for r in replies)
                   and manager.camera_active is False, 6)
        print('PASS ' + json.dumps(dict(cycle=cycle, samples=samples, start_messages=0, namespace=namespace, frames=frames,
                                        situation_ended=True,
                                        last_undocked=last, hold_seconds=gap, both_docked=True)), flush=True)


if __name__ == '__main__':
    import argparse
    parser = argparse.ArgumentParser(description=simulate_fake_cycle.__doc__)
    parser.add_argument('--simulate', '--simulate-patrol', action='store_true', required=True)
    parser.add_argument('--slower', choices=ROBOTS, default='robot8', help='Virtual base that finishes undocking last')
    parser.add_argument('--record-api', help='Local event ingestion URL for this simulation')
    parser.add_argument('--preview', action='store_true', help='Display the synthetic camera frames')
    options = parser.parse_args()
    simulate_fake_cycle(options.slower, record_api=options.record_api, preview=options.preview)
