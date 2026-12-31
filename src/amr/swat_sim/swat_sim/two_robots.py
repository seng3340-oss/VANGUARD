"""시험용 가상 TurtleBot 4 두 대와 더미 탐지기 (리뷰 대상 아님). 물리 엔진 없이 cmd_vel 로 움직인다.

각 로봇: scan, odom, tf, camera_info 발행. detections 는 카메라 시야에 대상이 들어오면 발행하는 더미 데이터.
/swat_sim/truth 로 실제 위치와 부딪힌 횟수를 내보낸다(시험 채점용).
"""
import json
import math
import sys

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, LaserScan
from std_msgs.msg import String
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from swat_interfaces.msg import Detection, MissionState
from swat_interfaces.ros import json_publisher, json_subscription
from .worlds import WORLDS

RADIUS = .17
# 라이다 높이에서 보이는 터틀봇4: 기둥 네 개와 라이다 상자 (base_link 기준 x, y, 반지름)
PARTS = [(.031, .114, .010), (.031, -.114, .010), (-.076, .091, .010), (-.076, -.091, .010), (-.04, 0., .045)]
LIDAR = (-.04, 0., .193, math.pi / 2)
HFOV = math.radians(65)


class Body:
    def __init__(self, node, name, start, placed, seed):
        self.n, self.name, self.start = node, name, start       # start: yaml 의 출발 자세
        self.x, self.y, self.th = placed                        # placed: 실제로 놓인 자세(조금 어긋남)
        self.placed, self.o = placed, [0., 0., 0.]
        self.v = self.w = self.cv = self.cw = self.path = 0.
        self.t_cmd, self.hits, self.touch = -9., 0, False
        self.g = np.random.default_rng(seed)
        pub = lambda t, k, q=qos_profile_sensor_data: node.create_publisher(t, f'/{name}/{k}', q)
        self.scan, self.odom, self.cam, self.det = pub(LaserScan, 'scan'), pub(Odometry, 'odom'), pub(CameraInfo, 'oakd/rgb/camera_info'), json_publisher(node, Detection, f'/{name}/detections', 10)
        remap = Node(f'{name}_tf', namespace=name, cli_args=['--ros-args', '-r', '/tf:=tf', '-r', '/tf_static:=tf_static'], use_global_arguments=False)
        self.keep, self.tfb, self.tfs = remap, TransformBroadcaster(remap), StaticTransformBroadcaster(remap)
        node.create_subscription(TwistStamped, f'/{name}/cmd_vel', self.on_cmd, 10)
        self.tfs.sendTransform([node.frame('base_link', 'rplidar_link', *LIDAR[:3], (0., 0., math.sin(LIDAR[3] / 2), math.cos(LIDAR[3] / 2)))])

    def on_cmd(self, m):
        self.cv, self.cw, self.t_cmd = m.twist.linear.x, m.twist.angular.z, self.n.t


class TwoRobots(Node):
    def __init__(self):
        super().__init__('two_robots')
        self.rate = self.declare_parameter('rate', 1.).value
        self.see_partner = self.declare_parameter('see_partner', True).value
        convoy = self.declare_parameter('convoy', False).value       # SLAM 만 따로 시험할 때: 두 대가 복도를 나란히 간다
        self.map_is_site = self.declare_parameter('map_is_site', True).value        # 기존 맵 판이면 로봇의 map 이 곧 현장 좌표
        self.taped = self.declare_parameter('taped', False).value                   # 투명 박스에 띠 테이프를 둘러 라이다에 보이게 함
        self.world = WORLDS[self.declare_parameter('world', 'temp').value]          # temp 임시 공항 맵, demo 실제 시연장
        self.wall_error = self.declare_parameter('wall_error', 0.).value            # 실제 벽이 맵과 어긋난 정도 m (demo 만)
        self.t, self.k, self.dt = 1., 0, .02
        self.floor, self.event = self.world.floor(wall_error=self.wall_error), False
        json_subscription(self, MissionState, '/swat/mission_state', self.on_mission, 10)
        self.clock = self.create_publisher(Clock, '/clock', 10)
        self.truth = self.create_publisher(String, '/swat_sim/truth', 10)
        self.r = [Body(self, f'robot{i + 1}', self.world.start[i], self.world.placed[i], i + 1) for i in range(2)]
        if convoy:
            for b, p in zip(self.r, ((9.8, 1.5, math.pi), (11., 1.5, math.pi))):
                b.start = b.placed = p
                b.x, b.y, b.th = p
        self.g = np.random.default_rng(3)
        self.create_timer(self.dt / self.rate, self.tick, clock=rclpy.clock.Clock(clock_type=rclpy.clock.ClockType.STEADY_TIME))

    def on_mission(self, m):
        """테러 상황이 선포되면 물건을 놓는다."""
        if m.mode >= 2 and not self.event:
            self.event, self.floor = True, self.world.floor(True, self.taped, self.wall_error)
            self.get_logger().info('[시험] 사건 발생: 기존 맵에 없던 물건 %d개를 놓음' % len(self.world.targets))

    def stamp(self):
        return rclpy.time.Time(nanoseconds=int(self.t * 1e9)).to_msg()

    def frame(self, a, b, x, y, z, q):
        t = TransformStamped()
        t.header.stamp, t.header.frame_id, t.child_frame_id = self.stamp(), a, b
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = float(x), float(y), float(z)
        t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w = map(float, q)
        return t

    def tick(self):
        self.t, self.k = self.t + self.dt, self.k + 1
        self.clock.publish(Clock(clock=self.stamp()))
        for b, other in ((self.r[0], self.r[1]), (self.r[1], self.r[0])):
            self.move(b, other)
            if self.k % 7 == (0 if b is self.r[0] else 3):
                self.send_scan(b, other)
            if self.k % 5 == 0:
                c = CameraInfo(width=640, height=480)
                c.header.stamp, c.header.frame_id, c.k = self.stamp(), 'oakd_rgb_camera_optical_frame', [500., 0., 320., 0., 500., 240., 0., 0., 1.]
                b.cam.publish(c)
            if self.k % 15 == 0:
                self.detect(b)
        if self.k % 25 == 0:
            self.truth.publish(String(data=json.dumps(dict(t=round(self.t - 1, 2), robots={b.name: [round(b.x, 3), round(b.y, 3), round(b.th, 3), b.hits, round(b.path, 2)] for b in self.r}))))

    def move(self, b, other):
        dt = self.dt
        cv, cw = (b.cv, b.cw) if self.t - b.t_cmd < .5 else (0., 0.)
        b.v += np.clip(np.clip(cv, -.31, .31) - b.v, -.9 * dt, .9 * dt)
        b.w += np.clip(np.clip(cw, -1.9, 1.9) - b.w, -7.7 * dt, 7.7 * dt)
        b.th += b.w * dt
        nx, ny = b.x + b.v * math.cos(b.th) * dt, b.y + b.v * math.sin(b.th) * dt
        apart = math.hypot(nx - other.x, ny - other.y)
        if self.floor.solid_body.clearance(nx, ny, RADIUS) and (apart > 2 * RADIUS or apart > math.hypot(b.x - other.x, b.y - other.y)):
            b.path += abs(b.v) * dt
            b.x, b.y, b.touch = nx, ny, False
        elif abs(b.v) > .02:
            b.hits += not b.touch
            b.v, b.touch = 0., True
        ov, ow = b.v * (1 + b.g.normal(.01, .05)), b.w * (1 + b.g.normal(.01, .05))
        b.o[2] += ow * dt
        b.o[0] += ov * math.cos(b.o[2]) * dt
        b.o[1] += ov * math.sin(b.o[2]) * dt
        q = (0., 0., math.sin(b.o[2] / 2), math.cos(b.o[2] / 2))
        b.tfb.sendTransform(self.frame('odom', 'base_link', b.o[0], b.o[1], 0., q))
        if self.k % 2 == 0:
            m = Odometry()
            m.header.stamp, m.header.frame_id, m.child_frame_id = self.stamp(), 'odom', 'base_link'
            m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.orientation.z, m.pose.pose.orientation.w = b.o[0], b.o[1], q[2], q[3]
            m.twist.twist.linear.x, m.twist.twist.angular.z = float(ov), float(ow)
            b.odom.publish(m)

    def send_scan(self, b, other):
        n = 540
        a = np.linspace(-math.pi, math.pi, n, endpoint=False)
        x, y = b.x + math.cos(b.th) * LIDAR[0], b.y + math.sin(b.th) * LIDAR[0]
        w = b.th + LIDAR[3] + a
        d = self.floor.scan(x, y, w, 12.)
        for px, py, size in PARTS if self.see_partner else ():   # 짝 로봇도 라이다에 보인다
            dx = other.x + math.cos(other.th) * px - math.sin(other.th) * py - x
            dy = other.y + math.sin(other.th) * px + math.cos(other.th) * py - y
            along, side = dx * np.cos(w) + dy * np.sin(w), -dx * np.sin(w) + dy * np.cos(w)
            hit = (along > 0) & (abs(side) < size)
            d = np.where(hit, np.minimum(d, along - np.sqrt(np.maximum(size ** 2 - side ** 2, 0))), d)
        d = np.where(np.isfinite(d), d * (1 + b.g.normal(0, .006, n)) + b.g.normal(0, .004, n), np.inf)
        m = LaserScan(angle_min=-math.pi, angle_max=math.pi - 2 * math.pi / n, angle_increment=2 * math.pi / n, range_min=.15, range_max=12.)
        m.header.stamp, m.header.frame_id, m.ranges = self.stamp(), 'rplidar_link', d.astype(np.float32).tolist()
        b.scan.publish(m)

    def detect(self, b):
        """더미 탐지: 3 m(투명 박스는 1.6 m) 안, 시야 안, 벽에 안 가린 대상을 85% 확률로 알린다. 2 m 밖에서는 폭탄과 가방을 가끔 헷갈린다."""
        for label, x, y, size in self.world.targets if self.event else ():
            d, a = math.hypot(x - b.x, y - b.y), math.atan2(y - b.y, x - b.x)
            off = (a - b.th + math.pi) % (2 * math.pi) - math.pi
            if d > (1.6 if label == 'transparent_box' and not self.taped else 3.) or abs(off) > HFOV / 2 or self.g.random() > .85 or self.floor.scan(b.x, b.y, np.array([a]), d + .1)[0] < d - size * .75:
                continue
            if label in ('bomb', 'bag') and d > 2. and self.g.random() < .3:
                label = 'bag' if label == 'bomb' else 'bomb'
            ox, oy, turn = (0., 0., 0.) if self.map_is_site else b.placed                # SLAM 판이면 실제로 놓인 자리가 map 의 원점
            c, s = math.cos(turn), math.sin(turn)
            dx, dy = x + self.g.normal(0, .05) - ox, y + self.g.normal(0, .05) - oy
            m = Detection(label=label, confidence=float(self.g.uniform(.7, .95)), x=c * dx + s * dy, y=-s * dx + c * dy)
            if self.map_is_site:
                m.x, m.y = map(float, self.world.to_map(m.x, m.y))
            m.header.stamp, m.header.frame_id = self.stamp(), 'map'
            b.det.publish(m)


def main():
    rclpy.init(args=sys.argv)
    try:
        rclpy.spin(TwoRobots())
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
