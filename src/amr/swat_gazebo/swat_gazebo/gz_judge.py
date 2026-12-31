"""노드 gz_judge: 가제보의 진짜 위치로 채점하고, 사건이 나면 물건을 올려놓고, 카메라 탐지를 대신한다(더미).

구독  /gz/<로봇>/truth, /swat/mission_state,  발행 /swat_sim/truth, /<로봇>/detections
"""
import json
import math
import subprocess

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String

from swat_interfaces.msg import Detection, MissionState
from swat_interfaces.ros import json_publisher, json_subscription
from swat_sim import demo_site as D
from swat_sim.two_robots import HFOV
from swat_sim.worlds import WORLDS

from . import spec as S

ROBOTS = ('robot1', 'robot2')


class Judge(Node):
    def __init__(self):
        super().__init__('gz_judge')
        self.world = WORLDS['swat']                     # 탐지와 선포는 SLAM 맵 좌표로 보낸다
        self.event, self.floor, self.g = False, D.floor(), np.random.default_rng(3)
        self.at, self.path, self.hits, self.touch, self.k = {}, dict.fromkeys(ROBOTS, 0.), dict.fromkeys(ROBOTS, 0), {}, 0
        self.truth = self.create_publisher(String, '/swat_sim/truth', 10)
        self.det = {r: json_publisher(self, Detection, f'/{r}/detections', 10) for r in ROBOTS}
        for r in ROBOTS:
            self.create_subscription(Odometry, f'/gz/{r}/truth', lambda m, r=r: self.on_truth(r, m), 20)
        json_subscription(self, MissionState, '/swat/mission_state', self.on_mission, 10)

    def on_mission(self, m):
        if m.mode >= 2 and not self.event:
            self.event, self.floor = True, D.floor(True)
            for label, x, y, _ in D.TARGETS:
                subprocess.Popen(['gz', 'service', '-s', '/world/swat/set_pose', '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean', '--timeout', '5000',
                                  '--req', f'name: "{label}", position: {{x: {x}, y: {y}, z: 0}}'], stdout=subprocess.DEVNULL)
            self.get_logger().info(f'[시험] 사건 발생: 기존 맵에 없던 물건 {len(D.TARGETS)}개를 놓음')

    def on_truth(self, r, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        x, y, a = p.x, p.y, 2 * math.atan2(q.z, q.w)
        if r in self.at:
            self.path[r] += math.hypot(x - self.at[r][0], y - self.at[r][1])
        self.at[r] = (x, y, a)
        if r != ROBOTS[0] or len(self.at) < 2:
            return
        self.k += 1
        t, (one, two) = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, (self.at[k] for k in ROBOTS)
        close = math.hypot(one[0] - two[0], one[1] - two[1]) < 2 * S.RADIUS
        for k in ROBOTS:
            now = close or not self.floor.clearance(*self.at[k][:2], S.RADIUS - .02)       # 채점용 벽은 2.5 cm 격자라 그만큼 뺀다
            self.hits[k] += now and not self.touch.get(k, False)
            self.touch[k] = now
        if self.k % 10 == 0:
            self.truth.publish(String(data=json.dumps(dict(t=round(t, 2), robots={k: [*(round(v, 3) for v in self.at[k]), self.hits[k], round(self.path[k], 2)] for k in ROBOTS}))))
        if self.k % 6 == 0 and self.event:
            for k in ROBOTS:
                self.detect(k, m.header.stamp)

    def detect(self, r, stamp):
        """더미 탐지: 진짜 카메라 그림을 보지 않는다. 3 m 안, 시야 안, 벽에 안 가린 대상을 85% 확률로 알린다."""
        x0, y0, yaw = self.at[r]
        for label, x, y, size in D.TARGETS:
            d, a = math.hypot(x - x0, y - y0), math.atan2(y - y0, x - x0)
            if d > 3. or abs((a - yaw + math.pi) % (2 * math.pi) - math.pi) > HFOV / 2 or self.g.random() > .85 or self.floor.scan(x0, y0, np.array([a]), d + .1)[0] < d - size * .75:
                continue
            if label in ('bomb', 'bag') and d > 2. and self.g.random() < .3:
                label = 'bag' if label == 'bomb' else 'bomb'
            mx, my = self.world.to_map(x + self.g.normal(0, .05), y + self.g.normal(0, .05))
            m = Detection(label=label, confidence=float(self.g.uniform(.7, .95)), x=float(mx), y=float(my))
            m.header.stamp, m.header.frame_id = stamp, 'map'
            self.det[r].publish(m)


def main():
    rclpy.init()
    try:
        rclpy.spin(Judge())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
