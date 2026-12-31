"""노드 gz_base (로봇마다 1개): Create 3 의 응답을 흉내 낸다. 실측한 명령 지연과 가감속을 거쳐 가제보 바퀴에 속도를 준다.

구독  cmd_vel (TwistStamped)     Nav2 가 실물에 보내는 것과 같은 명령
      /gz/<로봇>/odom            바퀴가 돈 만큼 계산한 오도메트리 (바퀴가 헛돌면 실물처럼 틀린다)
발행  /gz/<로봇>/cmd_vel (Twist) 가제보 바퀴 속도,  odom, tf(odom -> base_link), oakd/rgb/camera_info
"""
import collections
import math
from pathlib import Path

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import TransformStamped, Twist, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from . import spec as S

TIMEOUT = .5                # 명령이 이만큼 끊기면 멈춘다 s (Create 3 와 같다)


def step(now, goal, up, down, dt):
    """속도 하나를 dt 만큼 바꾼다. 빨라질 때는 up, 느려지거나 방향이 바뀔 때는 down 을 넘지 않는다."""
    rate = up if abs(goal) > abs(now) and goal * now >= 0 else down
    return now + float(np.clip(goal - now, -rate * dt, rate * dt))


class Base(Node):
    def __init__(self):
        super().__init__('gz_base')
        self.robot = self.get_namespace().strip('/')
        self.m = S.motion(Path(get_package_share_directory('swat_gazebo')) / 'measured' / S.MEASURED_FILES[self.robot])
        extra = self.declare_parameter('already_late', .02).value       # ROS 와 가제보 사이에서 이미 늦어지는 시간 s. 측정 비교로 맞춘 값
        self.delay = max(0., (self.m['start_delay'] + self.m['stop_delay']) / 2 - extra)
        self.queue, self.cmd, self.t_cmd = collections.deque(), (0., 0.), -9.
        self.v = self.w = 0.
        self.t = None
        self.pub = self.create_publisher(Twist, f'/gz/{self.robot}/cmd_vel', 10)
        self.odom = self.create_publisher(Odometry, 'odom', qos_profile_sensor_data)
        self.cam = self.create_publisher(CameraInfo, 'oakd/rgb/camera_info', qos_profile_sensor_data)
        self.tf, self.tfs = TransformBroadcaster(self), StaticTransformBroadcaster(self)
        a = TransformStamped()
        a.header.stamp, a.header.frame_id, a.child_frame_id = self.get_clock().now().to_msg(), 'base_link', 'rplidar_link'
        a.transform.translation.x, a.transform.translation.y, a.transform.translation.z = S.LIDAR
        a.transform.rotation.z = a.transform.rotation.w = math.sqrt(.5)
        self.tfs.sendTransform(a)
        self.create_subscription(TwistStamped, 'cmd_vel', self.on_cmd, 10)
        self.create_subscription(Odometry, f'/gz/{self.robot}/odom', self.on_odom, 20)
        self.get_logger().info(f'[가제보][{self.robot}] {S.MEASURED_FILES[self.robot]}: 지연 {self.delay:.3f} s, 가속 {self.m["accel"]:.2f}, 감속 {self.m["decel"]:.2f} m/s2, 회전 가속 {self.m["turn_accel"]:.1f} rad/s2')

    def on_cmd(self, m):
        if self.t is not None:
            clip = lambda v, top: float(np.clip(v, -top, top))
            self.queue.append((self.t + self.delay, clip(m.twist.linear.x, S.V_MAX), clip(m.twist.angular.z, S.W_MAX)))

    def on_odom(self, m):
        """오도메트리가 올 때마다(시뮬레이션 시간 50 Hz) 속도를 한 걸음 바꾼다."""
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        dt, self.t = 0. if self.t is None else min(t - self.t, .1), t
        while self.queue and self.queue[0][0] <= t:
            self.t_cmd, *self.cmd = self.queue.popleft()
        v, w = self.cmd if t - self.t_cmd < TIMEOUT else (0., 0.)
        self.v = step(self.v, v, self.m['accel'], self.m['decel'], dt)
        self.w = step(self.w, w, self.m['turn_accel'], self.m['turn_decel'], dt)
        out = Twist()
        out.linear.x, out.angular.z = self.v, self.w
        self.pub.publish(out)
        m.header.frame_id, m.child_frame_id = 'odom', 'base_link'
        self.odom.publish(m)
        f = TransformStamped(header=m.header, child_frame_id='base_link')
        p = m.pose.pose
        f.transform.translation.x, f.transform.translation.y, f.transform.rotation = p.position.x, p.position.y, p.orientation
        self.tf.sendTransform(f)
        if int(t * 10) != int((t - dt) * 10):
            c = CameraInfo(width=640, height=480)
            c.header.stamp, c.header.frame_id, c.k = m.header.stamp, 'oakd_rgb_camera_optical_frame', [500., 0., 320., 0., 500., 240., 0., 0., 1.]
            self.cam.publish(c)


def main():
    rclpy.init()
    try:
        rclpy.spin(Base())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
