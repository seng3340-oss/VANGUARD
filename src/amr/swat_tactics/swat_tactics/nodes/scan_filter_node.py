"""노드 scan_filter (로봇마다 1개): 짝 로봇을 지운 라이다를 SLAM 에 준다.

구독  scan (LaserScan), site_transform, /<짝>/tactical_status
발행  scan_filtered (LaserScan) -> slam_toolbox
짝의 위치를 모르거나 1초 넘게 오래됐으면 라이다를 그대로 넘긴다.
"""
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener

from swat_interfaces.msg import TacticalStatus
from swat_interfaces.ros import json_subscription

from ..core.geometry import Pose
from ..core.scan_filter import remove_partner
from ..core.site import load_site
from .common import LATCHED, pose_from_transform, transform_from_msg


class ScanFilter(Node):
    def __init__(self):
        super().__init__('scan_filter')
        site = load_site(self.declare_parameter('site_file', '').value)
        partner = next(r for r in site.start if r != self.get_namespace().strip('/'))
        self.to_site, self.partner, self.t_partner = None, None, 0.
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.create_subscription(TransformStamped, 'site_transform', self.on_transform, LATCHED)
        json_subscription(self, TacticalStatus, f'/{partner}/tactical_status', self.on_partner, 10)
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)
        self.pub = self.create_publisher(LaserScan, 'scan_filtered', qos_profile_sensor_data)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_transform(self, m):
        self.to_site = transform_from_msg(m)

    def on_partner(self, m):
        if m.ready:
            self.partner, self.t_partner = Pose(m.x, m.y, m.yaw), self.now()

    def on_scan(self, m):
        if self.to_site is not None and self.partner is not None and self.now() - self.t_partner < 1.:
            try:
                t = self.tf.lookup_transform('map', m.header.frame_id, Time())
                p = pose_from_transform(t.transform)
                laser = self.to_site.pose(p)
                m.ranges = remove_partner(m.ranges, m.angle_min, m.angle_increment, laser, self.partner)
            except TransformException:
                pass
        self.pub.publish(m)


def main():
    rclpy.init()
    try:
        rclpy.spin(ScanFilter())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
