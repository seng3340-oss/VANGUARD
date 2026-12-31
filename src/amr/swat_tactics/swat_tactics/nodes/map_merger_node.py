"""노드 map_merger (1개): 두 로봇의 SLAM 지도와 카메라로 본 곳을 현장 좌표 하나로 합친다.

구독  /robotN/map (OccupancyGrid)            slam_toolbox 가 만든 지도
      /robotN/seen (OccupancyGrid)           tactical_search 가 카메라로 본 곳
      /robotN/tactical_status                로봇의 지금 위치(지도에 남은 짝의 흔적을 지울 때 씀)
발행  /swat/map, /swat/seen (OccupancyGrid)  합친 지도, 두 대가 본 곳
      /robotN/site_transform (TransformStamped)  그 로봇의 map -> site 변환
"""
import math

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from swat_interfaces.msg import TacticalStatus
from swat_interfaces.ros import json_subscription

from ..core.geometry import Pose
from ..core.grid import GridSpec, from_occupancy, to_occupancy
from ..core.map_merge import MapMerger
from ..core.site import load_site
from .common import LATCHED, SITE_FRAME, grid_msg, spec_of


class MapMergerNode(Node):
    def __init__(self):
        super().__init__('map_merger')
        site = load_site(self.declare_parameter('site_file', '').value)
        align_period = self.declare_parameter('align_period', 5.0).value
        self.spec = GridSpec.for_site(site.size)
        self.merger = MapMerger(self.spec, site.start)
        self.seen = {r: np.zeros(self.spec.shape, bool) for r in site.start}
        self.poses = {}
        self.pub_map = self.create_publisher(OccupancyGrid, '/swat/map', LATCHED)
        self.pub_seen = self.create_publisher(OccupancyGrid, '/swat/seen', LATCHED)
        self.pub_tf = {}
        for r in site.start:
            self.create_subscription(OccupancyGrid, f'/{r}/map', lambda m, r=r: self.on_map(r, m), LATCHED)
            self.create_subscription(OccupancyGrid, f'/{r}/seen', lambda m, r=r: self.on_seen(r, m), LATCHED)
            json_subscription(self, TacticalStatus, f'/{r}/tactical_status', lambda m, r=r: self.on_status(r, m), 10)
            self.pub_tf[r] = self.create_publisher(TransformStamped, f'/{r}/site_transform', LATCHED)
            self.send_transform(r)
        self.create_timer(1.0, self.publish)
        self.create_timer(align_period, self.realign)

    def on_map(self, robot, m):
        self.merger.set_map(robot, from_occupancy(m.data, m.info.height, m.info.width), spec_of(m.info))

    def on_seen(self, robot, m):
        self.seen[robot] = np.asarray(m.data, np.int8).reshape(self.spec.shape) > 0

    def on_status(self, robot, m):
        if m.ready:
            self.poses[robot] = Pose(m.x, m.y, m.yaw)

    def realign(self):
        """두 지도의 벽이 더 잘 겹치는 변환을 찾으면 바꿔 알린다."""
        for robot, (before, after) in self.merger.realign().items():
            t = self.merger.tf[robot]
            self.get_logger().info(f'[지도][{robot}] 벽 겹침 {before:.2f} -> {after:.2f}, 변환 ({t.x:.2f}, {t.y:.2f}, {math.degrees(t.yaw):.1f}도) 로 고침')
            self.send_transform(robot)

    def send_transform(self, robot):
        t, m = self.merger.tf[robot], TransformStamped()
        m.header.frame_id, m.child_frame_id = SITE_FRAME, f'{robot}/map'
        m.header.stamp = self.get_clock().now().to_msg()
        m.transform.translation.x, m.transform.translation.y = float(t.x), float(t.y)
        m.transform.rotation.z, m.transform.rotation.w = math.sin(t.yaw / 2), math.cos(t.yaw / 2)
        self.pub_tf[robot].publish(m)

    def publish(self):
        if not self.merger.maps:
            return
        stamp = self.get_clock().now().to_msg()
        self.pub_map.publish(grid_msg(to_occupancy(self.merger.merge(self.poses.values())), self.spec, stamp))
        self.pub_seen.publish(grid_msg(np.logical_or.reduce(list(self.seen.values())) * 100, self.spec, stamp))


def main():
    rclpy.init()
    try:
        rclpy.spin(MapMergerNode())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
