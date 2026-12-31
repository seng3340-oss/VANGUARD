"""노드 map_compare (1개): 기존 맵과 두 로봇의 라이다를 비교해 맵에 없던 물체를 찾는다.

기존 맵을 아는 상태(AMCL)로 시작할 때 map_merger 대신 켠다. 두 로봇이 같은 맵 좌표를 쓰므로 지도를 맞출 일이 없다.

구독  /<첫 로봇>/map (OccupancyGrid)          map_server 가 내보내는 기존 맵
      /robotN/scan_filtered, /robotN/tf      짝을 지운 라이다, AMCL 이 잡은 위치
      /robotN/seen                           카메라로 본 곳
      /swat/mission_state                    임무를 시작한 뒤부터 비교한다
발행  /swat/map                              기존 맵 + 새로 생긴 것
      /swat/new_objects (MapObjects)         맵에 없던 물체 목록
      /swat/seen, /robotN/site_transform     두 대가 본 곳, map -> site 변환(현장 yaml 의 map_pose)
      /robotN/tf_static                      RViz 에서 /swat/map 을 겹쳐 볼 때 쓰는 map -> site
"""
import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException

from swat_interfaces.msg import MapObject, MapObjects, MissionState
from swat_interfaces.ros import json_publisher, json_subscription

from ..core.geometry import wrap
from ..core.grid import NEW_OBJECT, GridSpec, from_occupancy, to_occupancy
from ..core.map_compare import MapCompare
from ..core.map_merge import project
from ..core.site import load_site
from .common import LATCHED, SITE_FRAME, grid_msg, pose_from_transform, spec_of, to_transform

MAX_TURN = 0.4              # 이보다 빨리 돌 때의 라이다는 방향이 부정확해 비교에 쓰지 않는다 rad/s


class MapCompareNode(Node):
    def __init__(self):
        super().__init__('map_compare')
        site = load_site(self.declare_parameter('site_file', '').value)
        self.robots = list(site.start)
        self.spec = GridSpec.for_site(site.size)
        self.to_site = site.map_pose.inverse()
        self.compare = None                             # 기존 맵을 받으면 만든다
        self.seen = {r: np.zeros(self.spec.shape, bool) for r in self.robots}
        self.tf = {r: Buffer() for r in self.robots}
        self.scan, self.last = {}, {}
        self.started = False                            # 두 로봇이 준비되기 전에는 짝을 못 지워 짝이 새 물체로 잡힌다
        json_subscription(self, MissionState, '/swat/mission_state', self.on_mission, 10)
        self.pub_map = self.create_publisher(OccupancyGrid, '/swat/map', LATCHED)
        self.pub_seen = self.create_publisher(OccupancyGrid, '/swat/seen', LATCHED)
        self.pub_objects = json_publisher(self, MapObjects, '/swat/new_objects', 10)
        self.create_subscription(OccupancyGrid, f'/{self.robots[0]}/map', self.on_map, LATCHED)
        self.pub_tf = []
        for r in self.robots:
            fixed = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.create_subscription(TFMessage, f'/{r}/tf', lambda m, r=r: self.on_tf(r, m, False), 100)
            self.create_subscription(TFMessage, f'/{r}/tf_static', lambda m, r=r: self.on_tf(r, m, True), fixed)
            self.create_subscription(LaserScan, f'/{r}/scan_filtered', lambda m, r=r: self.scan.update({r: m}), qos_profile_sensor_data)
            self.create_subscription(OccupancyGrid, f'/{r}/seen', lambda m, r=r: self.on_seen(r, m), LATCHED)
            p, m = self.create_publisher(TransformStamped, f'/{r}/site_transform', LATCHED), TransformStamped()
            m.header.frame_id, m.child_frame_id, m.transform = SITE_FRAME, f'{r}/map', to_transform(self.to_site)
            p.publish(m)                                # 두 로봇이 같은 맵을 쓰므로 변환도 같다
            q, m = self.create_publisher(TFMessage, f'/{r}/tf_static', fixed), TransformStamped()
            m.header.frame_id, m.child_frame_id, m.transform = 'map', SITE_FRAME, to_transform(site.map_pose)
            q.publish(TFMessage(transforms=[m]))
            self.pub_tf += [p, q]
        self.create_timer(.2, self.compare_scans)
        self.create_timer(1., self.publish)

    def on_map(self, m):
        known = project(from_occupancy(m.data, m.info.height, m.info.width), spec_of(m.info), self.to_site, self.spec)
        self.compare = MapCompare(known, self.spec)
        self.get_logger().info(f'[지도][기존 맵] {m.info.width} x {m.info.height} 칸을 불러옴')

    def on_tf(self, robot, m, static):
        for t in m.transforms:
            (self.tf[robot].set_transform_static if static else self.tf[robot].set_transform)(t, 'map_compare')

    def on_mission(self, m):
        self.started = m.state != 'STANDBY'

    def on_seen(self, robot, m):
        self.seen[robot] = np.asarray(m.data, np.int8).reshape(self.spec.shape) > 0

    def compare_scans(self):
        """라이다를 찍은 바로 그 시각의 위치로 옮겨 비교한다."""
        if self.compare is None or not self.started:
            return
        for r, m in list(self.scan.items()):
            t = Time.from_msg(m.header.stamp)
            try:
                laser = pose_from_transform(self.tf[r].lookup_transform('map', m.header.frame_id, t).transform)
                laser = self.to_site.pose(laser)
            except TransformException:
                continue                                # 아직 그 시각의 위치가 없으면 다음에 다시 본다
            del self.scan[r]
            now, last = t.nanoseconds * 1e-9, self.last.get(r)
            self.last[r] = (laser.yaw, now)
            if last is not None and 0 < now - last[1] < 1. and abs(wrap(laser.yaw - last[0])) / (now - last[1]) < MAX_TURN:
                self.compare.add_scan(laser, m.ranges, m.angle_min, m.angle_increment)

    def publish(self):
        if self.compare is None:
            return
        stamp, objects = self.get_clock().now().to_msg(), self.compare.objects()
        out = MapObjects(objects=[MapObject(id=b.id, x=float(b.x), y=float(b.y), size=float(b.size)) for b in objects])
        out.header.frame_id, out.header.stamp = SITE_FRAME, stamp
        self.pub_objects.publish(out)
        self.pub_map.publish(grid_msg(np.where(self.compare.new_cells(), NEW_OBJECT, to_occupancy(self.compare.merged())), self.spec, stamp))
        self.pub_seen.publish(grid_msg(np.logical_or.reduce(list(self.seen.values())) * 100, self.spec, stamp))


def main():
    rclpy.init()
    try:
        rclpy.spin(MapCompareNode())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
