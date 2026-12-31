"""노드 show_site: 방, 문, 대기 자리, 순찰 지점, 출발 자세를 RViz 에 그린다. 로봇을 움직이지 않는다.

맵 위에 자리가 맞게 놓였는지 눈으로 확인할 때 쓴다. RViz 의 Fixed Frame 은 map, MarkerArray 토픽은 /swat/site_markers.
켜면 맵 좌표로 바꾼 값도 화면에 글로 찍는다.
"""
import math

import rclpy
from geometry_msgs.msg import Point
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

from ..core.geometry import Pose
from ..core.site import load_site
from .common import LATCHED

BODY = 0.34
COLORS = ((.12, .47, .71), (.88, .48, .0))              # 1호 파랑, 2호 주황


def places(site):
    """그릴 자리 목록: (종류, 이름, 맵 좌표의 자세, 색)."""
    out, move = [], site.map_pose.pose
    for i, (robot, p) in enumerate(site.start.items()):
        out.append(('출발', robot, move(p), COLORS[i]))
        out += [('순찰', f'{robot} {k + 1}', move(q), COLORS[i]) for k, q in enumerate(site.patrol[robot])]
    for room in site.rooms.values():
        out.append(('문', room.name, move(room.door), (.8, 0., 0.)))
        out += [('대기', f'{room.name} {side}', move(q), (.1, .6, .2)) for side, q in zip(('왼쪽', '오른쪽'), room.stack)]
    return out


class ShowSite(Node):
    def __init__(self):
        super().__init__('show_site')
        site = load_site(self.declare_parameter('site_file', '').value)
        self.items = []
        for room in site.rooms.values():
            x0, y0, x1, y1 = room.bounds
            corners = [site.map_pose.point(x, y) for x, y in ((x0, y0), (x1, y0), (x1, y1), (x0, y1), (x0, y0))]
            m = self.marker(Marker.LINE_STRIP, (.1, .3, .8) if room.kind == 'big' else (.7, .3, .0), .03)
            m.points = [Point(x=float(x), y=float(y)) for x, y in corners]
        for kind, name, p, color in places(site):
            self.get_logger().info(f'{kind} {name}: x {p.x:.2f}, y {p.y:.2f}, {math.degrees(p.yaw):.0f}도 (맵 좌표)')
            if kind in ('출발', '대기'):
                self.at(self.marker(Marker.CYLINDER, color, BODY, .02, .5), p)
            self.at(self.marker(Marker.ARROW, color, .30, .05), p)
            t = self.at(self.marker(Marker.TEXT_VIEW_FACING, (0., 0., 0.), .12), Pose(p.x, p.y + .12))
            t.text, t.pose.position.z = f'{kind} {name}', .3
        self.pub = self.create_publisher(MarkerArray, '/swat/site_markers', LATCHED)
        self.pub.publish(MarkerArray(markers=self.items))

    def marker(self, kind, color, size, height=None, alpha=1.):
        m = Marker(type=kind, action=Marker.ADD, id=len(self.items), ns='site')
        m.header.frame_id, m.pose.orientation.w = 'map', 1.
        m.scale.x, m.scale.y, m.scale.z = size, size if height is None or kind == Marker.CYLINDER else height, height or size
        m.color = ColorRGBA(r=color[0], g=color[1], b=color[2], a=alpha)
        self.items.append(m)
        return m

    @staticmethod
    def at(m, p):
        m.pose.position.x, m.pose.position.y, m.pose.position.z = float(p.x), float(p.y), .02
        m.pose.orientation.z, m.pose.orientation.w = math.sin(p.yaw / 2), math.cos(p.yaw / 2)
        return m


def main():
    rclpy.init()
    try:
        rclpy.spin(ShowSite())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
