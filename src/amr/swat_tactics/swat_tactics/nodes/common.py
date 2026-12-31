"""노드들이 함께 쓰는 ROS 메시지 변환과 통신 설정."""
import math

import numpy as np
from geometry_msgs.msg import Transform as TransformMsg
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from ..core.geometry import Pose, Transform
from ..core.grid import GridSpec

# 늦게 켜진 노드도 마지막 지도를 바로 받게 하는 설정(slam_toolbox 의 map 과 같다)
LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
SITE_FRAME = 'site'


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def pose_from_transform(t):
    return Pose(t.translation.x, t.translation.y, yaw_of(t.rotation))


def transform_from_msg(m):
    p = pose_from_transform(m.transform)
    return Transform(p.x, p.y, p.yaw)


def to_transform(t):
    """core 의 Transform -> geometry_msgs/Transform"""
    m = TransformMsg()
    m.translation.x, m.translation.y = float(t.x), float(t.y)
    m.rotation.z, m.rotation.w = math.sin(t.yaw / 2), math.cos(t.yaw / 2)
    return m


def spec_of(info):
    return GridSpec(info.resolution, info.origin.position.x, info.origin.position.y, info.width, info.height)


def grid_msg(values, spec, stamp):
    m = OccupancyGrid()
    m.header.frame_id, m.header.stamp = SITE_FRAME, stamp
    m.info.resolution, m.info.width, m.info.height = spec.res, spec.width, spec.height
    m.info.origin.position.x, m.info.origin.position.y = spec.x0, spec.y0
    m.info.origin.orientation.w = 1.
    m.data = values.astype(np.int8).ravel().tolist()
    return m
