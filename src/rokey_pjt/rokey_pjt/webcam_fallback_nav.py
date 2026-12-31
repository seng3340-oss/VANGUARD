"""Navigate to a standoff point when only a calibrated webcam sees the RC car."""

from math import atan2, cos, floor, hypot, isfinite, sin, sqrt
from time import monotonic

import cv2
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PointStamped, PoseStamped
from irobot_create_msgs.action import Undock
from irobot_create_msgs.msg import DockStatus
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformException, TransformListener


class FloorProjection:

    def __init__(self, pairs, width, height):
        if pairs is None or len(pairs) < 16 or len(pairs) % 4:
            raise ValueError('floor_pairs needs at least four [u, v, map_col, map_row] groups')
        points = np.array(pairs, dtype=np.float64).reshape(-1, 4)
        camera = points[:, :2].copy()
        grid = points[:, 2:].copy()
        if (not np.isfinite(points).all() or (camera < 0).any() or (grid < 0).any()
                or (grid >= (width, height)).any()):
            raise ValueError('Calibration contains invalid pixels')
        self.hull = cv2.convexHull(camera.astype(np.float32))
        if cv2.contourArea(self.hull) == 0 or cv2.contourArea(
            cv2.convexHull(grid.astype(np.float32)),
        ) == 0:
            raise ValueError('Spread the calibration points across the floor in both images')
        self.matrix, _ = cv2.findHomography(camera, grid, method=0)
        if self.matrix is None or not np.isfinite(self.matrix).all():
            raise ValueError('Could not compute floor homography')
        if np.linalg.matrix_rank(self.matrix) != 3:
            raise ValueError('Floor homography is singular')
        # Reject a projection with a horizon crossing the calibrated polygon.
        denominators = camera @ self.matrix[2, :2] + self.matrix[2, 2]
        if not (np.all(denominators > 1e-9) or np.all(denominators < -1e-9)):
            raise ValueError('Invalid calibration point correspondence')
        predicted = cv2.perspectiveTransform(camera.reshape(-1, 1, 2), self.matrix)[:, 0]
        if np.linalg.norm(predicted - grid, axis=1).max() > 2.0:
            raise ValueError('Calibration residual exceeds 2 map pixels')

    def map_pixel(self, u, v):
        if not (isfinite(u) and isfinite(v)):
            return None
        if cv2.pointPolygonTest(self.hull, (u, v), False) < 0:
            return None
        projected = self.matrix @ (u, v, 1.0)
        return tuple(projected[:2] / projected[2])


class MapGrid:

    def __init__(self, msg, width, height):
        info = msg.info
        if (info.width, info.height) != (width, height) or not msg.header.frame_id:
            raise ValueError(f'Expected a {width} × {height} saved map with a frame ID')
        self.frame = msg.header.frame_id
        self.width, self.height = width, height
        self.resolution = info.resolution
        if not isfinite(self.resolution) or self.resolution <= 0.0:
            raise ValueError('Invalid map resolution')
        origin = info.origin
        rotation = origin.orientation
        yaw = atan2(
            2.0 * (rotation.w * rotation.z + rotation.x * rotation.y),
            1.0 - 2.0 * (rotation.y ** 2 + rotation.z ** 2),
        )
        self.x, self.y = origin.position.x, origin.position.y
        self.cos, self.sin = cos(yaw), sin(yaw)
        # Treat every non-free cell and the edge of the loaded map as blocked.
        free = np.asarray(msg.data).reshape(height, width) == 0
        padded = np.pad(free.astype(np.uint8), 1)
        self.clearance = cv2.distanceTransform(padded, cv2.DIST_L2, cv2.DIST_MASK_PRECISE)
        self.clearance = self.clearance[1:-1, 1:-1] * self.resolution

    def pixel_to_world(self, col, row):
        x = (col + 0.5) * self.resolution
        y = (self.height - row - 0.5) * self.resolution
        return self.x + self.cos * x - self.sin * y, self.y + self.sin * x + self.cos * y

    def permits(self, x, y, margin=0.0):
        x, y = x - self.x, y - self.y
        col = floor((self.cos * x + self.sin * y) / self.resolution)
        row = floor((-self.sin * x + self.cos * y) / self.resolution)
        if not (0 <= col < self.width and 0 <= row < self.height):
            return False
        clearance = self.clearance[row, col]
        if margin == 0.0:
            return clearance > 0.0
        # Cell-center distances overestimate clearance to the edge of a blocked cell.
        return clearance >= margin + sqrt(2.0) * self.resolution


class WebcamFallbackNav(Node):

    def __init__(self):
        super().__init__('webcam_fallback_nav')
        self.declare_parameter('enabled', False)
        self.declare_parameter('auto_undock', False)
        self.base_frame = self.declare_parameter('base_frame', 'base_link').value
        self.width = self.declare_parameter('map_width', 290).value
        self.height = self.declare_parameter('map_height', 124).value
        self.standoff = self.declare_parameter('standoff_m', 0.70).value
        self.clearance = self.declare_parameter('goal_clearance_m', 0.22).value
        self.max_age = self.declare_parameter('detection_timeout_s', 1.0).value
        self.target_change = self.declare_parameter('retarget_m', 0.35).value
        for value in (self.standoff, self.clearance, self.max_age, self.target_change):
            if not isfinite(value) or value <= 0.0:
                raise ValueError('Distance and timeout parameters must be positive')
        pairs = self.declare_parameter('floor_pairs', Parameter.Type.DOUBLE_ARRAY).value
        self.projection = FloorProjection(pairs, self.width, self.height)

        self.grid = None
        self.pixel = None
        self.onboard = (None, 0.0)
        self.dock = (None, 0.0)
        self.action = None
        self.goal_handle = None
        self.cancel_pending = False
        self.cancel_sent = False
        self.active_target = None
        self.last_attempt = None
        self.ready_at = 0.0

        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.undock = ActionClient(self, Undock, 'undock')
        self.target_pub = self.create_publisher(PointStamped, 'webcam_rc_car_map', 1)
        self.preview_pub = self.create_publisher(PoseStamped, 'webcam_goal_preview', 1)
        self.create_subscription(
            OccupancyGrid, 'map', self.on_map,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.create_subscription(PointStamped, 'webcam_rc_car_pixel', self.on_pixel, 1)
        self.create_subscription(Bool, 'onboard_rc_car_visible', self.on_visibility, 1)
        self.create_subscription(DockStatus, 'dock_status', self.on_dock, qos_profile_sensor_data)
        self.timer = self.create_timer(0.1, self.tick)
        self.get_logger().info('Waiting for saved map, camera inputs and map-to-base TF')

    def on_map(self, msg):
        try:
            self.grid = MapGrid(msg, self.width, self.height)
        except ValueError as exc:
            self.grid = None
            self.get_logger().error(str(exc))
        self.last_attempt = None
        self.cancel_action()

    def on_pixel(self, msg):
        self.pixel = msg

    def on_visibility(self, msg):
        self.onboard = msg.data, monotonic()
        if msg.data:
            self.last_attempt = None
            self.cancel_action()

    def on_dock(self, msg):
        self.dock = msg.is_docked, monotonic()

    def target_and_robot(self):
        if self.grid is None or self.pixel is None:
            return None
        now = self.get_clock().now()
        stamp = Time.from_msg(self.pixel.header.stamp, clock_type=now.clock_type)
        age = (now - stamp).nanoseconds / 1e9
        if stamp.nanoseconds == 0 or not -0.25 <= age <= self.max_age:
            return None
        mapped = self.projection.map_pixel(self.pixel.point.x, self.pixel.point.y)
        if mapped is None:
            return None
        target = self.grid.pixel_to_world(*mapped)
        point = PointStamped()
        point.header.stamp = self.pixel.header.stamp
        point.header.frame_id = self.grid.frame
        point.point.x, point.point.y = target
        self.target_pub.publish(point)
        if not self.grid.permits(*target):
            return None
        try:
            transform = self.tf.lookup_transform(self.grid.frame, self.base_frame, Time())
        except TransformException:
            return None
        tf_stamp = Time.from_msg(transform.header.stamp, clock_type=now.clock_type)
        if abs((now - tf_stamp).nanoseconds) > 2_500_000_000:
            return None
        p = transform.transform.translation
        return target, (p.x, p.y)

    def approach_pose(self, target, robot):
        dx, dy = target[0] - robot[0], target[1] - robot[1]
        distance = hypot(dx, dy)
        if distance <= self.standoff + 0.10:
            return None
        x = target[0] - self.standoff * dx / distance
        y = target[1] - self.standoff * dy / distance
        if not self.grid.permits(x, y, self.clearance):
            return None
        yaw = atan2(dy, dx)
        pose = PoseStamped()
        pose.header.frame_id = self.grid.frame
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x, pose.pose.position.y = x, y
        pose.pose.orientation.z, pose.pose.orientation.w = sin(yaw / 2), cos(yaw / 2)
        return pose

    def tick(self):
        now = monotonic()
        inputs = self.target_and_robot()
        robot_visible, robot_seen_at = self.onboard
        enabled = self.get_parameter('enabled').value
        docked, dock_seen_at = self.dock
        dock_fresh = docked is not None and now - dock_seen_at <= 2.0
        auto_undock = self.get_parameter('auto_undock').value
        eligible = (
            inputs is not None and robot_visible is False and now - robot_seen_at <= self.max_age
        )
        if not enabled:
            self.last_attempt = None
        if not eligible:
            self.cancel_action()
            return

        target, robot = inputs
        if self.action is not None:
            moved = hypot(
                target[0] - self.active_target[0], target[1] - self.active_target[1],
            ) >= self.target_change
            if (not enabled or not dock_fresh or moved
                    or (self.action == 'undock' and not auto_undock)
                    or (self.action == 'navigate' and docked)):
                self.cancel_action()
            return

        pose = self.approach_pose(target, robot)
        if pose is None:
            return
        self.preview_pub.publish(pose)
        if not enabled or not dock_fresh or now < self.ready_at or not self.nav.server_is_ready():
            return
        if self.last_attempt is not None and hypot(
            target[0] - self.last_attempt[0], target[1] - self.last_attempt[1],
        ) < self.target_change:
            return
        if docked:
            if auto_undock and self.undock.server_is_ready():
                self.start_action('undock', self.undock, Undock.Goal(), target)
            return
        goal = NavigateToPose.Goal()
        goal.pose = pose
        self.start_action('navigate', self.nav, goal, target)

    def start_action(self, kind, client, goal, target):
        self.action, self.active_target = kind, target
        self.get_logger().info(
            f'{kind} requested for RC car at ({target[0]:.2f}, {target[1]:.2f})',
        )
        client.send_goal_async(goal).add_done_callback(self.on_goal_response)

    def on_goal_response(self, future):
        self.goal_handle = future.result()
        if not self.goal_handle.accepted:
            self.get_logger().warning(f'{self.action} rejected')
            self.finish_action(block_repeat=not self.cancel_pending)
            return
        self.goal_handle.get_result_async().add_done_callback(self.on_action_result)
        if self.cancel_pending:
            self.cancel_action()

    def on_action_result(self, future):
        response = future.result()
        success = response.status == GoalStatus.STATUS_SUCCEEDED
        if self.action == 'undock':
            success = success and not response.result.is_docked
            if success and self.dock[0]:
                self.dock = (None, 0.0)
        self.get_logger().info(f'{self.action} finished with action status {response.status}')
        self.finish_action(
            block_repeat=not self.cancel_pending and (self.action == 'navigate' or not success),
        )

    def finish_action(self, block_repeat):
        if block_repeat:
            self.last_attempt = self.active_target
        self.action = self.goal_handle = self.active_target = None
        self.cancel_pending = self.cancel_sent = False
        self.ready_at = monotonic() + 0.5

    def cancel_action(self):
        if self.action is None:
            return
        self.cancel_pending = True
        if self.goal_handle is not None and not self.cancel_sent:
            self.cancel_sent = True
            self.goal_handle.cancel_goal_async().add_done_callback(self.on_cancel_response)

    def on_cancel_response(self, future):
        if not future.result().goals_canceling and self.action is not None:
            self.get_logger().warning('Action server did not accept cancellation')


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = None
    try:
        node = WebcamFallbackNav()
        rclpy.spin(node)
    except KeyboardInterrupt:
        if node is not None:
            node.timer.cancel()
            node.cancel_action()
            deadline = monotonic() + 2.0
            while node.action is not None and monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
