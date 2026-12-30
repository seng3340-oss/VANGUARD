"""Publish one explicit operator equipment-test request from the CCTV workstation."""
from time import monotonic

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from std_msgs.msg import Empty


def main():
    rclpy.init()
    node = Node('cctv_equipment_test')
    try:
        pub = node.create_publisher(Empty, 'equipment_test/start', 1)
        deadline = monotonic() + 5
        while pub.get_subscription_count() == 0:
            if monotonic() >= deadline:
                raise SystemExit('No equipment-test subscriber discovered')
            rclpy.spin_once(node, timeout_sec=0.1)
        pub.publish(Empty())
        if not pub.wait_for_all_acked(Duration(seconds=3)):
            raise SystemExit('Equipment-test request delivery unconfirmed')
        node.get_logger().info('Equipment-test request sent; check /task/status for acceptance')
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
