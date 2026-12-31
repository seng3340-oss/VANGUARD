"""Publish one explicit equipment-test request from the integration package."""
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
        # A passive DB recorder can match this topic before the manager is online.
        def manager_connected():
            return pub.get_subscription_count() > 0 and any(
                endpoint.node_name == 'task_manager' and endpoint.node_namespace == node.get_namespace()
                for endpoint in node.get_subscriptions_info_by_topic(pub.topic_name)
            )

        while not manager_connected():
            if monotonic() >= deadline:
                raise SystemExit('No Task Manager start subscriber discovered')
            rclpy.spin_once(node, timeout_sec=0.1)
        pub.publish(Empty())
        if not pub.wait_for_all_acked(Duration(seconds=3)):
            raise SystemExit('Equipment-test request delivery unconfirmed')
        node.get_logger().info('Equipment-test request sent; check /task/status for acceptance')
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
