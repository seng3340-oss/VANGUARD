import json
import os
import unittest
from importlib.util import find_spec
from types import SimpleNamespace
from unittest.mock import Mock, patch

from detecting.core import Session
if find_spec("rclpy") is None:
    raise unittest.SkipTest("Domain and ROS message checks require a sourced ROS environment")
from detecting.node import Detecting, check_network


class DockingDomainTest(unittest.TestCase):
    def test_live_domain_uses_robot_network_and_rejects_fake(self):
        with patch.dict(os.environ, {"ROS_LOCALHOST_ONLY": "0", "ROS_AUTOMATIC_DISCOVERY_RANGE": "SUBNET"}):
            check_network(8, "live", False)
            with self.assertRaises(RuntimeError):
                check_network(8, "fake", True)
            with self.assertRaises(RuntimeError):
                check_network(99, "live", False)
            check_network(99, "fake", True)
            with self.assertRaises(RuntimeError):
                check_network(0, "live", True)
        with patch.dict(os.environ, {"ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST"}):
            check_network(99, "fake", False)
            check_network(99, "live", False)

    def test_docking_event_and_empty_end_keep_json_contract(self):
        session = Session()
        session.start(1, 1., 10)
        session.update(1., 10, 1, (4., 5.), True)
        snapshot = session.snapshot(1., 10)
        self.assertTrue(snapshot["tracks"][0]["position_valid"])
        for domain in (8, 99):
            node = SimpleNamespace(domain=domain, detect_pub=Mock(), p={"interface": "json"})
            Detecting.send(node, snapshot)
            sent = json.loads(node.detect_pub.publish.call_args.args[0].data)
            track = sent["tracks"][0]
            original = snapshot["tracks"][0]
            self.assertEqual(track["situation_id"], original["situation_id"])
            self.assertEqual(track["tracking_state"], original["tracking_state"])
            if domain == 8:
                self.assertFalse(track["position_valid"])
                self.assertEqual(track["path"], [])
                self.assertEqual(track["position"], {"x": 0, "y": 0, "z": 0})
            else:
                self.assertEqual(sent, snapshot)
            Detecting.send(node, {**snapshot, "tracks": []})
            self.assertEqual(json.loads(node.detect_pub.publish.call_args.args[0].data)["tracks"], [])
