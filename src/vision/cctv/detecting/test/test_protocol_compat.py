"""Use the current VANGUARD receiver's real JSON validator in a source checkout."""
import importlib.util
import json
from pathlib import Path
import unittest
import uuid
from detecting.core import Session, Track, LOST


class ProtocolCompatibility(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        path = Path(__file__).resolve().parents[4] / "vanguard_interface/vanguard_interface/cctv_protocol.py"
        if not path.is_file():
            raise unittest.SkipTest("team receiver source not present")
        spec = importlib.util.spec_from_file_location("team_cctv_protocol", path)
        cls.protocol = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(cls.protocol)

    def test_tracking_lost_and_end_payloads(self):
        s = Session()
        self.assertEqual(s.consider([Track(7, (0, 0, 100, 100), .9)],
                                    [((10, 10, 20, 20), .8)], 0., 100), 7)
        s.update(.1, 200, 7, (1., 2.), True)
        sid = s.active[0]
        payload = self.protocol.decode_detection(json.dumps(s.snapshot(.1, 200), allow_nan=False))
        self.assertTrue(payload["tracks"][0]["position_valid"])
        self.assertEqual(payload["tracks"][0]["situation_id"], sid)
        payload = self.protocol.decode_detection(json.dumps(s.snapshot(1.2, 300), allow_nan=False))
        self.assertEqual(payload["tracks"][0]["tracking_state"], LOST)
        self.assertFalse(payload["tracks"][0]["position_valid"])
        result = s.request({"request_id": str(uuid.uuid4()), "situation_id": sid})
        self.assertTrue(self.protocol.decode_end_response(json.dumps(result))["success"])
        payload = self.protocol.decode_detection(json.dumps(s.snapshot(1.3, 400), allow_nan=False))
        self.assertEqual(payload["tracks"], [])
