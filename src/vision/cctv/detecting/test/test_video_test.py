import io
import json
import unittest
from detecting.core import Track
from detecting.pose_association import Wrist
from detecting.video_test import run_video, make_parser


class MockVision:
    """Deterministic decoded frames without cv2, GPU or model files."""
    def __init__(self, frames, *, coordinates=False):
        self.frames = list(frames)
        self.coordinates = coordinates
        self.shown = []

    def read(self):
        return self.frames.pop(0) if self.frames else None

    def infer(self, frame):
        return frame

    def measure(self, now, active, tracks):
        selected = next((t for t in tracks if active and t.ident == active[1]), None)
        return selected, (1., 2.) if selected and self.coordinates else None

    def show(self, frame, tracks, objects, active, *, status):
        self.shown.append((active, status))
        return True


class VideoReplayTests(unittest.TestCase):
    def setUp(self):
        self.a = Track(1, (0, 0, 100, 100), .9, (Wrist(15,15,.9),))
        self.b = Track(2, (110, 0, 200, 100), .9, (Wrist(125,15,.9),))
        self.obj_a = [((10, 10, 20, 20), .8)]
        self.obj_b = [((120, 10, 130, 20), .8)]

    def test_video_time_and_no_reselection_after_loss(self):
        frames = [([self.a, self.b], [])] + [([self.a,self.b],self.obj_a)]*5 + [
            ([self.b], self.obj_b), ([self.b], self.obj_b), ([self.a,self.b],self.obj_b)]
        report = io.StringIO()
        summary = run_video(MockVision(frames), 2., report, log=lambda _: None)
        data = [json.loads(line) for line in report.getvalue().splitlines()]
        self.assertEqual([r["video_time_sec"] for r in data], [i*.5 for i in range(9)])
        self.assertEqual([r["state"] for r in data],
                         ["WAIT_DETECTION"]*5 + ["TRACKING", "OCCLUDED", "LOST", "LOST"])
        self.assertEqual([r["selected_track_id"] for r in data], [None]*5+[1]*4)
        self.assertEqual(summary["selection_count"], 1)
        self.assertEqual(summary["valid_position_frames"], 0)

    def test_map_coordinates_and_frame_limit(self):
        vision = MockVision([([self.a], self.obj_a)] * 6, coordinates=True)
        report = io.StringIO()
        summary = run_video(vision, 25., report, max_frames=5, log=lambda _: None)
        records = [json.loads(line) for line in report.getvalue().splitlines()]
        self.assertEqual(summary["frames"], 5)
        self.assertEqual(summary["valid_position_frames"], 1)
        self.assertEqual(records[4]["detection"]["tracks"][0]["position"], {"x":1., "y":2., "z":0.})
        self.assertEqual(len(vision.frames), 1)

    def test_map_display_report_matches_valid_position(self):
        vision = MockVision([([self.a], self.obj_a)]*5, coordinates=True)
        vision.map_display = dict(source="OBSERVED", region="VALID",
                                  x=1., y=2., valid=True)
        report = io.StringIO()
        summary = run_video(vision, 25., report, log=lambda _: None)
        record = json.loads(report.getvalue().splitlines()[-1])
        self.assertEqual(record["map_display"], vision.map_display)
        self.assertTrue(record["position_valid"])
        self.assertEqual(summary["valid_position_frames"],1)

    def test_invalid_display_does_not_add_position(self):
        vision = MockVision([([self.a], self.obj_a)])
        vision.map_display = dict(source="INVALID", region="INVALID",
                                  x=None, y=None, valid=False)
        report = io.StringIO()
        summary = run_video(vision, 25., report, log=lambda _: None)
        record = json.loads(report.getvalue().splitlines()[-1])
        self.assertFalse(record["position_valid"])
        self.assertFalse(record["map_display"]["valid"])
        self.assertEqual(summary["valid_position_frames"],0)

    def test_full_map_cli_preserves_legacy_command(self):
        parser=make_parser()
        args=["--video","a.mp4","--person-model","p.pt","--handgun-model","h.pt"]
        self.assertFalse(parser.parse_args(args).full_map)
        self.assertTrue(parser.parse_args(args+["--full-map"]).full_map)

    def test_bad_fps_and_empty_video(self):
        with self.assertRaises(ValueError):
            run_video(MockVision([]), float("nan"))
        with self.assertRaises(RuntimeError):
            run_video(MockVision([]), 25.)

    def test_first_detection_no_track(self):
        frames = [([], self.obj_a), ([self.a], self.obj_a), ([self.a], [])] + [([self.a], self.obj_a)]*5
        summary = run_video(MockVision(frames), 25., log=lambda _: None)
        self.assertEqual(summary["selected_frame"], 7)
        self.assertEqual(summary["selection_count"], 1)
