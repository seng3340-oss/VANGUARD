import io
import json
import unittest
from detecting.core import Track
from detecting.video_test import run_video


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
        self.a = Track(1, (0, 0, 100, 100), .9)
        self.b = Track(2, (110, 0, 200, 100), .9)
        self.obj_a = [((10, 10, 20, 20), .8)]
        self.obj_b = [((120, 10, 130, 20), .8)]

    def test_video_time_and_no_reselection_after_loss(self):
        frames = [
            ([self.a, self.b], []),
            ([self.a, self.b], self.obj_a),
            ([self.b], self.obj_b),
            ([self.b], self.obj_b),
            ([self.a, self.b], self.obj_b),
        ]
        report = io.StringIO()
        summary = run_video(MockVision(frames), 2., report, log=lambda _: None)
        data = [json.loads(line) for line in report.getvalue().splitlines()]
        self.assertEqual([r["video_time_sec"] for r in data], [0., .5, 1., 1.5, 2.])
        self.assertEqual([r["state"] for r in data],
                         ["WAIT_DETECTION", "TRACKING", "OCCLUDED", "LOST", "LOST"])
        self.assertEqual([r["selected_track_id"] for r in data], [None, 1, 1, 1, 1])
        self.assertEqual(summary["selection_count"], 1)
        self.assertEqual(summary["valid_position_frames"], 0)

    def test_map_coordinates_and_frame_limit(self):
        vision = MockVision([([self.a], self.obj_a)] * 3, coordinates=True)
        report = io.StringIO()
        summary = run_video(vision, 25., report, max_frames=2, log=lambda _: None)
        records = [json.loads(line) for line in report.getvalue().splitlines()]
        self.assertEqual(summary["frames"], 2)
        self.assertEqual(summary["valid_position_frames"], 2)
        self.assertEqual(records[0]["detection"]["tracks"][0]["position"], {"x":1., "y":2., "z":0.})
        self.assertEqual(len(vision.frames), 1)

    def test_bad_fps_and_empty_video(self):
        with self.assertRaises(ValueError):
            run_video(MockVision([]), float("nan"))
        with self.assertRaises(RuntimeError):
            run_video(MockVision([]), 25.)

    def test_first_detection_no_track(self):
        frames = [([], self.obj_a), ([self.a], self.obj_a), ([self.a], []), ([self.a], self.obj_a)]
        summary = run_video(MockVision(frames), 25., log=lambda _: None)
        self.assertEqual(summary["selected_frame"], 3)
        self.assertEqual(summary["selection_count"], 1)
