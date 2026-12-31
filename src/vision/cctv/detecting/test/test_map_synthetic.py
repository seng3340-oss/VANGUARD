import hashlib
import tempfile
import unittest
from pathlib import Path
from PIL import Image
import yaml
import numpy as np
from detecting.map_core import Floor,MetricEstimator,sha
from detecting.core import Track
from detecting.vision import Vision

class TestMap(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory();self.addCleanup(self.tmp.cleanup)
        d=Path(self.tmp.name)
        self.map=d/"map.yaml";pgm=d/"map.pgm";ref=d/"ref.png";self.cal=d/"cal.yaml"
        im=Image.new("L",(100,100),255);im.putpixel((20,79),0);im.save(pgm)
        Image.new("RGB",(640,480)).save(ref)
        self.map.write_text(yaml.safe_dump(dict(image="map.pgm",resolution=.1,origin=[0,0,0],
                                   free_thresh=.2,occupied_thresh=.65,negate=0)))
        self.cal.write_text(yaml.safe_dump(dict(map_frame="map",map_yaml_sha256=sha(self.map),
                            map_pgm_sha256=sha(pgm),reference_image="ref.png",reference_sha256=sha(ref),
                            image_size=[640,480],homography=[[.01,0,0],[0,.01,0],[0,0,1]],
                            valid_image_polygon=[[50,50],[550,50],[550,450],[50,450]])))
        self.floor=Floor(self.cal,self.map)
    def test_metric_and_clip(self):
        p,why=self.floor.measurement((90,90,110,200),.9)
        self.assertEqual(why,"floor_observation");np.testing.assert_allclose(p,[1.,2.])
        self.assertIsNone(self.floor.measurement((0,20,30,100),.9)[0])
        self.assertIsNone(self.floor.measurement((195,100,215,205),.9)[0])
    def test_prediction_never_valid(self):
        e=MetricEstimator(self.floor)
        for i in range(5):
            r=e.step(i*.04,(1,7),True,np.array([1.,2.]),"obs")
        self.assertTrue(r["map_valid"])
        r=e.step(.20,(1,7),True,None,"missing")
        self.assertFalse(r["map_valid"]);self.assertFalse(r["control_valid"])
    def test_full_map_display_is_separate_from_valid_position(self):
        # Outside the calibration hull, but in a visible free map cell.
        track=Track(7,(20,90,40,200),.9)
        for full_map in (False,True):
            with self.subTest(full_map=full_map):
                v=Vision.__new__(Vision)
                v.floor=Floor(self.cal,self.map,full_map=full_map)
                v.est=MetricEstimator(v.floor)
                v.full_map=full_map
                v.previous=v.previous_time=v.token=None
                v.map_display=None
                v.history=[]
                v.display_history=[]
                chosen,xy=v.measure(0.,(1,7),[track])
                self.assertEqual(chosen,track)
                self.assertIsNone(xy)
                if full_map:
                    self.assertEqual(v.map_display["source"],"EXTRAPOLATED")
                    self.assertTrue(v.map_display["valid"])
                    np.testing.assert_allclose([v.map_display["x"],v.map_display["y"]],[.3,2.])
                    self.assertEqual(len(v.display_history),1)
                    v.measure(.04,(1,7),[])
                    self.assertFalse(v.map_display["valid"])
                    self.assertIsNone(v.display_history[-1])
                else:
                    self.assertIsNone(v.map_display)
                    self.assertEqual(v.history,[None])

    def test_full_map_rejects_nonfree_and_clipped_boxes(self):
        floor=Floor(self.cal,self.map,full_map=True)
        self.assertIsNone(floor.measurement((195,100,215,205),.9)[0])
        self.assertIsNone(floor.measurement((0,20,30,100),.9)[0])

    def test_map_hash(self):
        self.map.write_text(self.map.read_text()+"\n")
        with self.assertRaises(ValueError):Floor(self.cal,self.map)


class TestFileDigest(unittest.TestCase):
    def test_streaming_hash_matches_original(self):
        """스트림 해시와 기존 전체 파일 해시가 동일한지 확인한다."""
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "digest.bin"
            for payload in (b"", b"abc", bytes(range(256)) * 8193):
                with self.subTest(size=len(payload)):
                    path.write_bytes(payload)
                    self.assertEqual(sha(path), hashlib.sha256(path.read_bytes()).hexdigest())
