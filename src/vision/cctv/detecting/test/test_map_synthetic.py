import hashlib
import tempfile
import unittest
from pathlib import Path
from PIL import Image
import yaml
import numpy as np
from detecting.map_core import Floor,MetricEstimator,sha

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
