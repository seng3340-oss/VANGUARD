"""Portable asset paths and copy behavior with synthetic fixtures."""
import importlib.util
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from PIL import Image
import yaml

from detecting.asset_paths import asset_paths, default_pose_model
from detecting.map_core import sha


PACKAGE = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("prepare_assets", PACKAGE / "tools/prepare_assets.py")
prepare_assets = importlib.util.module_from_spec(spec)
spec.loader.exec_module(prepare_assets)


class AssetTests(unittest.TestCase):
    def test_portable_copy_preserves_yaml_references(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            source = root / "source"
            target = root / "assets"
            src = {k: source / v for k, v in prepare_assets.SOURCE_FILES.items()}
            for path in src.values():
                path.parent.mkdir(parents=True, exist_ok=True)
            src["person_model"].write_bytes(b"synthetic person")
            src["pose_model"].write_bytes(b"synthetic pose")
            src["handgun_model"].write_bytes(b"synthetic object")
            pgm = src["map_yaml"].parent / "raster" / "map.pgm"
            pgm.parent.mkdir()
            Image.new("L", (100, 100), 255).save(pgm)
            ref = src["calibration"].parent.parent / "reference" / "ref.png"
            ref.parent.mkdir()
            Image.new("RGB", (640, 480)).save(ref)
            src["map_yaml"].write_text(yaml.safe_dump(dict(image="raster/map.pgm", resolution=.1,
                origin=[0, 0, 0], free_thresh=.2, occupied_thresh=.65, negate=0)))
            src["calibration"].write_text(yaml.safe_dump(dict(map_frame="map",
                map_yaml_sha256=sha(src["map_yaml"]), map_pgm_sha256=sha(pgm),
                reference_image="../reference/ref.png", reference_sha256=sha(ref),
                image_size=[640,480], homography=[[.01,0,0],[0,.01,0],[0,0,1]],
                valid_image_polygon=[[50,50],[550,50],[550,450],[50,450]])))
            hashes = {k:sha(src[k]) for k in prepare_assets.EXPECTED}
            with patch.dict(prepare_assets.EXPECTED, hashes, clear=True):
                prepare_assets.prepare(source, target)
                prepare_assets.prepare(source, target)
                paths = asset_paths(target)
                self.assertEqual(paths["calibration"].read_bytes(), src["calibration"].read_bytes())
                self.assertEqual(paths["map_yaml"].read_bytes(), src["map_yaml"].read_bytes())
                self.assertEqual(len(prepare_assets.manifest(target)), 7)
                self.assertEqual(paths["pose_model"].read_bytes(), src["pose_model"].read_bytes())
                with patch("detecting.asset_paths.asset_root", return_value=target):
                    self.assertEqual(default_pose_model(), paths["pose_model"])
                prepare_assets.check(paths)
                paths["pose_model"].write_bytes(b"changed")
                with self.assertRaises(ValueError):
                    prepare_assets.check(paths)
                paths["pose_model"].write_bytes(src["pose_model"].read_bytes())
                paths["person_model"].write_bytes(b"changed")
                with self.assertRaises(ValueError):
                    prepare_assets.check(paths)
                with self.assertRaises(FileExistsError):
                    prepare_assets.prepare(source, target)

    def test_asset_escape_rejected(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp) / "assets"
            with self.assertRaises(ValueError):
                prepare_assets.inside(root, root / ".." / "outside")
