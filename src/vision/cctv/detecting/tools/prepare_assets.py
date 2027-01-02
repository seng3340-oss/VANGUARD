#!/usr/bin/env python3
"""Copy the original, hash-verified local lab assets into the ROS package."""
import argparse
import shutil
import sys
import tempfile
from pathlib import Path

import yaml

PACKAGE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE))
from detecting.asset_paths import asset_paths
from detecting.map_core import Floor, sha

EXPECTED = {
    "pose_model": "a083adb42303728ae14c4bd6bd56d80da46f82fb2564dbd6f31dcc92ea321646",
    "person_model": "a6d74eadcf034257640df73f60ac917f8423746b9c4c9dcb3651a037bb7d0fd9",
    "handgun_model": "70de2cb1875c85cfe373d6dea6d1a6a6e83b45652ae919032a8a6d4f68361933",
}
SOURCE_FILES = {
    "pose_model": "models/pretrained/yolo26s-pose.pt",
    "person_model": "training_ws/runs/train/crowdhuman_v2_e50/weights/best.pt",
    "handgun_model": "training_ws/runs/train/handgun_v1_yolo11s_e50/weights/best.pt",
    "calibration": "webcam_ws/calibration/cam1/homography_v3_candidate.yaml",
    "map_yaml": "webcam_ws/maps/SWAT_map/SWAT_map.yaml",
}


def linked_path(config, field):
    value = yaml.safe_load(config.read_text())[field]
    if not isinstance(value, str) or not value or Path(value).is_absolute():
        raise ValueError(f"{config}: {field} must be a relative path")
    return config.parent / value


def inside(root, path):
    resolved = path.resolve()
    if not resolved.is_relative_to(root.resolve()):
        raise ValueError(f"Asset reference escapes package: {path}")
    return resolved


def check(paths):
    for key, path in paths.items():
        if not path.is_file():
            raise FileNotFoundError(path)
        if key in EXPECTED and sha(path) != EXPECTED[key]:
            raise ValueError(f"Model hash mismatch: {path} (check Git LFS or source weights)")
    Floor(paths["calibration"], paths["map_yaml"])


def manifest(root):
    return {
        path.relative_to(root).as_posix(): sha(path)
        for path in sorted(root.rglob("*"))
        if path.is_file() and path.name != "SHA256SUMS"
    }


def prepare(source, destination):
    source_paths = {key: source / relative for key, relative in SOURCE_FILES.items()}
    check(source_paths)
    with tempfile.TemporaryDirectory(prefix=".assets-stage-", dir=destination.parent) as tmp:
        stage = Path(tmp) / "assets"
        target_paths = asset_paths(stage)
        pairs = [(source_paths[key], target_paths[key]) for key in SOURCE_FILES]
        for key, field in (("calibration", "reference_image"), ("map_yaml", "image")):
            # Copy the linked file at exactly the relative path declared in the YAML.
            relative = linked_path(source_paths[key], field).relative_to(source_paths[key].parent)
            pairs.append((linked_path(source_paths[key], field),
                          target_paths[key].parent / relative))
        copied = {}
        for origin, target in pairs:
            target = inside(stage, target)
            digest = sha(origin)
            if target in copied and copied[target] != digest:
                raise ValueError(f"Conflicting asset destination: {target}")
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(origin, target)
            if sha(target) != digest:
                raise IOError(f"Copy verification failed: {target}")
            copied[target] = digest
        check(target_paths)
        sums = manifest(stage)
        (stage / "SHA256SUMS").write_text(
            "".join(f"{digest}  {name}\n" for name, digest in sums.items())
        )
        if destination.exists():
            if manifest(destination) != sums:
                raise FileExistsError(f"Existing assets differ; will not overwrite: {destination}")
            # Identical assets may have been copied previously. Refresh only the manifest.
            shutil.copy2(stage / "SHA256SUMS", destination / "SHA256SUMS")
        else:
            stage.rename(destination)
    print(f"Verified {len(sums)} assets at {destination}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=Path, default=Path.home() / "ROKEY_Webcam")
    parser.add_argument("--check", action="store_true", help="verify existing package assets only")
    args = parser.parse_args()
    destination = PACKAGE / "assets"
    try:
        if args.check:
            check(asset_paths(destination))
            sums_file = destination / "SHA256SUMS"
            if sums_file.is_file():
                expected = dict((name, digest) for digest, name in
                                (line.split("  ", 1) for line in sums_file.read_text().splitlines()))
                if manifest(destination) != expected:
                    raise ValueError("Packaged asset manifest differs")
            print(f"Assets verified: {destination}")
        else:
            prepare(args.source.expanduser().resolve(), destination)
    except (OSError, ValueError, KeyError) as exc:
        parser.exit(1, f"Asset preparation failed: {exc}\n")


if __name__ == "__main__":
    main()
