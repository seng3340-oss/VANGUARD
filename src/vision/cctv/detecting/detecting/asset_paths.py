"""Resolve packaged CCTV assets in either a source checkout or ROS install."""
from pathlib import Path

ASSET_FILES = {
    "person_model": "models/crowdhuman_v2_e50/weights/best.pt",
    "pose_model": "models/yolo26s_pose/weights/yolo26s-pose.pt",
    "handgun_model": "models/handgun_v1_yolo11s_e50/weights/best.pt",
    "calibration": "calibration/cam1/homography_v3_candidate.yaml",
    "map_yaml": "maps/SWAT_map/SWAT_map.yaml",
}


def asset_root():
    source = Path(__file__).resolve().parents[1] / "assets"
    if source.is_dir():
        return source
    try:
        from ament_index_python.packages import get_package_share_directory
        return Path(get_package_share_directory("detecting")) / "assets"
    except (ImportError, LookupError):
        return source


def asset_paths(root=None):
    root = asset_root() if root is None else Path(root)
    return {key: root / relative for key, relative in ASSET_FILES.items()}


def default_pose_model():
    return asset_paths()["pose_model"]
