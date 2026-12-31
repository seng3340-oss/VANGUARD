"""Check the received assets offline and print ROS parameters for the installed CCTV node."""
import argparse
from pathlib import Path
import sys

import yaml
from detecting.map_core import Floor, sha


# Approved model files in the CCTV team's detecting.vision.Vision loader.
WEIGHTS = {
    "person_model": "a6d74eadcf034257640df73f60ac917f8423746b9c4c9dcb3651a037bb7d0fd9",
    "handgun_model": "70de2cb1875c85cfe373d6dea6d1a6a6e83b45652ae919032a8a6d4f68361933",
}


def check(bundle, local_map):
    if not bundle.is_dir():
        raise ValueError(f"압축을 푼 폴더를 찾을 수 없습니다: {bundle}")
    weights = {}
    for path in sorted(bundle.rglob("*.pt")):
        digest = sha(path)
        for name, expected in WEIGHTS.items():
            if digest == expected:
                weights[name] = str(path)
    missing = [name for name in WEIGHTS if name not in weights]
    if missing:
        raise ValueError("SHA-256이 일치하는 모델이 없습니다: " + ", ".join(missing))

    calibrations = list(bundle.rglob("homography_v3_candidate.yaml"))
    if len(calibrations) != 1:
        raise ValueError(f"homography_v3_candidate.yaml을 하나만 포함해야 합니다. 발견 {len(calibrations)}개")
    calibration = calibrations[0]
    spec = yaml.safe_load(calibration.read_text())
    if not isinstance(spec, dict) or not spec.get("map_yaml_sha256"):
        raise ValueError(f"보정 YAML에 map_yaml_sha256이 없습니다: {calibration}")
    maps = [local_map, *sorted(bundle.rglob("*.yaml")), *sorted(bundle.rglob("*.yml"))]
    errors = []
    for path in dict.fromkeys(maps):
        if not path.is_file() or sha(path) != spec["map_yaml_sha256"]:
            continue
        try:
            floor = Floor(calibration, path)
        except (ValueError, OSError, KeyError, TypeError, yaml.YAMLError) as exc:
            errors.append(f"{path}: {exc}")
            continue
        print(f"PASS 모델 2개, 지도 YAML·PGM, 기준 이미지, 보정 행렬 / 해상도 {floor.size}", file=sys.stderr)
        for name, value in {**weights, "calibration": calibration, "reference": floor.reference, "map_yaml": path}.items():
            print(f"  {name} = {value}", file=sys.stderr)
        return {**weights, "calibration": str(calibration), "map_yaml": str(path)}
    if errors:
        raise ValueError("\n".join(errors))
    raise ValueError("보정 YAML의 해시와 일치하는 지도 YAML이 없습니다. 대응하는 YAML·PGM 쌍을 요청하세요.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bundle", type=Path)
    parser.add_argument("--local-map", type=Path, default=Path.home() / "Downloads/SWAT_map.yaml")
    opts = parser.parse_args()
    try:
        values = check(opts.bundle.resolve(), opts.local_map.resolve())
    except (OSError, ValueError, KeyError, TypeError, yaml.YAMLError) as error:
        parser.exit(1, f"검사 실패: {error}\n")
    print(yaml.safe_dump({"/**": {"ros__parameters": values}}, sort_keys=False), end="")
