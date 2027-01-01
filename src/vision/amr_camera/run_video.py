"""저장한 영상으로 전체 과정을 확인한다. 로봇 없이 실행할 수 있다.

python run_video.py 영상.mp4 --out runs/확인
결과: summary.md (수치표), run.log (판단이 바뀐 순간), frames.jsonl (사진마다 한 줄), result.mp4 (상자와 수치를 그린 영상)
"""
import argparse
import json
import time
from pathlib import Path

import cv2
import numpy as np

from amr_camera.detector import RFDetrDetector, YoloDetector
from amr_camera.pipeline import Pipeline
from amr_camera.settings import IMAGE_SIZE
from video_check.event_log import EventLog
from video_check.panel import Panel
from video_check.totals import Totals

MODELS = Path(__file__).parent / "models"


def box_row(box):
    return {"label": box.label, "score": round(box.score, 3), "xyxy": [round(v, 1) for v in box.xyxy]}


def result_row(number, result, ms):
    return {
        "frame": number,
        "time": round(result.time, 3),
        "alert": result.alert.value,
        "objects": [box_row(box) for box in result.objects],
        "confirmed": result.confirmed,
        "gun_state": result.gun_state.value,
        "gun": box_row(result.gun) if result.gun else None,
        "gun_estimated": result.gun_estimated,
        "sharpness": None if result.sharpness is None else round(result.sharpness, 2),
        "gun_votes": result.gun_votes,
        "ms": round(ms, 1),
    }


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("video", type=Path)
    parser.add_argument("--objects", type=Path, default=MODELS / "objects_yolo11s.pt", help="1차 모델 (YOLO11s)")
    parser.add_argument("--gun", type=Path, default=MODELS / "gun_rfdetr_s.pth", help="총 모델 (RF-DETR-S)")
    parser.add_argument("--out", type=Path, default=Path("runs/video"))
    return parser.parse_args()


def load_models(objects: Path, gun: Path):
    models = YoloDetector(objects), RFDetrDetector(gun)
    for model in models:  # 첫 실행은 준비 때문에 느려서 시간을 재기 전에 한 번 돌림
        model(np.zeros((IMAGE_SIZE, IMAGE_SIZE, 3), np.uint8))
    return models


def read_frames(video):
    """영상의 사진을 차례로 (번호, RGB 사진) 으로 돌려준다."""
    number = 0
    while True:
        ok, bgr = video.read()
        if not ok:
            return
        yield number, cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
        number += 1


def check_video(video, pipeline: Pipeline, out: Path) -> Totals:
    """사진마다 판단하고, 결과를 out 폴더에 기록한다. 처리 시간에는 판단만 넣고 그리기와 저장은 뺀다."""
    fps = video.get(cv2.CAP_PROP_FPS)
    totals = Totals(fps)
    panel, writer = Panel(totals), None
    with open(out / "frames.jsonl", "w") as rows, open(out / "run.log", "w") as log:
        events = EventLog(log)
        for number, rgb in read_frames(video):
            start = time.perf_counter()
            result = pipeline(rgb, number / fps)
            ms = 1000 * (time.perf_counter() - start)
            totals.add(result, ms)
            events.add(number, result)
            rows.write(json.dumps(result_row(number, result, ms), ensure_ascii=False) + "\n")
            page = cv2.cvtColor(panel.draw(rgb, result, ms), cv2.COLOR_RGB2BGR)
            if writer is None:
                size = page.shape[1], page.shape[0]
                writer = cv2.VideoWriter(str(out / "result.mp4"), cv2.VideoWriter_fourcc(*"mp4v"), fps, size)
            writer.write(page)
    if writer:
        writer.release()
    return totals


def main():
    args = parse_args()
    video = cv2.VideoCapture(str(args.video))
    if not video.isOpened():
        raise SystemExit(f"영상을 열 수 없음: {args.video}")
    args.out.mkdir(parents=True, exist_ok=True)
    totals = check_video(video, Pipeline(*load_models(args.objects, args.gun)), args.out)
    report = totals.report(args.video.stem)
    (args.out / "summary.md").write_text(report)
    print(report)
    print(f"{totals.frames}장 처리 -> {args.out}")


if __name__ == "__main__":
    main()
