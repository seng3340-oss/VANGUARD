"""Offline video replay of the existing CCTV pipeline; no ROS transport."""
import argparse
from contextlib import nullcontext
import json
import math
from pathlib import Path
from time import perf_counter

from .core import LOST, OCCLUDED, TRACKING, Session
from .vision import Vision
from .pose_association import DEFAULT_MAX_DISTANCE_PX
from .asset_paths import asset_paths, default_pose_model


STATE_NAMES = {TRACKING: "TRACKING", OCCLUDED: "OCCLUDED", LOST: "LOST"}


class VideoVision(Vision):
    """Use the same models, tracker and map processing with a file source."""
    def __init__(self, params, video_path, *, map_enabled):
        """실제 모델 및 지도 처리 모듈을 재사용하며 입력 영상만 파일로 지정한다."""
        self.video_path = Path(video_path)
        if not self.video_path.is_file():
            raise FileNotFoundError(self.video_path)
        super().__init__(params, map_enabled=map_enabled, history_limit=None)

    def open_capture(self):
        """실시간 카메라 대신 로컬 녹화 영상을 연다."""
        return self.cv.VideoCapture(str(self.video_path))


def positive(value):
    """CLI 인자가 유한한 양수인지 검증한다."""
    number = float(value)
    if not math.isfinite(number) or number <= 0:
        raise argparse.ArgumentTypeError("must be a finite positive number")
    return number


def unit_conf(value):
    """CLI 신뢰도 인자가 0 초과 1 이하인지 검증한다."""
    number = positive(value)
    if number > 1:
        raise argparse.ArgumentTypeError("must be in (0, 1]")
    return number


def run_video(vision, fps, report=None, max_frames=None, *, log=print, pose_max_distance_px=DEFAULT_MAX_DISTANCE_PX):
    """Process each decoded frame once, using the source's nominal FPS for timing."""
    if not math.isfinite(fps) or fps <= 0:
        raise ValueError("video FPS unavailable; specify --fps")
    session = Session(pose_max_distance_px=pose_max_distance_px)
    frame_index = 0
    valid_frames = 0
    state = "WAIT_DETECTION"
    selection_count = 0
    started = perf_counter()
    selected_frame = None
    while max_frames is None or frame_index < max_frames:
        frame = vision.read()
        if frame is None:
            break
        frame_start = perf_counter()
        # 녹화 영상 기준 시각과 실제 처리 시간(perf_counter)을 구분한다.
        now = frame_index / fps
        ns = round(now * 1_000_000_000)
        tracks, objects = vision.infer(frame)
        selected = session.consider(tracks, objects, now, ns)
        if selected is not None:
            selection_count += 1
            selected_frame = frame_index
            log(f"[SELECTED] frame={frame_index} time={now:.3f}s track_id={selected}")
        eligible = None if session.lost else session.active
        chosen, xy = vision.measure(now, eligible, tracks)
        session.update(now, ns, chosen.ident if chosen else None, xy, chosen is not None)
        snapshot = session.snapshot(now, ns)
        active_track = snapshot["tracks"][0] if snapshot["tracks"] else None
        new_state = STATE_NAMES[active_track["tracking_state"]] if active_track else "WAIT_DETECTION"
        if new_state != state:
            log(f"[STATE] frame={frame_index} time={now:.3f}s {state} -> {new_state}")
        state = new_state
        valid = bool(active_track and active_track["position_valid"])
        valid_frames += int(valid)
        elapsed_ms = (perf_counter() - frame_start) * 1000
        track_id = session.active[1] if session.active else None
        # 동일 프레임의 상태·좌표와 처리 시간 기록. ROS 통신은 실행하지 않는다.
        if report is not None:
            record = dict(frame_index=frame_index, video_time_sec=now, state=state,
                          selected_track_id=track_id, person_count=len(tracks),
                          object_count=len(objects), position_valid=valid,
                          processing_ms=round(elapsed_ms, 3), detection=snapshot,
                          selection_reason=session.selection_reason,
                          initial_observation_count=session.initial.count,
                          initial_distance_px=session.selection_distance_px if session.active is None or selected is not None else None,
                          pose_max_distance_px=session.pose_max_distance_px)
            if getattr(vision, "map_display", None) is not None:
                record["map_display"] = vision.map_display
            report.write(json.dumps(record, allow_nan=False) + "\n")
        label = f"VIDEO {now:.2f}s | {state} | ID {track_id if track_id is not None else '-'} | Q quit"
        if session.active is None:
            label += f"\n{session.selection_reason} {session.initial.count}/5"
            if session.selection_distance_px is not None:
                label += f" | d={session.selection_distance_px:.1f}/{session.pose_max_distance_px:g}px"
        displayed = vision.show(frame, tracks, objects, None if session.lost else session.active, status=label)
        frame_index += 1
        if not displayed:
            break
    elapsed = perf_counter() - started
    if frame_index == 0:
        raise RuntimeError("no readable video frames")
    summary = dict(frames=frame_index, source_fps=fps, selected_track_id=session.active[1] if session.active else None,
                   selection_count=selection_count, selected_frame=selected_frame, final_state=state,
                   valid_position_frames=valid_frames, processing_fps=round(frame_index/elapsed, 2) if elapsed > 0 else None)
    log("[SUMMARY] " + json.dumps(summary, ensure_ascii=False))
    return summary


def make_parser():
    """오프라인 영상 시험용 CLI 인자와 기본값을 정의한다."""
    parser = argparse.ArgumentParser(description="Replay a local video through the CCTV algorithm (no ROS).")
    parser.add_argument("--video", type=Path, required=True)
    packaged = asset_paths()
    parser.add_argument("--person-model", "--pose-model", dest="person_model", type=Path, default=default_pose_model(),
                        help="tested YOLO26s-Pose checkpoint (legacy option name retained)")
    parser.add_argument("--handgun-model", type=Path, default=packaged["handgun_model"])
    parser.add_argument("--calibration", type=Path, help="required with --map-yaml for map coordinates")
    parser.add_argument("--map-yaml", type=Path)
    parser.add_argument("--no-map", action="store_true", help="disable packaged map for detection-only replay")
    parser.add_argument("--full-map", action="store_true", help="compatibility option; full free-space map is now the default")
    parser.add_argument("--occlusion-roi", type=Path)
    parser.add_argument("--device", default="0")
    parser.add_argument("--person-conf", type=unit_conf, default=.1)
    parser.add_argument("--person-iou", type=unit_conf, default=.7)
    parser.add_argument("--object-conf", type=unit_conf, default=.35)
    parser.add_argument("--pose-max-distance-px", type=positive, default=DEFAULT_MAX_DISTANCE_PX,
                        help="initial wrist-to-prop center distance in source pixels")
    parser.add_argument("--fps", type=positive, help="override the video's nominal FPS")
    parser.add_argument("--no-gui", action="store_true")
    parser.add_argument("--report", type=Path, help="optional per-frame JSONL report")
    parser.add_argument("--max-frames", type=int, help="stop after this many frames")
    return parser


def main(argv=None):
    """입력 인자 검증, 영상 시험 실행 및 결과 파일/자원 정리를 담당한다."""
    parser = make_parser()
    args = parser.parse_args(argv)
    if args.no_map and (args.calibration or args.map_yaml):
        parser.error("--no-map cannot be combined with explicit map files")
    if not args.no_map and not args.calibration and not args.map_yaml:
        packaged = asset_paths()
        if packaged["calibration"].is_file() and packaged["map_yaml"].is_file():
            args.calibration, args.map_yaml = packaged["calibration"], packaged["map_yaml"]
    if bool(args.calibration) != bool(args.map_yaml):
        parser.error("--calibration and --map-yaml must be supplied together")
    if args.full_map and not args.calibration:
        parser.error("--full-map requires map calibration")
    if args.occlusion_roi and not args.calibration:
        parser.error("--occlusion-roi requires map calibration")
    if args.max_frames is not None and args.max_frames <= 0:
        parser.error("--max-frames must be positive")
    if args.report and args.report.resolve() == args.video.resolve():
        parser.error("--report must not overwrite the input video")
    params = vars(args).copy()
    params["show_gui"] = not args.no_gui
    map_enabled = bool(args.calibration)
    vision = VideoVision(params, args.video, map_enabled=map_enabled)
    try:
        fps = args.fps if args.fps is not None else float(vision.cap.get(vision.cv.CAP_PROP_FPS))
        if args.report:
            args.report.parent.mkdir(parents=True, exist_ok=True)
        with args.report.open("x", encoding="utf-8") if args.report else nullcontext(None) as report:
            run_video(vision, fps, report, args.max_frames, pose_max_distance_px=args.pose_max_distance_px)
    finally:
        vision.close()


if __name__ == "__main__":
    main()
