"""Live camera input, detection, and visualization."""
from pathlib import Path
import math
import tempfile
from .core import Track, valid_box
from .pose_association import Wrist, WRIST_CONFIDENCE
from .map_core import Floor, MetricEstimator, sha

def pose_tracks(result):
    """Keep tracker IDs and COCO keypoints aligned by model result row."""
    b = result.boxes
    if b is None or b.id is None:
        return []
    ids = b.id.cpu().tolist()
    boxes = b.xyxy.cpu().tolist()
    confs = b.conf.cpu().tolist()
    k = result.keypoints
    data = k.data.cpu().tolist() if k is not None else []
    if len(ids) != len(boxes) or len(ids) != len(confs) or (data and len(data) != len(ids)):
        raise RuntimeError("Track/keypoint row mismatch")
    tracks = []
    for j, (ident, box, conf) in enumerate(zip(ids, boxes, confs)):
        if not (math.isfinite(ident) and ident >= 0 and int(ident) == ident and
                valid_box(box) and math.isfinite(conf)):
            continue
        wrists = []
        if data and len(data[j]) >= 11:
            for idx, side in ((9, "L"), (10, "R")):
                row = data[j][idx]
                if len(row) >= 3:
                    wrists.append(Wrist(float(row[0]), float(row[1]), float(row[2]), side))
        tracks.append(Track(int(ident), tuple(box), conf, tuple(wrists)))
    return tracks


def wrist_markers(wrists, width, height):
    """Return drawable COCO wrist markers; never draw missing (0,0) points."""
    for w in wrists:
        if not (math.isfinite(w.x) and math.isfinite(w.y) and math.isfinite(w.confidence)):
            continue
        if not (0 <= w.x < width and 0 <= w.y < height and 0 < w.confidence <= 1):
            continue
        if w.x == 0 and w.y == 0:
            continue
        yield (int(w.x), int(w.y)), w.side or "?", w.confidence, w.confidence >= WRIST_CONFIDENCE



class Vision:
    """카메라 입력, 모델 추론, 지도 투영 및 로컬 시각화를 담당하는 모듈."""
    def __init__(self, p, *, map_enabled=True, history_limit=300):
        """보정 자료, 가중치 무결성, 클래스 설정, 추적기 및 영상 입력을 초기화한다."""
        import cv2
        import numpy as np
        import yaml
        import ultralytics
        from ultralytics import YOLO
        self.cv, self.np = cv2, np
        self.p = p
        self.history_limit = history_limit
        self.map_display = None
        self.floor = Floor(p["calibration"], p["map_yaml"], p["occlusion_roi"] or None) if map_enabled else None
        self.est = MetricEstimator(self.floor) if self.floor is not None else None
        # 학습·검증한 모델과 실제 적용 모델의 일치 여부를 시작 시 확인한다.
        for name in ("person_model", "handgun_model"):
            if not Path(p[name]).is_file():
                raise FileNotFoundError(p[name])
        if sha(p["person_model"]) != "a083adb42303728ae14c4bd6bd56d80da46f82fb2564dbd6f31dcc92ea321646":
            raise ValueError("person model differs from tested YOLO26s-Pose R1")
        if sha(p["handgun_model"]) != "70de2cb1875c85cfe373d6dea6d1a6a6e83b45652ae919032a8a6d4f68361933":
            raise ValueError("handgun model differs from the supplied E50 best.pt")
        self.person, self.handgun = YOLO(p["person_model"]), YOLO(p["handgun_model"])
        if self.person.task != "pose" or str(self.person.names[0]).lower() != "person":
            raise ValueError("person model must be Pose with class 0 person")
        if self.handgun.task != "detect" or len(self.handgun.names) != 1:
            raise ValueError("expected single-class handgun model")
        self.tmp = tempfile.TemporaryDirectory()
        # 설치된 라이브러리 기본 설정에 기존 프로젝트 설정만 덮어쓴다.
        cfg = yaml.safe_load((Path(ultralytics.__file__).parent/"cfg/trackers/botsort.yaml").read_text())
        cfg.update(track_high_thresh=.35, new_track_thresh=.45, with_reid=False)
        self.cfg = str(Path(self.tmp.name)/"bot_t3.yaml")
        Path(self.cfg).write_text(yaml.safe_dump(cfg))
        self.cap = self.open_capture()
        if not self.cap.isOpened():
            self.close()
            raise RuntimeError("source unavailable")
        self.previous = None
        self.previous_time = None
        self.token = None
        self.history = []
        if p["show_gui"]:
            try:
                cv2.namedWindow("CCTV lab")
            except Exception:
                self.close()
                raise

    def open_capture(self):
        """Live webcam path. Offline tests override this method."""
        cap = self.cv.VideoCapture(self.p["camera"])
        cap.set(self.cv.CAP_PROP_FRAME_WIDTH,self.floor.size[0])
        cap.set(self.cv.CAP_PROP_FRAME_HEIGHT,self.floor.size[1])
        cap.set(self.cv.CAP_PROP_FPS,25)
        return cap

    def read(self):
        """프레임을 읽고 보정 당시의 원본 해상도와 일치하는지 검사한다."""
        ok, frame = self.cap.read()
        if not ok:
            return None
        if self.floor is not None and tuple(frame.shape[1::-1]) != self.floor.size:
            raise ValueError("native frame does not match calibration")
        return frame

    def infer(self,frame):
        """동일 영상에서 사람 추적 및 모형 물체 검출 결과를 각각 반환한다."""
        opts=dict(imgsz=640,device=self.p["device"],verbose=False)
        result=self.person.track(frame,persist=True,tracker=self.cfg,classes=[0],
                                 conf=self.p["person_conf"],iou=self.p["person_iou"],**opts)[0]
        tracks=pose_tracks(result)
        if len({t.ident for t in tracks}) != len(tracks):
            raise RuntimeError("duplicate track ID")
        g=self.handgun.predict(frame,conf=self.p["object_conf"],**opts)[0].boxes
        objects=[]
        if g is not None:
            boxes, confs = g.xyxy.cpu().tolist(), g.conf.cpu().tolist()
            if len(boxes) != len(confs):
                raise RuntimeError("Prop box/confidence row mismatch")
            objects=[(tuple(box),conf) for box,conf in zip(boxes,confs)]
        return tracks,objects

    def measure(self, now, active, tracks):
        """선택 상태에 해당하는 관측값을 지도 모듈에 전달하고 관측 좌표만 반환한다."""
        chosen=next((t for t in tracks if active and t.ident==active[1]),None)
        if self.floor is None:
            return chosen,None
        if active!=self.token:
            self.est.reset()
            self.previous=None
            self.previous_time=None
            if active is not None or self.history_limit is not None:
                self.history=[]
            self.token=active
        obs,why=self.floor.measurement(chosen.box if chosen else None,chosen.confidence if chosen else 0,
                                       self.previous,math.inf if self.previous_time is None else now-self.previous_time)
        r=self.est.step(now,active,active is not None,obs,why)
        # 예측 결과는 실제 관측 좌표로 반환하지 않는다.
        if r["position_source"]=="OBSERVED" and chosen:
            self.previous,self.previous_time=chosen.box,now
            xy=(r["map_x"],r["map_y"])
        else:
            xy=None
        # 실시간 및 녹화 시험은 동일한 유효 좌표를 기록한다.
        self.map_display=dict(source=r["position_source"],region=r["map_region"],reason=r["map_reason"],
                              x=xy[0] if xy is not None else None,
                              y=xy[1] if xy is not None else None,valid=xy is not None)
        self.history.append(xy)
        if self.history_limit is not None:
            self.history=self.history[-self.history_limit:]
        return chosen,xy

    def show(self,frame,tracks,objects,active,*,status=None):
        """로컬 검토 화면에 검출 결과와 유효 관측 경로를 표시한다. ROS 영상과 별도이다."""
        if not self.p["show_gui"]:
            return True
        cv=self.cv
        image=frame.copy()
        for t in tracks:
            x1,y1,x2,y2=map(int,t.box)
            col=(0,200,0) if active and t.ident==active[1] else (255,140,0)
            cv.rectangle(image,(x1,y1),(x2,y2),col,2)
            cv.putText(image,f"person {t.ident}" + (" SELECTED" if active and t.ident==active[1] else ""),(x1,max(12,y1-3)),cv.FONT_HERSHEY_SIMPLEX,.45,col,1)
            h,width=image.shape[:2]
            for (x,y),side,conf,valid in wrist_markers(t.wrists,width,h):
                color=(255,220,0) if side=="L" else (220,0,255)
                if not valid:
                    color=(160,160,160)
                cv.circle(image,(x,y),6,(0,0,0),2)
                cv.circle(image,(x,y),4,color,-1 if valid else 1)
                label=f"{side} {conf:.2f}"
                tx=max(0,min(x+7,width-65))
                ty=max(12,y-7)
                cv.putText(image,label,(tx,ty),cv.FONT_HERSHEY_SIMPLEX,.4,(0,0,0),3)
                cv.putText(image,label,(tx,ty),cv.FONT_HERSHEY_SIMPLEX,.4,color,1)
        for box,conf in objects:
            if not valid_box(box) or not math.isfinite(conf):
                continue
            x1,y1,x2,y2=map(int,box)
            cv.rectangle(image,(x1,y1),(x2,y2),(0,160,255),2)
            cv.putText(image,f"object candidate {conf:.2f}",(x1,max(12,y1-3)),cv.FONT_HERSHEY_SIMPLEX,.45,(0,160,255),1)
        for i,line in enumerate((status or "LAB ONLY | automatic selection | Q quit").splitlines()):
            xy=(8,18+i*17)
            cv.putText(image,line,xy,cv.FONT_HERSHEY_SIMPLEX,.44,(0,0,0),3)
            cv.putText(image,line,xy,cv.FONT_HERSHEY_SIMPLEX,.44,(255,255,255),1)
        cv.imshow("CCTV lab",image)
        if self.floor is None:
            return cv.waitKey(1)&255 not in (ord("q"),27)
        raster=cv.cvtColor(self.floor.raster,cv.COLOR_GRAY2BGR)
        raster=cv.resize(raster,None,fx=5,fy=5,interpolation=cv.INTER_NEAREST)
        previous=None
        # 무효 구간의 앞뒤를 선으로 연결하지 않고 관측 구간만 표시한다.
        for xy in self.history:
            if xy is None:
                previous=None
                continue
            p=tuple(map(int,(self.floor.world_pixel(xy)+.5)*5))
            if previous is not None:
                cv.line(raster,previous,p,(0,180,0),2)
            cv.circle(raster,p,2,(0,180,0),-1)
            previous=p
        cv.imshow("SLAM map (lab candidate)",raster)
        return cv.waitKey(1)&255 not in (ord("q"),27)

    def close(self):
        """영상 입력, 임시 추적기 설정 및 GUI 자원을 정리한다."""
        if hasattr(self,"cap"):
            self.cap.release()
        if hasattr(self,"tmp"):
            self.tmp.cleanup()
        if self.p["show_gui"]:
            try:
                self.cv.destroyAllWindows()
            except self.cv.error:
                pass
