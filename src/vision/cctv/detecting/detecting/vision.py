"""Live camera input, detection, and visualization."""
from pathlib import Path
import math
import tempfile
from .core import Track, valid_box
from .map_core import Floor, MetricEstimator, sha

class Vision:
    """카메라 입력, 모델 추론, 지도 투영 및 로컬 시각화를 담당하는 모듈."""
    def __init__(self, p, *, map_enabled=True, full_map=False):
        """보정 자료, 가중치 무결성, 클래스 설정, 추적기 및 영상 입력을 초기화한다."""
        import cv2
        import numpy as np
        import yaml
        import ultralytics
        from ultralytics import YOLO
        self.cv, self.np = cv2, np
        self.p = p
        self.full_map = bool(full_map and map_enabled)
        self.map_display = None
        self.display_history = []
        self.floor = Floor(p["calibration"], p["map_yaml"], p["occlusion_roi"] or None, full_map=self.full_map) if map_enabled else None
        self.est = MetricEstimator(self.floor) if self.floor is not None else None
        # 학습·검증한 모델과 실제 적용 모델의 일치 여부를 시작 시 확인한다.
        for name in ("person_model", "handgun_model"):
            if not Path(p[name]).is_file():
                raise FileNotFoundError(p[name])
        if sha(p["person_model"]) != "a6d74eadcf034257640df73f60ac917f8423746b9c4c9dcb3651a037bb7d0fd9":
            raise ValueError("person model differs from tested CrowdHuman V2 E50")
        if sha(p["handgun_model"]) != "70de2cb1875c85cfe373d6dea6d1a6a6e83b45652ae919032a8a6d4f68361933":
            raise ValueError("handgun model differs from the supplied E50 best.pt")
        self.person, self.handgun = YOLO(p["person_model"]), YOLO(p["handgun_model"])
        if str(self.person.names[0]).lower() != "person":
            raise ValueError("person model class 0 must be person")
        if len(self.handgun.names) != 1:
            raise ValueError("expected single-class handgun model")
        self.tmp = tempfile.TemporaryDirectory()
        # 설치된 라이브러리 기본 설정에 기존 프로젝트 설정만 덮어쓴다.
        cfg = yaml.safe_load((Path(ultralytics.__file__).parent/"cfg/trackers/botsort.yaml").read_text())
        cfg.update(track_high_thresh=.35, new_track_thresh=.45)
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
        b=self.person.track(frame,persist=True,tracker=self.cfg,classes=[0],
                            conf=self.p["person_conf"],iou=self.p["person_iou"],**opts)[0].boxes
        tracks=[]
        if b is not None and b.id is not None:
            for ident,box,conf in zip(b.id.int().cpu().tolist(),b.xyxy.cpu().tolist(),b.conf.cpu().tolist()):
                if valid_box(box) and math.isfinite(conf):
                    tracks.append(Track(ident,tuple(box),conf))
        if len({t.ident for t in tracks}) != len(tracks):
            raise RuntimeError("duplicate track ID")
        g=self.handgun.predict(frame,conf=self.p["object_conf"],**opts)[0].boxes
        objects=[] if g is None else [(tuple(box),conf) for box,conf in zip(g.xyxy.cpu().tolist(),g.conf.cpu().tolist())
                                        if valid_box(box) and math.isfinite(conf)]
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
            self.history=[]
            if active is not None:
                self.display_history=[]
            self.token=active
        obs,why=self.floor.measurement(chosen.box if chosen else None,chosen.confidence if chosen else 0,
                                       self.previous,math.inf if self.previous_time is None else now-self.previous_time)
        r=self.est.step(now,active,active is not None,obs,why)
        # 예측·외삽 결과는 실제 관측 좌표로 반환하지 않는다.
        if r["position_source"]=="OBSERVED" and chosen:
            self.previous,self.previous_time=chosen.box,now
            xy=(r["map_x"],r["map_y"])
        else:
            xy=None
        # 오프라인 전체 지도에서는 외삽 좌표를 별도 표시하며 유효 좌표로 반환하지 않는다.
        if self.full_map:
            source=r["position_source"]
            display_xy=xy
            if source=="EXTRAPOLATED" and chosen:
                display_xy=(r["extrapolated_x"],r["extrapolated_y"])
                self.previous,self.previous_time=chosen.box,now
            self.map_display=dict(source=source,region=r["map_region"],reason=r["map_reason"],
                                  x=display_xy[0] if display_xy is not None else None,
                                  y=display_xy[1] if display_xy is not None else None,
                                  valid=display_xy is not None)
            if active is not None:
                self.display_history.append((display_xy,source) if display_xy is not None else None)
        self.history.append(xy)
        self.history=self.history[-300:]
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
        for box,conf in objects:
            x1,y1,x2,y2=map(int,box)
            cv.rectangle(image,(x1,y1),(x2,y2),(0,160,255),2)
            cv.putText(image,f"object candidate {conf:.2f}",(x1,max(12,y1-3)),cv.FONT_HERSHEY_SIMPLEX,.45,(0,160,255),1)
        cv.putText(image,status or "LAB ONLY | automatic selection | Q quit",(8,18),cv.FONT_HERSHEY_SIMPLEX,.44,(0,0,255),1)
        cv.imshow("CCTV lab",image)
        if self.floor is None:
            return cv.waitKey(1)&255 not in (ord("q"),27)
        raster=cv.cvtColor(self.floor.raster,cv.COLOR_GRAY2BGR)
        raster=cv.resize(raster,None,fx=5,fy=5,interpolation=cv.INTER_NEAREST)
        previous=None
        # 무효 구간의 앞뒤를 선으로 연결하지 않고 관측 구간만 표시한다.
        if self.full_map:
            # 녹화 전체 경로를 보존하며 관측/외삽 및 끊긴 구간을 구분한다.
            previous_source=None
            for item in self.display_history:
                if item is None:
                    previous=previous_source=None
                    continue
                xy,source=item
                p=tuple(map(int,(self.floor.world_pixel(xy)+.5)*5))
                color=(0,180,0) if source=="OBSERVED" else (0,140,255)
                if previous is not None and previous_source==source:
                    cv.line(raster,previous,p,color,2)
                cv.circle(raster,p,2,color,-1)
                previous,previous_source=p,source
            cv.putText(raster,"Green: observed | Orange: extrapolated",(8,18),
                       cv.FONT_HERSHEY_SIMPLEX,.40,(70,70,70),1)
        else:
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

