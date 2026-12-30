"""Live camera input, detection, and visualization."""
from pathlib import Path
import math
import tempfile
from .core import Track, valid_box
from .map_core import Floor, MetricEstimator, sha

class Vision:
    def __init__(self, p, *, map_enabled=True):
        import cv2
        import numpy as np
        import yaml
        import ultralytics
        from ultralytics import YOLO
        self.cv, self.np = cv2, np
        self.p = p
        self.floor = Floor(p["calibration"], p["map_yaml"], p["occlusion_roi"] or None, full_map=False) if map_enabled else None
        self.est = MetricEstimator(self.floor) if self.floor is not None else None
        for name in ("person_model", "handgun_model"):
            if not Path(p[name]).is_file(): raise FileNotFoundError(p[name])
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
        ok, frame = self.cap.read()
        if not ok: return None
        if self.floor is not None and tuple(frame.shape[1::-1]) != self.floor.size:
            raise ValueError("native frame does not match calibration")
        return frame

    def infer(self,frame):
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
        chosen=next((t for t in tracks if active and t.ident==active[1]),None)
        if self.floor is None:
            return chosen,None
        if active!=self.token:
            self.est.reset(); self.previous=None; self.previous_time=None; self.history=[]
            self.token=active
        obs,why=self.floor.measurement(chosen.box if chosen else None,chosen.confidence if chosen else 0,
                                       self.previous,math.inf if self.previous_time is None else now-self.previous_time)
        r=self.est.step(now,active,active is not None,obs,why)
        if r["position_source"]=="OBSERVED" and chosen:
            self.previous,self.previous_time=chosen.box,now
            xy=(r["map_x"],r["map_y"])
        else:
            xy=None
        self.history.append(xy)
        self.history=self.history[-300:]
        return chosen,xy

    def show(self,frame,tracks,objects,active,*,status=None):
        if not self.p["show_gui"]: return True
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
        for xy in self.history:
            if xy is None: previous=None; continue
            p=tuple(map(int,(self.floor.world_pixel(xy)+.5)*5))
            if previous is not None:cv.line(raster,previous,p,(0,180,0),2)
            cv.circle(raster,p,2,(0,180,0),-1)
            previous=p
        cv.imshow("SLAM map (lab candidate)",raster)
        return cv.waitKey(1)&255 not in (ord("q"),27)

    def close(self):
        if hasattr(self,"cap"): self.cap.release()
        if hasattr(self,"tmp"): self.tmp.cleanup()
        if self.p["show_gui"]:
            try:
                self.cv.destroyAllWindows()
            except self.cv.error:
                pass

