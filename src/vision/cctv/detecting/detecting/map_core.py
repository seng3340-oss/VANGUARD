"""Geometry + conservative metric motion estimate. Independent of ROS/YOLO."""
from pathlib import Path
import hashlib, math
import numpy as np
import yaml
from PIL import Image


def sha(p):
    """파일 전체 내용의 SHA-256을 반환한다. 파일 크기와 무관하게 제한된 메모리로 읽는다."""
    with Path(p).open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def polygon_contains(p, poly):
    # inclusive boundary, works for simple concave polygons too
    """경계를 포함한 점-다각형 판정을 수행한다."""
    x,y=map(float,p)
    inside=False
    for a,b in zip(poly,np.roll(poly,-1,axis=0)):
        d=b-a
        v=np.array([x,y])-a
        if abs(d[0]*v[1]-d[1]*v[0])<1e-7 and np.dot(v,np.array([x,y])-b)<=1e-7:
            return True
        if (a[1]>y)!=(b[1]>y) and x < (b[0]-a[0])*(y-a[1])/(b[1]-a[1])+a[0]:
            inside=not inside
    return inside


def polygon_checked(value, size):
    """보정 다각형이 유한하고 영상 내부에 있는 비퇴화 도형인지 검사한다."""
    p=np.asarray(value,float)
    if p.ndim!=2 or p.shape[1]!=2 or len(p)<3 or not np.isfinite(p).all():
        raise ValueError("Invalid polygon")
    if np.any(p<0) or np.any(p>np.array(size)-1):
        raise ValueError("Polygon outside native image")
    area=abs(np.sum(p[:,0]*np.roll(p[:,1],-1)-p[:,1]*np.roll(p[:,0],-1)))/2
    if area<1:
        raise ValueError("Degenerate polygon")
    return p


class Floor:
    """보정 자료, 지도 좌표계 및 투영 유효 영역의 검증을 담당한다."""
    def __init__(self, calibration, map_yaml, roi=None, full_map=False):
        """지도·참조 영상의 일치 여부, H 행렬, 점유 지도 및 ROI를 검증한다."""
        calibration=Path(calibration)
        map_yaml=Path(map_yaml)
        c=yaml.safe_load(calibration.read_text())
        m=yaml.safe_load(map_yaml.read_text())
        pgm=map_yaml.parent/m["image"]
        if c.get("map_frame")!="map" or c.get("map_yaml_sha256")!=sha(map_yaml) or c.get("map_pgm_sha256")!=sha(pgm):
            raise ValueError("Map does not match calibration identity")
        ref=calibration.parent/c["reference_image"]
        if not ref.is_file() or sha(ref)!=c.get("reference_sha256"):
            raise ValueError("Missing or mismatched calibration reference image")
        self.reference=ref
        self.full_map=bool(full_map)
        self.calibration_version=c.get("calibration_version",1)
        self.size=tuple(c["image_size"])
        if len(self.size)!=2 or any(not isinstance(n,int) or n<=0 for n in self.size):
            raise ValueError("Invalid image size")
        with Image.open(ref) as im:
            if im.size!=self.size:
                raise ValueError("Calibration reference size mismatch")
        self.H=np.array(c["homography"],float)
        if self.H.shape!=(3,3) or not np.isfinite(self.H).all() or np.linalg.matrix_rank(self.H)!=3:
            raise ValueError("Invalid H")
        # 보정 자료의 역변환과 유효 영역을 검사하여 투영 결과의 사용 범위를 제한한다.
        self.inverse=np.linalg.inv(self.H)
        self.poly=polygon_checked(c["valid_image_polygon"],self.size)
        d=np.column_stack([self.poly,np.ones(len(self.poly))])@self.H[2]
        if min(abs(d))<1e-10 or min(d)<0<max(d):
            raise ValueError("Projection pole inside calibration")
        self.projection_sign=math.copysign(1.,float(d[0]))
        with Image.open(pgm) as im:
            self.raster=np.array(im.convert("L"))
        self.res=float(m["resolution"])
        self.origin=np.asarray(m["origin"],float)
        if self.origin.shape!=(3,) or not np.isfinite(self.origin).all() or not math.isfinite(self.res) or self.res<=0:
            raise ValueError("Invalid map metadata")
        if m.get("mode","trinary")!="trinary":
            raise ValueError("Only trinary occupancy maps supported")
        free=float(m["free_thresh"])
        occ=float(m["occupied_thresh"])
        if not 0<=free<occ<=1:
            raise ValueError("Invalid occupancy thresholds")
        prob=self.raster.astype(float)/255 if m.get("negate",0) else (255-self.raster.astype(float))/255
        # strictly free; unknown/occupied not valid
        self.free=prob<free
        c0,s0=math.cos(self.origin[2]),math.sin(self.origin[2])
        self.R=np.array([[c0,-s0],[s0,c0]])
        self.masks=[]
        if roi:
            o=yaml.safe_load(Path(roi).read_text())
            if tuple(o["image_size"])!=self.size or o["reference_sha256"]!=c["reference_sha256"]:
                raise ValueError("Occlusion mask is for a different camera/reference")
            self.masks=[polygon_checked(q,self.size) for q in o["polygons"]]
        self.candidate_only=True # lab output never verified for control
        self.calibration_sha=sha(calibration)
        self.map_sha=sha(pgm)
        self.reference_sha=sha(ref)

    def world_pixel(self,xy):
        """지도 좌표(m)를 점유 지도 이미지의 픽셀 좌표로 변환한다."""
        q=self.R.T@(np.asarray(xy,float)-self.origin[:2])/self.res
        return np.array([q[0]-.5,self.raster.shape[0]-.5-q[1]])

    def is_free(self,xy):
        """좌표가 지도 내부의 자유 셀인지 확인한다."""
        p=np.asarray(xy,float)
        if p.shape!=(2,) or not np.isfinite(p).all():
            return False
        u,v=self.world_pixel(p)
        col,row=math.floor(u+.5),math.floor(v+.5)
        return 0<=row<self.free.shape[0] and 0<=col<self.free.shape[1] and bool(self.free[row,col])

    @staticmethod
    def transform(H,p):
        """동차 좌표를 변환하고 유효하지 않은 분모·결과는 거부한다."""
        q=H@np.array([*p,1.])
        if not np.isfinite(q).all() or abs(q[2])<1e-10:
            return None
        return q[:2]/q[2]

    def region(self,xy):
        """Geometric classification, including native view and physically consistent projective branch."""
        if not self.is_free(xy):
            return "INVALID"
        uv=self.transform(self.inverse,xy)
        if uv is None or not (0<=uv[0]<=self.size[0]-1 and 0<=uv[1]<=self.size[1]-1):
            return "INVALID"
        den=float(self.H[2]@np.array([*uv,1.]))
        if den*self.projection_sign<=1e-10:
            return "INVALID"
        return "CALIBRATED" if polygon_contains(uv,self.poly) else "EXTRAPOLATED"

    def supported(self,xy):
        """현재 보정 모드에서 허용하는 영역인지 확인한다."""
        r=self.region(xy)
        return r=="CALIBRATED" or (self.full_map and r=="EXTRAPOLATED")

    def path_supported(self,a,b):
        # Sample <= half cell; rejects predictions through map walls or out of fit polygon.
        """두 좌표 사이의 지도 지지 영역을 검사한다."""
        dist=float(np.linalg.norm(np.asarray(b)-a))
        if not math.isfinite(dist) or dist>20:
            return False
        count=max(1,math.ceil(dist/(self.res/2)))
        return all(self.supported(np.asarray(a)+(np.asarray(b)-a)*i/count) for i in range(count+1))

    def measurement(self,box,confidence,previous=None,age=math.inf,margin=3,min_conf=.25):
        """검출 품질 및 보정 영역을 확인하여 유효한 지도 관측값을 반환한다."""
        if box is None:
            return None,"missing"
        x1,y1,x2,y2=map(float,box)
        w,h=self.size
        if not all(math.isfinite(v) for v in (x1,y1,x2,y2,confidence)) or not (x1<x2 and y1<y2) or not 0<=confidence<=1:
            return None,"invalid_box"
        if confidence<min_conf:
            return None,"low_confidence"
        if x1<margin or x2>=w-margin or y2>=h-margin or y1<0:
            return None,"clipped_box"
        # 기존 평면 보정에서 사용하는 지면 기준점. 검출 위치 자체의 정확도를 보장하지 않는다.
        u,v=(x1+x2)/2,y2
        for poly in self.masks:
            if any(polygon_contains((x,v),poly) for x in ((3*x1+x2)/4,u,(x1+3*x2)/4)):
                return None,"occlusion_roi"
        if previous is not None and age<=.5 and y2-y1<.65*(previous[3]-previous[1]):
            return None,"sudden_height_drop"
        if not self.full_map and not polygon_contains((u,v),self.poly):
            return None,"outside_calibration"
        xy=self.transform(self.H,(u,v))
        if xy is None or not self.supported(xy):
            return None,"nonfree_or_invalid_projection"
        return xy,"floor_observation" if self.region(xy)=="CALIBRATED" else "extrapolated_observation"


class MetricEstimator:
    """Bounded constant-velocity Kalman filter, no predicted position is observed."""
    def __init__(self,floor,predict_seconds=.5):
        """기존 예측 허용 시간과 필터 초기 상태를 설정한다."""
        if not math.isfinite(predict_seconds) or not 0<predict_seconds<=1:
            raise ValueError("predict_seconds must be in (0,1]")
        self.floor=floor
        self.limit=predict_seconds
        self.reset()
    def reset(self):
        """상황 전환 또는 초기화 시 필터 상태를 지운다."""
        self.token=None
        self.last_t=None
        self.last_good=None
        self.x=None
        self.P=None
        self.first_good=None
        self.hits=0
        self.recovery=None
    def result(self,source,why,raw=None):
        """관측·예측·외삽·무효 결과의 필드를 각각 분리하여 반환한다."""
        xy=self.x[:2].tolist() if source in ("OBSERVED","PREDICTED") else [None,None]
        region=self.floor.region(xy) if source!="INVALID" else "INVALID"
        raw_region=self.floor.region(raw) if raw is not None else "INVALID"
        # Do not promote an extrapolated observation just because filtering moved it inside the hull.
        if source=="OBSERVED" and (region=="EXTRAPOLATED" or raw_region=="EXTRAPOLATED"):
            source="EXTRAPOLATED"
            region="EXTRAPOLATED"
        return dict(position_source=source,map_region=region,raw_map_region=raw_region,
                    map_reason=why,map_valid=source=="OBSERVED",display_valid=source!="INVALID",control_valid=False,
                    map_x=xy[0] if source=="OBSERVED" else None,map_y=xy[1] if source=="OBSERVED" else None,
                    extrapolated_x=xy[0] if source=="EXTRAPOLATED" else None,extrapolated_y=xy[1] if source=="EXTRAPOLATED" else None,
                    predicted_x=xy[0] if source=="PREDICTED" else None,predicted_y=xy[1] if source=="PREDICTED" else None,
                    raw_map_x=float(raw[0]) if raw is not None else None,raw_map_y=float(raw[1]) if raw is not None else None)
    def initialize(self,t,p):
        """새 관측 위치로 필터의 위치·속도 상태와 공분산을 초기화한다."""
        self.x=np.array([*p,0.,0.])
        self.P=np.diag([.05**2,.05**2,1.,1.])
        self.last_good=t
        self.first_good=t
        self.hits=1
        self.recovery=None
    def step(self,t,token,active,measurement,reason):
        """기존 필터의 시간 검증, 예측, 관측 보정 및 결과 유효성 판정을 수행한다."""
        # 상황이 변경되면 이전 필터 상태를 공유하지 않는다.
        if token!=self.token:
            self.reset()
            self.token=token
        if not active or token is None:
            self.reset()
            return self.result("INVALID","no_active_target")
        # 잘못된 순서 또는 큰 시간 불연속을 정상 관측으로 처리하지 않는다.
        if not math.isfinite(t) or (self.last_t is not None and (t<=self.last_t or t-self.last_t>.5)):
            self.reset()
            self.token=token
            return self.result("INVALID","timestamp_discontinuity")
        dt=0 if self.last_t is None else t-self.last_t
        self.last_t=t
        p=None if measurement is None else np.asarray(measurement,float)
        if p is not None and not self.floor.supported(p):
            p=None
            reason="unsupported_measurement"
        if self.x is not None and t-self.last_good>self.limit:
            self.x=None
            self.P=None
            self.hits=0
            self.recovery=None
        if self.x is None:
            if p is None:
                self.recovery=None
                return self.result("INVALID",reason)
            # After any loss use two consecutive nearby measurements.
            if self.last_good is not None:
                if self.recovery is None or np.linalg.norm(p-self.recovery)>.25:
                    self.recovery=p.copy()
                    return self.result("INVALID","confirming_map_recovery",p)
            self.initialize(t,p)
            return self.result("OBSERVED","initialized",p)
        old=self.x[:2].copy()
        F=np.array([[1,0,dt,0],[0,1,0,dt],[0,0,1,0],[0,0,0,1.]])
        G=np.array([[dt*dt/2,0],[0,dt*dt/2],[dt,0],[0,dt]])
        # 기존 상태 전이 및 공분산 예측을 수행한다.
        self.x=F@self.x
        self.P=F@self.P@F.T+(1.5**2)*(G@G.T)
        if p is not None:
            gap=t-self.last_good
            if np.linalg.norm(p-self.x[:2])>max(.15,2.5*gap+.05) or not self.floor.path_supported(old,p):
                p=None
                reason="metric_jump_or_blocked"
            else:
                M=np.array([[1.,0,0,0],[0,1.,0,0]])
                R=np.eye(2)*.05**2
                K=np.linalg.solve(M@self.P@M.T+R,(self.P@M.T).T).T
                updated=self.x+K@(p-M@self.x)
                if not self.floor.path_supported(old,updated[:2]):
                    p=None
                    reason="filtered_outside_support"
                else:
                    # 기존 관측 보정과 공분산 업데이트를 적용한다.
                    A=np.eye(4)-K@M
                    self.P=A@self.P@A.T+K@R@K.T
                    self.x=updated
                    self.last_good=t
                    self.hits+=1
                    return self.result("OBSERVED","accepted",p)
        speed=float(np.linalg.norm(self.x[2:]))
        if self.hits>=3 and self.last_good-self.first_good>=.10 and speed<=2.5 and self.floor.path_supported(old,self.x[:2]):
            return self.result("PREDICTED",reason)
        # If prediction leaves supported region or is unreliable, clear it before reuse.
        if not self.floor.path_supported(old,self.x[:2]):
            self.x=None
            self.P=None
            self.hits=0
            self.recovery=None
        return self.result("INVALID",reason)
