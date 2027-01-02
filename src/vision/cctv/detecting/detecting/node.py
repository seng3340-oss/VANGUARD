"""ROS 2 transport for the isolated VANGUARD integration lab."""
import io
import json
import os
import time
import threading

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String
from vanguard_interface.srv import StartSituation
from .core import Session
from .pose_association import DEFAULT_MAX_DISTANCE_PX
from .asset_paths import asset_paths, default_pose_model

ASSETS = asset_paths()

DEFAULTS = dict(mode="fake", interface="json", camera=2, device="0",
                person_model=str(default_pose_model()), handgun_model=str(ASSETS["handgun_model"]),
                calibration=str(ASSETS["calibration"]), map_yaml=str(ASSETS["map_yaml"]), occlusion_roi="",
                person_conf=.1, person_iou=.7, object_conf=.35,
                pose_max_distance_px=DEFAULT_MAX_DISTANCE_PX,
                confirm_geometry=False, allow_lab_network=False, show_gui=True)

def qos(reliability, depth):
    """발행·구독에 공통 적용하는 QoS를 생성한다. 이력은 KEEP_LAST, 내구성은 VOLATILE이다."""
    return QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=depth,
                      reliability=reliability, durability=DurabilityPolicy.VOLATILE)

def fill_stamp(dst, src):
    """JSON 시각 필드(sec, nanosec)를 ROS Time 메시지로 복사한다."""
    dst.sec, dst.nanosec=src["sec"],src["nanosec"]

def fill_header(dst, src):
    """JSON Header에서 시각과 좌표계 이름을 ROS Header로 복사한다."""
    fill_stamp(dst.stamp,src["stamp"])
    dst.frame_id=src["frame_id"]

def fill_point(dst, src):
    """JSON의 x, y, z 좌표를 기존 typed 메시지로 복사한다."""
    dst.x,dst.y,dst.z=src["x"],src["y"],src["z"]

def typed_message(payload):
    """기존 호환 모드의 ThreatTrackArray 변환기. 기본 JSON 모드에는 사용되지 않는다."""
    from detecting_interfaces.msg import ThreatTrackArray, ThreatTrack
    from geometry_msgs.msg import PointStamped
    msg=ThreatTrackArray()
    fill_header(msg.header,payload["header"])
    for src in payload["tracks"]:
        t=ThreatTrack()
        for k in ("situation_id","global_id","position_valid","tracking_state","confidence"):
            setattr(t,k,src[k])
        fill_point(t.position,src["position"])
        fill_stamp(t.last_seen,src["last_seen"])
        for entry in src["path"]:
            p=PointStamped()
            fill_header(p.header,entry["header"])
            fill_point(p.point,entry["point"])
            t.path.append(p)
        msg.tracks.append(t)
    return msg

class Detecting(Node):
    """카메라 작업자, 상황 상태 및 ROS 송수신을 관리하는 단일 노드."""
    def __init__(self):
        """파라미터와 격리 조건을 확인하고 통신 인터페이스, 타이머, 작업자를 초기화한다."""
        super().__init__("detecting_node")
        for k,v in DEFAULTS.items():
            self.declare_parameter(k,v)
        self.p={k:self.get_parameter(k).value for k in DEFAULTS}
        if self.p["mode"] not in ("fake","live") or self.p["interface"] not in ("typed","json"):
            raise ValueError("mode must be fake/live and interface typed/json")
        if os.getenv("ROS_DOMAIN_ID")!="8":
            raise RuntimeError("Integration lab requires isolated ROS_DOMAIN_ID=8")
        if not self.p["allow_lab_network"] and not (os.getenv("ROS_LOCALHOST_ONLY")=="1" or os.getenv("ROS_AUTOMATIC_DISCOVERY_RANGE")=="LOCALHOST"):
            raise RuntimeError("Set ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST or explicitly enable isolated lab network")
        if self.p["mode"]=="live" and not self.p["confirm_geometry"]:
            raise ValueError("confirm_geometry requires matching native camera geometry and explicit lab consent")
        for k in ("person_conf","person_iou","object_conf"):
            if not 0 < self.p[k] <= 1:
                raise ValueError(k)
        # 작업자 스레드와 ROS 콜백이 공유 상태를 함께 수정하므로 동일한 lock을 사용한다.
        self.lock=threading.RLock()
        self.stop=threading.Event()
        self.session=Session(pose_max_distance_px=self.p["pose_max_distance_px"])
        self.latest=None
        self.seq=0
        self.sent=0
        self.fake_started=False
        self.worker_error=None
        # 영상은 최신 프레임 위주, 상황 및 종료 메시지는 신뢰성 있는 송수신을 사용한다.
        self.image_pub=self.create_publisher(CompressedImage,"/cam1/rgb/compressed",qos(ReliabilityPolicy.BEST_EFFORT,1))
        reliable=qos(ReliabilityPolicy.RELIABLE,1)
        if self.p["interface"]=="typed":
            from detecting_interfaces.msg import ThreatTrackArray
            from detecting_interfaces.srv import EndSituation
            self.detect_pub=self.create_publisher(ThreatTrackArray,"/cam/detect",reliable)
            self.end_srv=self.create_service(EndSituation,"/detecting/end_situation",self.on_end)
        else:
            cmd_qos=qos(ReliabilityPolicy.RELIABLE,10)
            self.detect_pub=self.create_publisher(String,"/cam/detect",reliable)
            self.end_response=self.create_publisher(String,"/detecting/end_situation/response",cmd_qos)
            self.end_req=self.create_subscription(String,"/detecting/end_situation",self.on_json_end,cmd_qos)
        # 추론과 독립적인 목표 발행 주기: 영상 10 Hz, 상황 5 Hz. 실제 속도는 입력 부하에 좌우된다.
        # 탐지 토픽의 JSON/typed 설정과 관계없이 발생 요청은 같은 ROS 서비스로 받는다.
        self.start_srv = self.create_service(StartSituation, "/detecting/start_situation", self.on_start)
        self.create_timer(.1,self.publish_image)
        self.create_timer(.2,self.publish_detection)
        self.worker=threading.Thread(target=self.work,daemon=True)
        self.worker.start()
        self.get_logger().info(f"LAB ONLY: {self.p['mode']} / {self.p['interface']}; do not connect robot motion")

    def now_ns(self):
        """ROS 헤더에 사용할 노드 시계의 시각을 나노초로 반환한다."""
        return self.get_clock().now().nanoseconds

    def cache_image(self,jpeg,ns):
        """최신 JPEG 및 취득 시각을 저장한다. 오래된 프레임은 큐에 쌓지 않는다."""
        with self.lock:
            self.seq+=1
            self.latest=(self.seq,jpeg,ns,time.monotonic())

    def publish_image(self):
        """새롭고 유효한 최신 영상을 발행한다. 같은 프레임이나 오래된 영상은 발행하지 않는다."""
        with self.lock:
            latest=self.latest
            if latest is None or latest[0]==self.sent or time.monotonic()-latest[3]>.5:
                return
            self.sent=latest[0]
            msg=CompressedImage()
            msg.header.frame_id="cam1"
            msg.header.stamp.sec,msg.header.stamp.nanosec=divmod(latest[2],1_000_000_000)
            msg.format="jpeg"
            msg.data=latest[1]
            self.image_pub.publish(msg)

    def publish_detection(self):
        """현재 상황 스냅샷을 발행한다. 비활성 상태에서는 주기 발행하지 않는다."""
        with self.lock:
            # 발행 여부를 확인한 뒤 publish까지 잠금을 유지한다. 서비스가 좌표를 확정한
            # 직후 이미 대기하던 타이머가 새 탐지 한 건을 더 발행하지 못하게 한다.
            if self.session.reported is not None:
                return
            payload=self.session.snapshot(time.monotonic(),self.now_ns())
            if not payload["tracks"]:
                return
            self.send(payload)

    def send(self,payload):
        """선택된 호환 모드에 따라 payload를 메시지로 변환하여 발행한다."""
        if self.p["interface"]=="typed":
            msg=typed_message(payload)
        else:
            msg=String(data=json.dumps(payload,allow_nan=False))
        self.detect_pub.publish(msg)
        # 마지막 좌표를 결정하는 기준은 영상 수신도 추론 완료도 아닌 발행 성공이다.
        self.session.published(payload)

    def on_start(self, request: StartSituation.Request, response: StartSituation.Response) -> StartSituation.Response:
        """영상과 내부 추적은 유지하고 현재 상황의 탐지 토픽만 멈춘다."""
        with self.lock:
            # 발행 중지와 상황 종료는 분리한다. 종료를 호출하면 이전 경로가 사라지므로
            # 활성 상황은 유지하고 확정한 좌표와 관측 시각만 보관한다.
            result, response.message = self.session.report(request.situation_id)
            # 요청과 같은 번호를 돌려준다. 실패할 때도 어느 상황에 대한 응답인지
            # 확인할 수 있고, 성공한 경우에만 Situation 메시지에 관측 위치를 채운다.
            response.situation.situation_id = request.situation_id
            response.success = result is not None
            if result is not None:
                # 관제에 전달하는 위치는 이미 지도 좌표로 변환돼 있다. 여기서 한 번 더
                # 좌표 변환을 하거나 현재 시간을 덮어쓰면 마지막 발행 결과와 달라진다.
                response.situation.position.header.frame_id = result["frame_id"]
                fill_stamp(response.situation.position.header.stamp, result["stamp"])
                fill_point(response.situation.position.point, result["point"])
        return response

    def on_end(self,request,response):
        """기존 typed 서비스의 종료 요청을 처리하고 성공 시 빈 tracks를 전달한다."""
        with self.lock:
            response.success,response.message=self.session.end(request.situation_id)
            if response.success:
                self.send(self.session.snapshot(time.monotonic(),self.now_ns()))
        return response

    def on_json_end(self,msg):
        """JSON 종료 요청의 검증, 중복 요청 처리 및 응답을 Session에 위임한다."""
        try:
            payload=json.loads(msg.data)
        except (ValueError,TypeError):
            return
        with self.lock:
            result=self.session.request(payload)
            if result is None:
                return
            if result["success"] and self.session.active is None:
                self.send(self.session.snapshot(time.monotonic(),self.now_ns()))
            self.end_response.publish(String(data=json.dumps(result,allow_nan=False)))

    def work(self):
        """실제 입력 또는 합성 입력을 처리하고, 입력 종료 시 자원을 정리한다."""
        vision=None
        try:
            if self.p["mode"]=="fake":
                self.fake_loop()
            else:
                import cv2
                from .vision import Vision
                vision=Vision(self.p)
                while not self.stop.is_set():
                    frame=vision.read()
                    if frame is None:
                        break
                    # 경과 시간은 monotonic, ROS Header에는 노드 시계를 사용한다.
                    now=time.monotonic()
                    ns=self.now_ns()
                    # GUI 오버레이가 아닌 현재 원본 프레임을 JPEG로 변환한다.
                    ok,jpeg=cv2.imencode(".jpg",frame)
                    if ok:
                        self.cache_image(jpeg.tobytes(),ns)
                    tracks,objects=vision.infer(frame)
                    with self.lock:
                        selected=self.session.consider(tracks,objects,now,ns)
                        if selected is not None:
                            self.get_logger().info(f"Selected person tracking ID {selected}")
                        token=self.session.active
                        eligible=None if self.session.lost else token
                        status = ("LAB | INITIAL " + self.session.selection_reason +
                                  f" {self.session.initial.count}/5") if token is None else None
                        if status is not None and self.session.selection_distance_px is not None:
                            status += f"\nd={self.session.selection_distance_px:.1f}/{self.session.pose_max_distance_px:g}px"
                    # 지도 처리는 lock 밖에서 수행하고 결과 적용 전 현재 상황이 동일한지 재확인한다.
                    chosen,xy=vision.measure(now,eligible,tracks)
                    with self.lock:
                        if self.session.active==token:
                            self.session.update(now,ns,chosen.ident if chosen else None,xy,chosen is not None)
                    if not vision.show(frame,tracks,objects,eligible,status=status):
                        break
        except Exception as exc:
            self.worker_error=str(exc)
            self.get_logger().error(f"capture/inference stopped: {exc}")
        finally:
            if vision is not None:
                vision.close()
            # 입력이 종료되어도 ROS 노드는 유지되며 기존 상황을 자동 종료하지 않는다.
            with self.lock:
                self.latest=None
                self.session.valid=False
                self.session.observed=False
            self.get_logger().info("source stopped; active situation becomes LOST until end request")

    def fake_loop(self):
        """실제 카메라와 모델 없이 합성 영상 및 상황 데이터를 생성한다."""
        from PIL import Image,ImageDraw
        start=time.monotonic()
        while not self.stop.is_set():
            now=time.monotonic()
            ns=self.now_ns()
            elapsed=now-start
            im=Image.new("RGB",(640,480),(25,35,45))
            draw=ImageDraw.Draw(im)
            draw.text((20,20),"SYNTHETIC LAB FRAME - NO REAL PERSON",fill="white")
            draw.rectangle((100+int(elapsed%3*30),120,180+int(elapsed%3*30),300),outline="green",width=3)
            buf=io.BytesIO()
            im.save(buf,format="JPEG")
            self.cache_image(buf.getvalue(),ns)
            with self.lock:
                if not self.fake_started:
                    self.session.start(1,now,ns)
                    self.fake_started=True
                if self.session.active:
                    self.session.update(now,ns,1,(1.+.1*(elapsed%4),2.),True)
            self.stop.wait(.04)

    def close(self):
        """작업자 정지 이벤트를 설정하고 제한 시간 동안 종료를 기다린다."""
        self.stop.set()
        self.worker.join(timeout=3)

def main(args=None):
    """rclpy 초기화, 노드 실행 및 종료 시 자원 해제를 담당한다."""
    rclpy.init(args=args)
    node=None
    try:
        node=Detecting()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.close()
            node.destroy_node()
        rclpy.try_shutdown()
