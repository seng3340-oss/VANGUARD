"""ROS 2 transport for the CCTV lab and the two-base docking test."""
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
from .core import Session, point

DEFAULTS = dict(mode="fake", interface="json", camera=2, device="0",
                person_model="", handgun_model="", calibration="", map_yaml="", occlusion_roi="",
                person_conf=.1, person_iou=.7, object_conf=.35,
                confirm_geometry=False, allow_lab_network=False, show_gui=True)

def qos(reliability, depth):
    return QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=depth,
                      reliability=reliability, durability=DurabilityPolicy.VOLATILE)

def check_network(domain, mode, allow_lab_network):
    if domain == 8:
        if mode != "live":
            raise RuntimeError("ROS domain 8 requires live webcam input; run fake input on domain 99")
        return
    if domain != 99:
        raise RuntimeError("Use ROS domain 8 for live docking or domain 99 for the CCTV lab")
    local = os.getenv("ROS_LOCALHOST_ONLY") == "1" or os.getenv("ROS_AUTOMATIC_DISCOVERY_RANGE") == "LOCALHOST"
    if not local and not allow_lab_network:
        raise RuntimeError("Set ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST or explicitly enable isolated lab network")

def fill_stamp(dst, src):
    dst.sec, dst.nanosec=src["sec"],src["nanosec"]

def fill_header(dst, src):
    fill_stamp(dst.stamp,src["stamp"]); dst.frame_id=src["frame_id"]

def fill_point(dst, src):
    dst.x,dst.y,dst.z=src["x"],src["y"],src["z"]

def typed_message(payload):
    from detecting_interfaces.msg import ThreatTrackArray, ThreatTrack
    from geometry_msgs.msg import PointStamped
    msg=ThreatTrackArray();fill_header(msg.header,payload["header"])
    for src in payload["tracks"]:
        t=ThreatTrack()
        for k in ("situation_id","global_id","position_valid","tracking_state","confidence"):
            setattr(t,k,src[k])
        fill_point(t.position,src["position"]);fill_stamp(t.last_seen,src["last_seen"])
        for entry in src["path"]:
            p=PointStamped();fill_header(p.header,entry["header"]);fill_point(p.point,entry["point"])
            t.path.append(p)
        msg.tracks.append(t)
    return msg

class Detecting(Node):
    def __init__(self):
        super().__init__("detecting_node")
        for k,v in DEFAULTS.items(): self.declare_parameter(k,v)
        self.p={k:self.get_parameter(k).value for k in DEFAULTS}
        if self.p["mode"] not in ("fake","live") or self.p["interface"] not in ("typed","json"):
            raise ValueError("mode must be fake/live and interface typed/json")
        self.domain = self.context.get_domain_id()
        check_network(self.domain, self.p["mode"], self.p["allow_lab_network"])
        if self.p["mode"]=="live" and not self.p["confirm_geometry"]:
            raise ValueError("confirm_geometry requires matching native camera geometry and explicit lab consent")
        for k in ("person_conf","person_iou","object_conf"):
            if not 0 < self.p[k] <= 1: raise ValueError(k)
        self.lock=threading.RLock();self.stop=threading.Event();self.session=Session()
        self.latest=None;self.seq=0;self.sent=0;self.fake_started=False;self.worker_error=None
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
        self.create_timer(.1,self.publish_image)
        self.create_timer(.2,self.publish_detection)
        self.worker=threading.Thread(target=self.work,daemon=True)
        self.worker.start()
        self.get_logger().info(f"CCTV domain={self.domain} mode={self.p['mode']} interface={self.p['interface']}")

    def now_ns(self): return self.get_clock().now().nanoseconds

    def cache_image(self,jpeg,ns):
        with self.lock:
            self.seq+=1;self.latest=(self.seq,jpeg,ns,time.monotonic())

    def publish_image(self):
        with self.lock:
            latest=self.latest
            if latest is None or latest[0]==self.sent or time.monotonic()-latest[3]>.5:return
            self.sent=latest[0]
            msg=CompressedImage();msg.header.frame_id="cam1"
            msg.header.stamp.sec,msg.header.stamp.nanosec=divmod(latest[2],1_000_000_000)
            msg.format="jpeg";msg.data=latest[1]
            self.image_pub.publish(msg)

    def publish_detection(self):
        with self.lock:
            payload=self.session.snapshot(time.monotonic(),self.now_ns())
            if not payload["tracks"]:return
            self.send(payload)

    def send(self,payload):
        if self.domain == 8:
            # A stationary docking cycle needs the situation state, not map positions.
            payload = {**payload, "tracks": [
                {**track, "position_valid": False, "position": point((0., 0.)), "path": []}
                for track in payload["tracks"]
            ]}
        if self.p["interface"]=="typed": msg=typed_message(payload)
        else: msg=String(data=json.dumps(payload,allow_nan=False))
        self.detect_pub.publish(msg)

    def on_end(self,request,response):
        with self.lock:
            response.success,response.message=self.session.end(request.situation_id)
            if response.success:
                self.send(self.session.snapshot(time.monotonic(),self.now_ns()))
        return response

    def on_json_end(self,msg):
        try: payload=json.loads(msg.data)
        except (ValueError,TypeError): return
        with self.lock:
            result=self.session.request(payload)
            if result is None:return
            if result["success"] and self.session.active is None:
                self.send(self.session.snapshot(time.monotonic(),self.now_ns()))
            self.end_response.publish(String(data=json.dumps(result,allow_nan=False)))

    def work(self):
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
                    if frame is None:break
                    now=time.monotonic();ns=self.now_ns()
                    ok,jpeg=cv2.imencode(".jpg",frame)
                    if ok:self.cache_image(jpeg.tobytes(),ns)
                    tracks,objects=vision.infer(frame)
                    with self.lock:
                        selected=self.session.consider(tracks,objects,now,ns)
                        if selected is not None:
                            self.get_logger().info(f"Selected person tracking ID {selected}")
                        token=self.session.active
                        eligible=None if self.session.lost else token
                    chosen,xy=vision.measure(now,eligible,tracks)
                    with self.lock:
                        if self.session.active==token:
                            self.session.update(now,ns,chosen.ident if chosen else None,xy,chosen is not None)
                    if not vision.show(frame,tracks,objects,eligible):break
        except Exception as exc:
            self.worker_error=str(exc)
            self.get_logger().error(f"capture/inference stopped: {exc}")
        finally:
            if vision is not None:vision.close()
            with self.lock:
                self.latest=None;self.session.valid=False;self.session.observed=False
            self.get_logger().info("source stopped; active situation becomes LOST until end request")

    def fake_loop(self):
        from PIL import Image,ImageDraw
        start=time.monotonic()
        while not self.stop.is_set():
            now=time.monotonic();ns=self.now_ns();elapsed=now-start
            im=Image.new("RGB",(640,480),(25,35,45));draw=ImageDraw.Draw(im)
            draw.text((20,20),"SYNTHETIC LAB FRAME - NO REAL PERSON",fill="white")
            draw.rectangle((100+int(elapsed%3*30),120,180+int(elapsed%3*30),300),outline="green",width=3)
            buf=io.BytesIO();im.save(buf,format="JPEG")
            self.cache_image(buf.getvalue(),ns)
            with self.lock:
                if not self.fake_started:
                    self.session.start(1,now,ns); self.fake_started=True
                if self.session.active:
                    self.session.update(now,ns,1,(1.+.1*(elapsed%4),2.),True)
            self.stop.wait(.04)

    def close(self):
        self.stop.set()
        self.worker.join(timeout=3)

def main(args=None):
    rclpy.init(args=args); node=None
    try:
        node=Detecting();rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        if node is not None:
            node.close();node.destroy_node()
        rclpy.try_shutdown()

