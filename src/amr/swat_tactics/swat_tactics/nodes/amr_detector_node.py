"""노드 amr_detector: 로봇 OAK-D 카메라로 물체 5종(+총)을 탐지해 map 좌표로 /<robot>/detections(JSON) 발행.

부드러운 화면을 위해 역할을 3갈래로 나눈다:
  1) ROS 스레드: 압축 RGB/Depth 바이트만 즉시 저장 (디코딩 대기 없음)
  2) AI 스레드: 최신 프레임만 꺼내 YOLO11s (+RF-DETR-S) 추론, 물체가 잡힐 때만 Depth 디코딩·발행
  3) 메인 스레드: 최신 RGB 를 풀 프레임으로 화면에 띄우고 최신 탐지 박스를 덧그림 (Qt 경고·렉 없음)
"""
import math
from pathlib import Path
import sys
import threading
import time

import cv2
from geometry_msgs.msg import PointStamped
import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, CompressedImage
import tf2_geometry_msgs  # noqa: F401  # PointStamped 의 tf_buffer.transform 지원 등록
from tf2_ros import Buffer, TransformListener
from turtlebot4_navigation.turtlebot4_navigator import TurtleBot4Navigator

from swat_interfaces.msg import Detection, Header, MissionState
from swat_interfaces.ros import json_publisher, json_subscription

# amr_camera 라벨 -> swat_tactics 라벨 맞춤 (나머지 terrorist, hostage, bomb, box 는 동일)
LABEL_MAP = {'hazard': 'bag'}
MIN_DEPTH_M, MAX_DEPTH_M = 0.2, 5.0
MERGE_RADIUS = 0.6          # 같은 물체로 묶는 거리 기준 m (target_registry 와 동일)
VERIFY_MIN_VIEWS = 3        # 최소 3곳(서로 다른 각도)에서 확인해야 확정
VIEW_MIN_ANGLE_DEG = 12.0   # 새 시점으로 인정할 최소 각도 변화 (도) — 앞뒤 직진은 카운트 안 됨
VIEW_MIN_INTERVAL = 0.8     # 새 시점 사이 최소 시간 간격 s
LATEST_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.VOLATILE,
)


def _angle_diff_deg(a: float, b: float) -> float:
    """두 각도(rad)의 최소 차이(도)."""
    return math.degrees(abs(math.atan2(math.sin(a - b), math.cos(a - b))))


def _decode_depth(raw: bytes):
    """ROS 2 compressedDepth(12바이트 헤더 + 16-bit PNG)를 numpy 배열로 푼다."""
    png_start = raw.find(b'\x89PNG')
    payload = raw[png_start:] if png_start >= 0 else raw[12:]
    return cv2.imdecode(np.frombuffer(payload, np.uint8), cv2.IMREAD_UNCHANGED)


def _find_amr_camera_dir() -> Path:
    """저장소의 src/vision/amr_camera 폴더를 찾는다."""
    candidates = [
        Path.cwd() / 'src' / 'vision' / 'amr_camera',
        Path.home() / 'Vanguard' / 'src' / 'vision' / 'amr_camera',
        *[p / 'src' / 'vision' / 'amr_camera' for p in Path(__file__).resolve().parents],
    ]
    for path in candidates:
        if (path / 'amr_camera' / 'pipeline.py').is_file():
            return path
    raise FileNotFoundError('src/vision/amr_camera 폴더를 찾을 수 없습니다.')


class AmrDetector(Node):
    def __init__(self):
        super().__init__('amr_detector')
        cam_dir = _find_amr_camera_dir()
        if str(cam_dir) not in sys.path:
            sys.path.insert(0, str(cam_dir))

        from amr_camera.detector import RFDetrDetector, YoloDetector
        from amr_camera.pipeline import Alert, Pipeline

        self.Alert = Alert
        obj_path = self.declare_parameter('objects_model', str(cam_dir / 'models' / 'objects_yolo11s.pt')).value
        gun_path = self.declare_parameter('gun_model', str(cam_dir / 'models' / 'gun_rfdetr_s.pth')).value
        use_gun = self.declare_parameter('use_gun_model', True).value
        auto_undock = self.declare_parameter('auto_undock', True).value
        self.verify_angle_deg = float(self.declare_parameter('verify_angle_deg', 25.0).value)
        self.show_gui = self.declare_parameter('show_gui', True).value

        # 시작 전 도킹 상태 정리: 언독이면 도킹 -> 언독, 도킹이면 바로 언독 (TurtleBot4Navigator 기본 함수)
        if auto_undock:
            nav = TurtleBot4Navigator(namespace=self.get_namespace())
            if not nav.getDockedStatus():
                self.get_logger().info('언독 상태 -> 도킹 후 언독합니다.')
                nav.dock()
            else:
                self.get_logger().info('도킹 상태 -> 바로 언독합니다.')
            nav.undock()
            nav.destroy_node()

        # 1차 모델(YOLO11s) 필수, 2차 총 모델(RF-DETR-S)은 rfdetr 설치 시 자동 활성화
        find_objects = YoloDetector(obj_path)
        find_guns = lambda _rgb: []
        if use_gun and Path(gun_path).is_file():
            try:
                find_guns = RFDetrDetector(gun_path)
                self.get_logger().info(f'2차 총 모델 로드 완료: {gun_path}')
            except Exception as e:
                self.get_logger().warn(f'2차 총 모델 생략(rfdetr 미설치 등): {e} -> 1차 5종 모델로 실행')

        self.pipeline = Pipeline(find_objects, find_guns)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.lock = threading.Lock()
        self.raw_rgb = None
        self.rgb_seq = 0
        self.raw_depth = None
        self.camera_frame = ''
        self.K = None
        self.overlays = ([], None, False)   # (박스 목록, 총 박스 tuple, gun_confirmed)
        self.hazards = []                   # 다각도 검증 중인 hazard 목록
        self.confirmed_bags = []            # /swat/mission_state 에서 이미 확정된 bag 좌표

        self.create_subscription(CompressedImage, 'oakd/rgb/image_raw/compressed', self.on_rgb, LATEST_QOS)
        self.create_subscription(CompressedImage, 'oakd/stereo/image_raw/compressedDepth', self.on_depth, LATEST_QOS)
        self.create_subscription(CameraInfo, 'oakd/rgb/camera_info', self.on_info, LATEST_QOS)
        json_subscription(self, MissionState, '/swat/mission_state', self.on_mission_state, 10)
        self.pub = json_publisher(self, Detection, 'detections', 10)

        self.stop_event = threading.Event()
        self.ai_thread = threading.Thread(target=self.ai_loop, daemon=True)
        self.ai_thread.start()
        self.get_logger().info(f'amr_detector 시작 (ns={self.get_namespace()}, model={Path(obj_path).name})')

    def on_rgb(self, msg: CompressedImage):
        # 콜백에서는 바이트만 바로 저장 (디코딩으로 ROS 수신이 밀리지 않게 함)
        with self.lock:
            self.raw_rgb = bytes(msg.data)
            self.rgb_seq += 1

    def on_depth(self, msg: CompressedImage):
        with self.lock:
            self.raw_depth = bytes(msg.data)
            self.camera_frame = msg.header.frame_id

    def on_info(self, msg: CameraInfo):
        with self.lock:
            self.K = np.array(msg.k, dtype=float).reshape(3, 3)

    def on_mission_state(self, msg: MissionState):
        """mission_manager 가 B10(두 방향 확인)으로 확정한 bag 좌표를 받아둔다."""
        bags = [(t.map_x, t.map_y) for t in msg.targets if t.label == 'bag' and t.confirmed]
        with self.lock:
            self.confirmed_bags = bags

    def update_hazard(self, map_xy, robot_xy, is_bomb=False):
        """hazard 를 최소 3곳의 다른 시점(이동 >= 20 cm, 총 각도차 >= verify_angle_deg)에서 확인하면 bag 으로 확정."""
        mx, my = map_xy
        now = time.monotonic()
        with self.lock:
            mission_confirmed = any(math.hypot(mx - bx, my - by) < MERGE_RADIUS for bx, by in self.confirmed_bags)

        near = [h for h in self.hazards if math.hypot(h['x'] - mx, h['y'] - my) < MERGE_RADIUS]
        h = min(near, key=lambda item: math.hypot(item['x'] - mx, item['y'] - my)) if near else None
        if is_bomb:
            if h is not None:
                h['bomb_seen'] = True
                h['confirmed'] = False
            return False, 0, 0.0
        if h is None:
            h = {'x': mx, 'y': my, 'views': [], 'hits': 0, 'last_t': -99.0, 'bomb_seen': False, 'confirmed': False}
            self.hazards.append(h)

        h['hits'] += 1
        h['x'] += (mx - h['x']) / h['hits']
        h['y'] += (my - h['y']) / h['hits']

        # 이전 시점들과 각도가 12도 이상 다를 때(최소 0.8초 간격)만 새 시점으로 추가 (앞뒤 직진은 카운트 안 됨)
        if robot_xy is not None and now - h['last_t'] >= VIEW_MIN_INTERVAL:
            ang = math.atan2(robot_xy[1] - h['y'], robot_xy[0] - h['x'])
            new_angle = all(_angle_diff_deg(ang, va) >= VIEW_MIN_ANGLE_DEG for _, _, va in h['views'])
            if not h['views'] or new_angle:
                h['views'].append((robot_xy[0], robot_xy[1], ang))
                h['last_t'] = now

        views = len(h['views'])
        spread = max((_angle_diff_deg(a, b) for _, _, a in h['views'] for _, _, b in h['views']), default=0.0)
        was_confirmed = h['confirmed']
        if mission_confirmed or (not h['bomb_seen'] and views >= VERIFY_MIN_VIEWS and spread >= self.verify_angle_deg):
            h['confirmed'] = True
        if h['confirmed'] and not was_confirmed:
            self.get_logger().info(f'[확정] hazard -> bag ({h["x"]:.2f}, {h["y"]:.2f}), {views}곳·각도차 {spread:.0f}도 확인 완료')
        return h['confirmed'], views, spread

    def pixel_to_map(self, u: float, v: float, rgb_shape, depth, K, camera_frame):
        """픽셀 (u, v)의 깊이를 읽어 tf2 로 좌표 (xy, robot_xy, z_m, frame) 를 즉시 구한다.

        AMCL 이 켜져 있으면 'map', 단독 테스트 중이면 'odom' 으로 자동 폴백해 다각도 검증이 항상 동작하게 한다.
        """
        if depth is None or K is None or not camera_frame:
            return None, None, None, ''
        rh, rw = rgb_shape[:2]
        dh, dw = depth.shape[:2]
        du = int(np.clip(u * dw / rw, 0, dw - 1))
        dv = int(np.clip(v * dh / rh, 0, dh - 1))

        patch = depth[max(0, dv - 2):dv + 3, max(0, du - 2):du + 3].astype(float) / 1000.0
        valid = patch[(patch > MIN_DEPTH_M) & (patch < MAX_DEPTH_M)]
        if valid.size == 0:
            return None, None, None, ''
        z = float(np.median(valid))

        fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
        pt = PointStamped()
        pt.header.stamp = Time().to_msg()
        pt.header.frame_id = camera_frame
        pt.point.x = (u - cx) * z / fx
        pt.point.y = (v - cy) * z / fy
        pt.point.z = z
        for target in ('map', 'odom'):
            try:
                pt_out = self.tf_buffer.transform(pt, target, timeout=Duration(seconds=0.0))
                tf_cam = self.tf_buffer.lookup_transform(target, camera_frame, Time(), timeout=Duration(seconds=0.0))
                robot_xy = (float(tf_cam.transform.translation.x), float(tf_cam.transform.translation.y))
                return (float(pt_out.point.x), float(pt_out.point.y)), robot_xy, z, target
            except Exception:
                continue
        self.get_logger().warn('TF(map/odom) 변환 대기 중', throttle_duration_sec=5.0)
        return None, None, z, ''

    def ai_loop(self):
        """최신 RGB 1장씩 꺼내 AI 추론과 발행만 담당 (화면을 막지 않음)."""
        last_seq = -1
        while not self.stop_event.is_set() and rclpy.ok():
            with self.lock:
                if self.raw_rgb is None or self.rgb_seq == last_seq:
                    raw_rgb = None
                else:
                    last_seq = self.rgb_seq
                    raw_rgb = self.raw_rgb
                    raw_depth = self.raw_depth
                    K = self.K.copy() if self.K is not None else None
                    camera_frame = self.camera_frame

            if raw_rgb is None:
                time.sleep(0.005)
                continue

            bgr = cv2.imdecode(np.frombuffer(raw_rgb, np.uint8), cv2.IMREAD_COLOR)
            if bgr is None or bgr.size == 0:
                continue
            rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
            result = self.pipeline(rgb, time.monotonic())

            # 물체가 실제로 잡혔을 때만 Depth PNG 를 풀어 CPU 부하 최소화
            depth = _decode_depth(raw_depth) if (result.objects and raw_depth is not None) else None

            draw_boxes = []
            for box in result.objects:
                u, v = box.center
                swat_label = LABEL_MAP.get(box.label, box.label)
                obj_xy, robot_xy, dist, frame = self.pixel_to_map(u, v, bgr.shape, depth, K, camera_frame)

                bag_confirmed, views, spread_deg = False, 0, 0.0
                if obj_xy is not None and box.label in ('hazard', 'bomb'):
                    bag_confirmed, views, spread_deg = self.update_hazard(obj_xy, robot_xy, is_bomb=(box.label == 'bomb'))

                # mission_manager 에는 실제 map 좌표가 있을 때만 발행
                if box.label in result.confirmed and obj_xy is not None and frame == 'map':
                    self.pub.publish(Detection(
                        header=Header(frame_id='map'),
                        label=swat_label,
                        confidence=float(box.score),
                        x=obj_xy[0],
                        y=obj_xy[1],
                    ))
                    self.get_logger().info(
                        f'[탐지] {swat_label} ({box.score:.2f}) dist={dist:.2f}m -> map=({obj_xy[0]:.2f}, {obj_xy[1]:.2f})',
                        throttle_duration_sec=1.0,
                    )

                if box.label == 'hazard':
                    color, disp_name = ((0, 255, 0), 'bag (CONFIRMED)') if bag_confirmed else ((0, 140, 255), f'hazard [{views}/{VERIFY_MIN_VIEWS}] ({spread_deg:.0f}/{self.verify_angle_deg:.0f}deg)')
                elif box.label == 'bomb':
                    color, disp_name = (0, 0, 255), 'bomb'
                else:
                    color = (0, 255, 0) if box.label in result.confirmed else (0, 200, 255)
                    disp_name = swat_label
                tag = f'{disp_name} {box.score:.2f}'
                if dist is not None:
                    tag += f' {dist:.2f}m'
                if obj_xy is not None and frame == 'map':
                    tag += f' ({obj_xy[0]:.1f},{obj_xy[1]:.1f})'
                draw_boxes.append((tuple(map(int, box.xyxy)), color, tag))

            gun_draw = None
            if result.gun is not None:
                gun_tag = 'gun' if result.alert is self.Alert.GUN_CONFIRMED else 'gun?'
                if result.gun_estimated:
                    gun_tag += ' (tracked)'
                elif result.gun.score > 0:
                    gun_tag += f' {result.gun.score:.2f}'
                gun_draw = (tuple(map(int, result.gun.xyxy)), gun_tag)

            with self.lock:
                self.overlays = (draw_boxes, gun_draw, result.alert is self.Alert.GUN_CONFIRMED)

    def gui_loop(self):
        """메인 스레드에서 최신 카메라 영상을 풀 프레임으로 부드럽게 표시한다."""
        win_name = f'AMR Detector ({self.get_namespace()})'
        last_seq = -1
        while not self.stop_event.is_set() and rclpy.ok():
            with self.lock:
                raw_rgb = self.raw_rgb if self.rgb_seq != last_seq else None
                if raw_rgb is not None:
                    last_seq = self.rgb_seq
                draw_boxes, gun_draw, gun_confirmed = self.overlays

            if raw_rgb is not None:
                bgr = cv2.imdecode(np.frombuffer(raw_rgb, np.uint8), cv2.IMREAD_COLOR)
                if bgr is not None and bgr.size > 0:
                    for (x1, y1, x2, y2), color, tag in draw_boxes:
                        cv2.rectangle(bgr, (x1, y1), (x2, y2), color, 2)
                        cv2.putText(bgr, tag, (x1, max(20, y1 - 8)), cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 2)
                    if gun_draw is not None:
                        (gx1, gy1, gx2, gy2), gun_tag = gun_draw
                        cv2.rectangle(bgr, (gx1, gy1), (gx2, gy2), (0, 0, 255), 2)
                        cv2.putText(bgr, gun_tag, (gx1, max(20, gy1 - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 255), 2)
                    if gun_confirmed:
                        cv2.putText(bgr, 'GUN CONFIRMED', (12, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
                    cv2.imshow(win_name, bgr)

            if cv2.waitKey(10) & 0xFF == ord('q'):
                self.stop_event.set()
                break


def main():
    rclpy.init()
    node = AmrDetector()
    try:
        if node.show_gui:
            # ROS spin 은 백그라운드 스레드, OpenCV(Qt) 화면은 메인 스레드에서 실행
            spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
            spin_thread.start()
            node.gui_loop()
        else:
            rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.stop_event.set()
        node.ai_thread.join(timeout=1.0)
        node.destroy_node()
        cv2.destroyAllWindows()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
