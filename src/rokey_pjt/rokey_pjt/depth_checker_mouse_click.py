# import rclpy
# from rclpy.node import Node
# from sensor_msgs.msg import Image, CameraInfo
# import numpy as np
# import cv2
# from cv_bridge import CvBridge

# # ================================
# # 설정 상수
# # ================================
# DEPTH_TOPIC = '/robot8/oakd/stereo/image_raw'  # Depth 이미지 토픽
# CAMERA_INFO_TOPIC = '/robot8/oakd/stereo/camera_info'  # CameraInfo 토픽
# MAX_DEPTH_METERS = 5.0                 # 시각화 시 최대 깊이 값 (m)
# NORMALIZE_DEPTH_RANGE = 3.0            # 시각화 정규화 범위 (m)
# WINDOW_NAME = 'Depth Image (Click to get distance)'
# # ================================

# class DepthChecker(Node):
#     def __init__(self):
#         super().__init__('depth_checker')
#         self.bridge = CvBridge()
#         self.K = None
#         self.should_exit = False
#         self.depth_mm = None  # 최신 depth 이미지 저장
#         self.depth_colored = None  # 시각화 이미지 저장

#         self.subscription = self.create_subscription(
#             Image,
#             DEPTH_TOPIC,
#             self.depth_callback,
#             10)

#         self.camera_info_subscription = self.create_subscription(
#             CameraInfo,
#             CAMERA_INFO_TOPIC,
#             self.camera_info_callback,
#             10)

#         # OpenCV 마우스 콜백 설정
#         cv2.namedWindow(WINDOW_NAME)
#         cv2.setMouseCallback(WINDOW_NAME, self.mouse_callback)

#     def camera_info_callback(self, msg):
#         if self.K is None:
#             self.K = np.array(msg.k).reshape(3, 3)
#             self.get_logger().info(f"CameraInfo received: fx={self.K[0,0]:.2f}, fy={self.K[1,1]:.2f}, cx={self.K[0,2]:.2f}, cy={self.K[1,2]:.2f}")

#     def depth_callback(self, msg):
#         if self.should_exit:
#             return

#         if self.K is None:
#             self.get_logger().warn('Waiting for CameraInfo...')
#             return

#         # self.depth_mm = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
#         self.depth_mm = self.fix_floor(self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough'))
#         height, width = self.depth_mm.shape

#         # 시각화 이미지 생성
#         depth_vis = np.nan_to_num(self.depth_mm, nan=0.0)
#         depth_vis = np.clip(depth_vis, 0, NORMALIZE_DEPTH_RANGE * 1000)
#         depth_vis = (depth_vis / (NORMALIZE_DEPTH_RANGE * 1000) * 255).astype(np.uint8)
#         self.depth_colored = cv2.applyColorMap(depth_vis, cv2.COLORMAP_JET)

#         # 중심점 표시
#         cx = int(self.K[0, 2])
#         cy = int(self.K[1, 2])
#         cv2.circle(self.depth_colored, (cx, cy), 5, (0, 0, 0), -1)
#         cv2.line(self.depth_colored, (0, cy), (width, cy), (0, 0, 0), 1)
#         cv2.line(self.depth_colored, (cx, 0), (cx, height), (0, 0, 0), 1)

#         cv2.imshow(WINDOW_NAME, self.depth_colored)

#         key = cv2.waitKey(1) & 0xFF
#         if key == ord('q'):
#             self.should_exit = True

#     def fix_floor(self, depth):
#         camera_height_mm = 250  # 바닥에서 렌즈까지 높이, 직접 재서 수정
#         depth = depth.copy()
#         fy, cy = self.K[1, 1], self.K[1, 2]

#         v = np.arange(depth.shape[0])[:, None]
#         floor = fy * camera_height_mm / np.maximum(v - cy, 1)
#         floor = np.broadcast_to(floor, depth.shape)

#         # 가까운 바닥 영역(1.5m 이내)에서 바닥보다 15% 넘게 먼 값만 교체
#         bad = (floor < 1500) & (depth > floor * 1.15)
#         depth[bad] = floor[bad].astype(depth.dtype)
#         return depth

#     def mouse_callback(self, event, x, y, flags, param):
#         if event == cv2.EVENT_LBUTTONDOWN and self.depth_mm is not None:
#             distance_mm = self.depth_mm[y, x]
#             distance_m = distance_mm / 1000.0  # mm → m
#             self.get_logger().info(f"Clicked at (u={x}, v={y}) → Distance = {distance_m:.2f} meters")

# def main():
#     rclpy.init()
#     node = DepthChecker()

#     try:
#         while rclpy.ok() and not node.should_exit:
#             rclpy.spin_once(node, timeout_sec=0.1)
#     except KeyboardInterrupt:
#         pass
#     finally:
#         node.destroy_node()
#         rclpy.shutdown()
#         cv2.destroyAllWindows()

# if __name__ == '__main__':
#     main()

"""OAK-D 깊이 영상을 표시하고, 클릭한 픽셀의 Z축 깊이를 로그에 출력합니다."""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
import numpy as np
import cv2
from cv_bridge import CvBridge, CvBridgeError


# 로봇 번호에 맞춰 같은 OAK-D 카메라의 깊이 영상과 내부 파라미터를 구독합니다.
ROBOT_NUMBER = 8
DEPTH_TOPIC = f'/robot{ROBOT_NUMBER}/oakd/stereo/image_raw'
CAMERA_INFO_TOPIC = f'/robot{ROBOT_NUMBER}/oakd/stereo/camera_info'
MAX_DEPTH_METERS = 5.0         # 원본 코드의 설정값입니다. 실제 색상 범위는 아래 상수를 사용합니다.
NORMALIZE_DEPTH_RANGE = 3.0   # 이 깊이 이상은 화면에서 같은 빨간색으로 표시합니다.
WINDOW_NAME = 'Depth Image (Click to get distance)'

# 작은 미측정 영역을 보정할 때 사용하는 기준입니다.
FILL_WINDOW = (5, 5)          # 대상 픽셀의 주변을 검사하는 창의 너비와 높이입니다.
MAX_HOLE_PIXELS = 16         # 한 구멍에 속할 수 있는 미측정 픽셀의 최대 개수입니다.
MAX_HOLE_SPAN = 5            # 한 구멍을 감싸는 사각형의 최대 너비와 높이입니다.
MIN_NEIGHBORS = 8            # 검사 창 안에 있어야 할 원본 측정 픽셀의 최소 개수입니다.
DEPTH_TOLERANCE_MM = 50.0    # 주변 깊이 차이를 판단할 때 사용하는 기본 허용 폭입니다.
DEPTH_TOLERANCE_RATIO = 0.03 # 주변 최소 깊이에 곱해 상대 허용 폭을 구하는 비율입니다.


class DepthChecker(Node):
    def __init__(self):
        super().__init__('depth_checker')
        self.bridge = CvBridge()
        self.K = None                  # CameraInfo의 3×3 내부 파라미터 행렬입니다.
        self.should_exit = False
        self.depth_mm = None           # 화면과 클릭에 사용하는 최신 깊이 배열입니다.
        self.depth_colored = None      # 컬러맵과 중심선이 적용된 화면입니다.
        self.filled_mask = None        # 주변 픽셀로 추정한 위치는 True입니다.

        self.subscription = self.create_subscription(
            Image,
            DEPTH_TOPIC,
            self.depth_callback,
            10,
        )
        self.camera_info_subscription = self.create_subscription(
            CameraInfo,
            CAMERA_INFO_TOPIC,
            self.camera_info_callback,
            10,
        )

        # 창을 먼저 만들고, 클릭 이벤트를 받을 함수를 연결합니다.
        cv2.namedWindow(WINDOW_NAME)
        cv2.setMouseCallback(WINDOW_NAME, self.mouse_callback)

    def camera_info_callback(self, msg):
        """첫 CameraInfo에서 초점 거리와 주점 좌표를 읽습니다."""
        if self.K is None:
            # fx, fy는 픽셀 단위의 초점 거리이며 cx, cy는 영상에서 카메라 광축이
            # 통과하는 주점 좌표입니다. 화면의 십자 중심을 cx, cy에 표시합니다.
            self.K = np.array(msg.k).reshape(3, 3)
            self.get_logger().info(
                f'CameraInfo received: fx={self.K[0, 0]:.2f}, fy={self.K[1, 1]:.2f}, '
                f'cx={self.K[0, 2]:.2f}, cy={self.K[1, 2]:.2f}'
            )

    def depth_callback(self, msg):
        """깊이 프레임 한 장에서 작은 미측정 영역을 채우고 화면에 표시합니다."""
        if self.should_exit:
            return

        if self.K is None:
            self.get_logger().warning('Waiting for CameraInfo...', throttle_duration_sec=2.0)
            return

        try:
            # 센서의 원래 값과 자료형을 보존해 읽습니다. 16비트 깊이는 mm로
            # 취급하고, 32FC1로 들어오는 미터 값은 mm로 환산합니다.
            raw_depth_mm = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
        except (CvBridgeError, ValueError) as exc:
            self.get_logger().warning(f'Cannot read depth image: {exc}', throttle_duration_sec=2.0)
            return
        if msg.encoding == '32FC1':
            raw_depth_mm = raw_depth_mm * 1000.0
        if raw_depth_mm.ndim != 2 or not raw_depth_mm.size:
            self.get_logger().warning('Expected a single-channel depth image.', throttle_duration_sec=2.0)
            return

        # 같은 프레임의 원본 측정값으로 미측정 픽셀만 채웁니다. 복사본에
        # 추정값을 기록하므로 입력 배열과 유효한 측정값을 그대로 보존합니다.
        self.depth_mm = raw_depth_mm.copy()
        self.filled_mask = self.fill_small_holes(raw_depth_mm, self.depth_mm)
        height, width = self.depth_mm.shape

        # 원래와 같이 0~3,000 mm를 0~255로 변환합니다. JET 컬러맵의 낮은
        # 인덱스는 파란색 계열, 높은 인덱스는 빨간색 계열입니다. 색상에만
        # 상한을 적용하므로 화면에서 같은 빨간색이어도 클릭 거리는 다를 수 있습니다.
        missing = ~np.isfinite(self.depth_mm) | (self.depth_mm <= 0)
        depth_vis = np.where(missing, 0, self.depth_mm)
        depth_vis = np.clip(depth_vis, 0, NORMALIZE_DEPTH_RANGE * 1000)
        depth_vis = (depth_vis / (NORMALIZE_DEPTH_RANGE * 1000) * 255).astype(np.uint8)
        self.depth_colored = cv2.applyColorMap(depth_vis, cv2.COLORMAP_JET)
        self.depth_colored[missing] = (28, 28, 28)  # 남은 미측정 픽셀은 짙은 회색입니다.

        # 처음 코드와 같이 카메라 주점에 점과 가로·세로 중심선을 표시합니다.
        cx = int(self.K[0, 2])
        cy = int(self.K[1, 2])
        cv2.circle(self.depth_colored, (cx, cy), 5, (0, 0, 0), -1)
        cv2.line(self.depth_colored, (0, cy), (width, cy), (0, 0, 0), 1)
        cv2.line(self.depth_colored, (cx, 0), (cx, height), (0, 0, 0), 1)
        cv2.imshow(WINDOW_NAME, self.depth_colored)

        # OpenCV 창의 이벤트를 처리하고, q가 입력되면 메인 루프를 끝냅니다.
        key = cv2.waitKey(1) & 0xFF
        if key == ord('q'):
            self.should_exit = True

    def fill_small_holes(self, raw_depth_mm, corrected_depth_mm):
        """원본 이웃에서 깊이를 추정해 보정 배열에 넣고, 채운 위치를 반환합니다."""
        missing = ~np.isfinite(raw_depth_mm) | (raw_depth_mm <= 0)
        filled = np.zeros_like(missing)
        if not missing.any():
            return filled

        # 상하좌우나 대각선으로 닿는 미측정 픽셀에 같은 영역 번호를 붙입니다.
        # 영역 번호 0은 원본에서 측정값이 있는 배경 픽셀에 해당합니다.
        _, labels, stats, _ = cv2.connectedComponentsWithStats(
            missing.astype(np.uint8), connectivity=8
        )
        height, width = raw_depth_mm.shape
        left = stats[:, cv2.CC_STAT_LEFT]
        top = stats[:, cv2.CC_STAT_TOP]
        hole_width = stats[:, cv2.CC_STAT_WIDTH]
        hole_height = stats[:, cv2.CC_STAT_HEIGHT]

        # 넓거나 길게 이어진 구멍과 화면 경계에 닿은 구멍은 미측정으로 둡니다.
        eligible = (
            (stats[:, cv2.CC_STAT_AREA] <= MAX_HOLE_PIXELS)
            & (hole_width <= MAX_HOLE_SPAN)
            & (hole_height <= MAX_HOLE_SPAN)
            & (left > 0)
            & (top > 0)
            & (left + hole_width < width)
            & (top + hole_height < height)
        )
        eligible[0] = False
        if not eligible.any():
            return filled

        # 측정 픽셀을 1, 미측정 픽셀을 0으로 표시한 배열에 5×5 합계를
        # 적용하면 각 픽셀 주변의 원본 측정값 개수를 얻을 수 있습니다.
        measured = np.where(missing, 0, raw_depth_mm).astype(np.float32)
        count = cv2.boxFilter(
            (~missing).astype(np.uint8), cv2.CV_32F, FILL_WINDOW,
            normalize=False, borderType=cv2.BORDER_CONSTANT,
        )
        # 침식은 주변의 최솟값을, 팽창은 최댓값을 구합니다. 미측정 위치에
        # 각각 +Inf와 0을 넣으면 유효한 양수 깊이가 있을 때 그 값들끼리 비교됩니다.
        kernel = np.ones(FILL_WINDOW, dtype=np.uint8)
        nearest = cv2.erode(np.where(missing, np.inf, measured), kernel)
        farthest = cv2.dilate(measured, kernel)

        # 주변 깊이의 차이가 50 mm와 최소 깊이의 3% 중 큰 값 이내여야 합니다.
        # 예를 들어 1 m에서는 50 mm, 2 m에서는 60 mm까지 허용합니다.
        # 물체와 배경처럼 서로 다른 거리가 섞이면 보정 대상에서 빠집니다.
        tolerance = np.maximum(DEPTH_TOLERANCE_MM, DEPTH_TOLERANCE_RATIO * nearest)
        filled = (
            eligible[labels]
            & (count >= MIN_NEIGHBORS)
            & ((farthest - nearest) <= tolerance)
        )
        if not filled.any():
            return filled

        # 5×5 창의 깊이 합을 유효 픽셀 개수로 나눈 평균을 대상에만 넣습니다.
        # 합계는 원본 프레임에서 계산하므로 앞서 채워진 깊이가 다음 계산에 섞이지 않습니다.
        total = cv2.boxFilter(
            measured, cv2.CV_64F, FILL_WINDOW,
            normalize=False, borderType=cv2.BORDER_CONSTANT,
        )
        corrected_depth_mm[filled] = total[filled] / count[filled]
        return filled

    def mouse_callback(self, event, x, y, flags, param):
        """클릭한 픽셀의 거리와 주변 5×5 원본 깊이 통계를 함께 출력합니다."""
        if event == cv2.EVENT_LBUTTONDOWN and self.depth_mm is not None:
            height, width = self.depth_mm.shape
            if not (0 <= x < width and 0 <= y < height):
                return

            # OpenCV는 (x, y) 순서로 좌표를 주고 NumPy 배열은 [행, 열]로 접근합니다.
            # 클릭 거리는 화면에 표시하는 깊이를 그대로 사용합니다. 클릭한 곳에
            # 보정값이 있으면 추정값임을 표시하고, 깊이가 없어도 주변 통계는 출력합니다.
            distance_mm = self.depth_mm[y, x]
            if np.isfinite(distance_mm) and distance_mm > 0:
                distance_m = distance_mm / 1000.0
                estimate = ' (estimated from neighbors)' if self.filled_mask[y, x] else ''
                click_result = f'Distance = {distance_m:.2f} meters{estimate}'
            else:
                click_result = 'No valid depth'

            # 클릭점을 중심으로 좌우·상하 2픽셀을 포함합니다. 슬라이스의 끝은
            # 포함되지 않으므로 +3을 사용하며, 화면 가장자리에서는 영역을 잘라냅니다.
            rows = slice(max(0, y - 2), min(height, y + 3))
            cols = slice(max(0, x - 2), min(width, x + 3))
            window_mm = self.depth_mm[rows, cols]
            filled = self.filled_mask[rows, cols]

            # 원본에서 유효했던 픽셀은 보정 후에도 값이 같습니다. 보정으로 넣은
            # 값과 0 이하, NaN, Inf를 제외하면 원본 측정값만 남습니다.
            valid = np.isfinite(window_mm) & (window_mm > 0) & ~filled
            valid_count = np.count_nonzero(valid)

            # 중앙값은 유효한 원본 깊이만 모아서 계산한 뒤 mm에서 m로 환산합니다.
            # 유효 픽셀이 없으면 중앙값을 N/A로 표시합니다. 픽셀 수의 분모는
            # 화면 안에 포함된 검사 영역의 크기이므로 모서리에서는 25보다 작습니다.
            median_result = 'N/A'
            if valid_count:
                median_m = np.median(window_mm[valid]) / 1000.0
                median_result = f'{median_m:.3f} m'

            self.get_logger().info(
                f'Clicked at (u={x}, v={y}) → {click_result} | '
                f'5x5 raw median = {median_result} | valid pixels = {valid_count}/{window_mm.size}'
            )


def main():
    rclpy.init()
    node = DepthChecker()

    try:
        # 한 번에 ROS 이벤트를 하나씩 처리합니다. 깊이 콜백에서 q를 받으면
        # should_exit이 True가 되어 루프를 빠져나갑니다.
        while rclpy.ok() and not node.should_exit:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
        cv2.destroyAllWindows()


if __name__ == '__main__':
    main()