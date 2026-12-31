# 고정 웹캠의 RC카 감지로 TurtleBot4 이동

별도 기능인 AMR 2대의 언도킹·재도킹 연동 계획는 [1차 통합 README](README_phase1.md)에 있다.

웹캠 영상의 RC카 위치를 저장된 SLAM 맵 좌표로 변환한다. TurtleBot4의 카메라가 같은 RC카를 감지하지 못하는 동안에만 Nav2의 `NavigateToPose` 액션을 요청한다. 기본값은 미리보기이며, 이동과 자동 도킹 해제는 각각 켜야 한다.

## 맵과 현장 보정

- Nav2/AMCL에는 `12_24_13_08.pgm`을 참조하는 원본 SLAM YAML을 사용한다. 첨부에는 PGM 두 장이 있고, 해상도와 원점은 실행 중인 `map` 토픽의 `OccupancyGrid.info`에서 읽는다. 저장된 YAML이 없다면 기존 SLAM 세션에서 맵을 다시 저장한 뒤, 같은 픽셀 배치인지 확인한다.
- 표시본의 290 × 124 이미지에서 왼쪽 위가 `(0,0)`이다. 도킹점은 대략 `(276.5,64.5)`, 웹캠은 `(273.5,90.5)`다. 도킹점은 RViz의 **2D Pose Estimate**로 초기 위치를 잡을 때 참고하고 로봇이 바라보는 방향도 함께 지정한다.
- 실제 주행할 바닥에 기준점을 최소 4개 표시하고, 각 점의 **웹캠 영상 픽셀**과 같은 위치의 **원본 PGM 픽셀**을 짝짓는다. 일직선 위에 놓지 말고 웹캠이 담당할 영역을 둘러싸도록 배치한다. 아래 `floor_pairs`에 `[영상 u, 영상 v, 맵 열, 맵 행]` 순서로 넣는다. 지도상 웹캠 본체와 도킹점 좌표만으로는 영상과 바닥의 대응을 계산할 수 없다.
- 운영할 웹캠 해상도, 렌즈 보정, 설치 각도로 캘리브레이션한다. 바닥 변환은 기준점의 볼록 다각형 안에서만 적용한다. 별도로 잰 바닥점에서 RViz의 변환 결과를 확인한다. RC카에 낮게 붙인 마커 중심을 바닥점의 근사로 사용하므로, 마커가 높거나 카메라가 비스듬하면 오차가 커질 수 있다. 기존 검출기가 있다면 RC카의 바닥 접점에 해당하는 영상 픽셀을 사용하는 편이 정확하다.

## 실행

ROS Jazzy와 기존 TurtleBot4 워크스페이스를 소스한 터미널에서 빌드한다. 아래 예시는 기존 코드의 `/robot8` 네임스페이스를 사용한다. 각 명령은 같은 ROS 도메인과 워크스페이스 환경에서 실행한다.

```bash
source /opt/ros/jazzy/setup.bash
source ~/turtlebot4_ws/install/local_setup.bash
cd ~/rokey_ws
colcon build --packages-select rokey_pjt
source install/local_setup.bash
```

같은 서비스를 이미 실행 중이면 해당 실행을 사용한다. 로컬 TurtleBot4 패키지에서 저장된 맵과 Nav2를 시작하는 명령은 다음과 같다.

```bash
ros2 launch turtlebot4_navigation localization.launch.py namespace:=robot8 map:=/절대경로/12_24_13_08.yaml
ros2 launch turtlebot4_navigation nav2.launch.py namespace:=robot8
```

검출기 예제는 두 카메라에서 같은 `DICT_4X4_50` ID 0을 찾는다. 아래 명령으로 만든 마커를 인쇄해 RC카에 가급적 낮게 붙인다.

```bash
/usr/bin/python3 -c "import cv2; a=cv2.aruco; d=a.getPredefinedDictionary(a.DICT_4X4_50); make=getattr(a,'generateImageMarker',None) or a.drawMarker; cv2.imwrite('/tmp/rc_car_id0.png',cv2.copyMakeBorder(make(d,0,300),50,50,50,50,cv2.BORDER_CONSTANT,value=255))"
```

```bash
# 고정 USB 웹캠. 실제 장치 경로를 지정한다.
ros2 run rokey_pjt rc_car_marker --ros-args \
  -r __ns:=/robot8 -r __node:=webcam_rc_car \
  -p video_device:=/dev/video0 -r image:=webcam/image_raw \
  -r rc_car_pixel:=webcam_rc_car_pixel -r rc_car_visible:=webcam_rc_car_visible

# TurtleBot4 OAK-D. 실제 RGB 토픽 이름이 다르면 해당 이름으로 바꾼다.
ros2 run rokey_pjt rc_car_marker --ros-args \
  -r __ns:=/robot8 -r __node:=onboard_rc_car \
  -p compressed:=true -r image:=oakd/rgb/image_raw/compressed \
  -r rc_car_visible:=onboard_rc_car_visible -r rc_car_pixel:=onboard_rc_car_pixel
```

이미 ROS로 나오는 웹캠 영상이 있으면 첫 명령에서 `video_device`를 빼고 `image:=`를 실제 영상 토픽에 맞춘다. 압축 영상이면 `compressed:=true`도 추가한다. 기존 RC카 검출기로 교체할 경우 `webcam_rc_car_pixel`에 카메라 영상의 타임스탬프가 포함된 `geometry_msgs/msg/PointStamped`를 발행하고 `point.x/y`에는 영상 픽셀을 넣는다. `onboard_rc_car_visible`에는 `std_msgs/msg/Bool`을 매 프레임 발행한다. 유효한 영상에서 RC카를 못 찾았을 때만 `false`를 발행한다. 카메라나 검출기가 끊기면 메시지 발행을 중단한다.

`/robot8/webcam/image_raw`의 프레임을 사용해 픽셀을 잰 다음 `/tmp/webcam_fallback.yaml`을 작성한다. 아래는 형식 예시이며, 숫자는 실제 대응점으로 교체한다. ROS 파라미터 배열의 값은 모두 소수점이 있는 실수로 적는다.

```yaml
/robot8/webcam_fallback_nav:
  ros__parameters:
    floor_pairs: [
      150.0, 130.0, 230.0, 50.0,
      480.0, 130.0, 265.0, 50.0,
      480.0, 350.0, 265.0, 80.0,
      150.0, 350.0, 230.0, 80.0
    ]
    enabled: false
    auto_undock: false
```

```bash
ros2 run rokey_pjt webcam_fallback_nav --ros-args \
  -r __ns:=/robot8 --params-file /tmp/webcam_fallback.yaml
ros2 topic echo /robot8/webcam_rc_car_map
ros2 topic echo /robot8/webcam_goal_preview
```

목표 미리보기는 웹캠 좌표가 유효하고 TurtleBot4 쪽 `false`가 수신되고 있을 때 출력된다. RViz에서 변환된 점과 미리보기 위치가 실물과 맞는지 확인한 뒤 이동을 켠다. 도킹 중 자동으로 도킹 해제할 경우 `auto_undock`도 켠다.

```bash
ros2 param set /robot8/webcam_fallback_nav enabled true
ros2 param set /robot8/webcam_fallback_nav auto_undock true  # 선택
ros2 param set /robot8/webcam_fallback_nav enabled false    # 이동을 해제할 때
```

목표는 RC카 방향으로 접근하되 기본 0.70 m 거리를 둔다. 점유 또는 미확인 셀, 맵 경계에 너무 가까운 목표는 보내지 않는다. TurtleBot4 카메라가 RC카를 다시 보거나 감지 신호가 끊기면 실행 중인 액션의 취소를 요청한다. RC카가 기본 0.35 m 이상 이동하면 기존 목표를 취소하고 새 위치를 평가한다. TF 프레임이 다르면 `base_frame`을 설정한다. TF 토픽 자체를 네임스페이스에 둔 구성에서는 `-r /tf:=/robot8/tf -r /tf_static:=/robot8/tf_static`을 추가한다.
