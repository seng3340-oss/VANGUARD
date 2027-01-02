# swat_tactics: 두 대 전술 수색 (TurtleBot 4 두 대, ROS 2 Jazzy)

두 로봇이 **기존 맵을 아는 상태로** 시작해 선포 한 번으로 **복도 → 큰 방 → 작은 방**을 이어서 확인하고, **기존 맵에 없던 물체**를 찾아 박스, 폭탄, 가방, 테러범, 인질로 구분합니다.
(맵 없이 SLAM 으로 시작하는 방식도 `localization:=slam` 으로 그대로 쓸 수 있습니다.)
비무장 정찰입니다. "엄호"는 짝이 움직이는 쪽을 카메라로 비추고 알리는 것입니다. 테러범인지 민간인인지의 최종 판단은 관제 요원이 합니다.

| 모드 | 언제 | 두 로봇의 움직임 |
|---|---|---|
| 1단계 복도 | 관제 요원이 테러 상황을 선포하면 바로 | 두 대가 함께 움직이며 서로 다른 쪽의 미확인 구역을 확인한다. 다 보면 **선포를 다시 기다리지 않고** 큰 방 문 앞으로 간다 |
| 2단계 큰 방 | 복도 확인이 끝난 뒤 | 문밖 양옆에 선 뒤 1초쯤 차이로 출발해 곧은 길로 엇갈려 진입. 그다음 **두 대가 동시에** 움직이며 서로 다른 쪽과 짝의 등 뒤를 본다 (0.26 m/s). **잠깐이라도 서면 아직 확인 안 된 쪽으로 돌아본다** |
| 3단계 작은 방 | 큰 방을 끝낸 뒤 그 안의 작은 방 | 한 대 진입, 한 대 문밖 경계. 안에서 테러범이나 인질을 찾으면 문밖 로봇도 합류해, 한 대는 사람을 계속 보고 한 대는 남은 사각지대를 본다 |

## 1. 폴더와 파일

```
swat_interfaces/                 메시지와 서비스
  msg/TacticalTask.msg           mission_manager -> 로봇: 지금 할 동작 하나
  msg/TacticalStatus.msg         로봇 -> mission_manager: 결과, 위치
  msg/Detection.msg              amr_detector -> mission_manager: 탐지 하나
  msg/MapObject(s).msg           map_compare -> mission_manager: 기존 맵에 없던 물체 목록
  msg/Target.msg, MissionState.msg   관제 화면용 대상 목록, 임무 상태
  srv/DeclareEmergency.srv       테러 상황 선포 (목표 x, y)
swat_tactics/
  config/swat_real_site.yaml ★   실제 로봇이 쓰는 파일(기본값): 로봇 이름. 나머지는 swat_map_site.yaml 을 물려받는다
  config/swat_map_site.yaml ★    SLAM 맵(SWAT_map)과 도면 → 맵 변환(map_pose). 나머지는 demo_site.yaml 을 물려받는다
  config/SWAT_map.yaml, .pgm     시연장에서 SLAM 으로 딴 맵 (5 cm 격자, 받은 파일 그대로)
  config/demo_site.yaml     ★    실제 시연장(5.5 x 3.6 m): 방, 문, 출발 자세, 순찰 지점, 좁은 맵용 거리(tuning). 도면 좌표
  config/demo_site_map.yaml, .pgm      실제 시연장 기존 맵(확정 맵: 작은 방 가림막을 입구 쪽으로 50 cm 옮김). 아이작심용 실제시연장맵_확정.usd 의 벽을 2.5 cm 격자로 옮긴 것
  config/temp_airport.yaml       임시 공항 맵(14 x 10 m)의 현장 정보
  config/temp_airport_map.yaml, .pgm   임시 공항 맵의 기존 맵 (map_server 형식)
  launch/tactics.launch.py       전체 실행 (로봇마다 위치 추정 + Nav2 + tactical_search, 노트북에 나머지)
  launch/show_site.launch.py     RViz 에서 자리 확인 (로봇은 움직이지 않는다)
  swat_tactics/
    core/                        판단과 계산. ROS 를 쓰지 않아 단위 테스트가 쉽다
      mission_logic.py  ★        임무 상태 머신. 분기 B01~B15 가 여기 있다 (B13 일부는 tactical_search_node)
      room_search.py    ★        다음에 볼 자리 고르기 (Next-Best-View)
      map_compare.py    ★        기존 맵과 라이다를 비교해 없던 물체 찾기
      map_merge.py               두 SLAM 지도 맞추고 합치기 (slam 방식에서만)
      scan_filter.py             라이다에서 짝 로봇 지우기
      entry.py                   문밖 대기 자리, 교차 진입 자리
      keep_apart.py     ★        두 로봇 길이 겹치면 한 대가 기다리기 (몸 사이 15 cm)
      partner_range.py  ★        내 라이다에 찍힌 짝을 찾아 짝까지의 거리를 직접 재기
      target_registry.py         탐지 모으기, 폭탄과 가방의 두 방향 확인, 새 물체의 이름표
      site.py                    현장 yaml 읽기와 검사. Tuning: 맵 크기에 따라 바꾸는 거리
      grid.py, geometry.py       격자 지도, 좌표 변환
    nodes/                       ROS 메시지와 core 를 잇는 노드
      mission_manager_node.py    MissionManager
      tactical_search_node.py    TacticalSearch (Nav2 액션을 부르는 유일한 곳)
      map_compare_node.py        MapCompareNode
      map_merger_node.py         MapMergerNode (slam 방식에서만)
      scan_filter_node.py        ScanFilter (위치 추정에 짝을 지운 라이다를 준다)
      nav_starter_node.py        NavStarter (위치 추정과 Nav2 를 차례로 켠다. 켜지다 멈추면 그 자리부터 다시)
      show_site_node.py          ShowSite (방, 문, 대기, 순찰, 출발 자리를 RViz 에 그린다)
      common.py                  메시지 변환, QoS
    nav_params.py                turtlebot4_navigation 기본 설정에서 바꾼 Nav2, SLAM 값
  test/                          단위 테스트
swat_sim/                        가상 로봇 두 대와 더미 탐지 (시험용, 리뷰 대상 아님)
swat_gazebo/                     가제보 시연장과 터틀봇4 두 대. 사양과 robot2, robot8 실측값 (시험용, `docs/amr/가제보_실행_방법.md`)
```

## 2. 노드와 통신

```
 [scan_filter ×2] --/robotN/scan_filtered--> [AMCL ×2] <-- 기존 맵 -- [map_server ×2]
        |                                       |
        +--/robotN/scan_filtered--> [map_compare] <--위치(/robotN/tf)
                                        |--/swat/new_objects--> [mission_manager]
                                        |--/swat/map, /swat/seen--> [tactical_search ×2] --/robotN/virtual_obstacles--> [Nav2 ×2]
 [amr_detector ×2] --/robotN/detections--> [mission_manager] --/robotN/tactical_task--> [tactical_search ×2] --액션--> [Nav2 ×2]
                                              ^---------------/robotN/tactical_status--------------|
```

| 이름 | 형식 | 보내는 곳 → 받는 곳 | 내용 |
|---|---|---|---|
| /robotN/scan_filtered | sensor_msgs/LaserScan | scan_filter → amcl(또는 slam_toolbox), map_compare | 짝 로봇이 찍힌 점을 지운 라이다. Nav2 는 원래 scan 을 쓴다 |
| /robotN/scan | sensor_msgs/LaserScan | 로봇 → Nav2, scan_filter, tactical_search, nav_starter | 원래 라이다. tactical_search 는 짝의 실제 위치를 재는 데 쓴다 |
| /swat/new_objects | swat_interfaces/MapObjects | map_compare → mission_manager | 기존 맵에 없던 물체의 번호, 위치, 크기 (1 Hz) |
| /robotN/virtual_obstacles | sensor_msgs/PointCloud2 | tactical_search → Nav2 costmap | 라이다에 안 보이거나 작게 보이는 것을 원으로 넣는다: 짝의 몸통, 투명 박스, 폭탄과 가방 둘레 |
| /robotN/tactical_task | swat_interfaces/TacticalTask | mission_manager → tactical_search | HOLD, GOTO, SWEEP_STEP, COVER, GUARD, OBSERVE |
| /robotN/tactical_status | swat_interfaces/TacticalStatus | tactical_search → mission_manager, 짝, map_merger | RUNNING, DONE, FAILED, EMPTY, 위치, 가려는 자리와 거기서 볼 방향(goal_yaw) (5 Hz). 짝은 이것을 보고 다른 쪽을 고른다 |
| /robotN/detections | swat_interfaces/Detection | amr_detector → mission_manager | 이름표, 신뢰도, 그 로봇의 map 좌표 |
| /robotN/site_transform | geometry_msgs/TransformStamped | map_compare(또는 map_merger) → tactical_search, mission_manager | 로봇의 map → 공통 좌표 site. 기존 맵을 쓰면 현장 yaml 의 map_pose 를 뒤집은 값이고 두 대가 같다 |
| /robotN/seen | nav_msgs/OccupancyGrid | tactical_search → map_compare(또는 map_merger) | 그 로봇의 카메라가 본 바닥 (1 Hz) |
| /swat/map, /swat/seen | nav_msgs/OccupancyGrid | map_compare(또는 map_merger) → tactical_search, 관제 | 기존 맵 + 새로 생긴 것, 두 대가 본 바닥 (1 Hz) |
| /swat/mission_state | swat_interfaces/MissionState | mission_manager → 관제, tactical_search | 상태, 모드, 역할, 대상 목록 (5 Hz). 대상 위치는 도면 좌표 x, y 와 맵 좌표 map_x, map_y 를 함께 보낸다. 0.5초 끊기면 로봇이 멈춘다 |
| /swat/stop | std_srvs/Trigger | 관제 → mission_manager | 정지. 다시 시작하려면 1호 launch 를 다시 켠다 |
| /swat/start_patrol | std_srvs/Trigger | 평소에는 없음 | 순찰은 평시 모드라 이 코드의 일이 아니다. mission_manager 를 `enable_patrol:=true` 로 켤 때만 생긴다(이전 방식과 비교용) |
| /swat/declare_emergency | swat_interfaces/DeclareEmergency | 관제 → mission_manager | 테러 상황 선포. x, y 는 **맵 좌표**(RViz 에서 읽은 값) |
| /swat/patrol_stopped | std_srvs/Trigger | patrol_node(swat_patrol) → mission_manager | 순찰이 멈췄다는 연락. 선포를 받으면 mission_state 가 EMERGENCY 가 되고, 이 연락을 받은 뒤 도크에서 나와 출동한다. patrol_node 없이 쓸 때는 로봇이 멈춘 것을 보고 직접 부른다 |
| /swat/release | std_srvs/Trigger | 관제 → mission_manager | 상황 해제. 수색이 끝난(REPORT) 뒤에 부른다. RETURN 으로 바뀌고 한 대씩 도킹한 뒤 STANDBY 로 돌아간다 |
| /robotN/leave_dock, /robotN/go_dock | irobot_create_msgs 의 Undock, Dock 액션 | mission_manager, patrol_node → dock_node(swat_patrol) | 도크에서 나오기, 도크로 돌아가기. 이미 그 상태면 바로 성공 |

사용하는 Nav2: `navigate_to_pose`(자리로 이동), `spin`(제자리 회전) 액션, `speed_limit` 토픽(평소 100 %, 짝이 먼저 지나갈 때 35~100 %), `bt_navigator/get_state`(Nav2 가 켜졌는지 확인), `map_server` 와 `amcl`(기존 맵에서 위치 잡기), costmap 의 장애물 층(`scan` + `virtual_obstacles`).
이 패키지는 `cmd_vel` 을 직접 내보내지 않습니다. 모든 이동이 Nav2 의 장애물 회피와 충돌 감시를 거칩니다.

## 3. 상태와 분기

```
STANDBY → CORRIDOR → STACK → CROSS_ENTRY → SWEEP ─(의심 물건 있음)→ VERIFY ─┐
                       ↑                                                    ├→ 다음 방 → … → REPORT
                       └─ SMALL_STACK → SMALL_ENTRY ─(사람 발견)→ JOIN → SWEEP ┘
```

| 번호 | 갈림길 | 함수 (core/mission_logic.py) |
|---|---|---|
| B01 | 선포: 무시(이미 출동 중) / 출동. 복도(`corridor`)가 설정에 있으면 복도 확인부터, 없으면 바로 큰 방 | declare, _corridor, TacticalSearch.forget_seen |
| B02 | 방 종류: 큰 방 교차 진입 / 작은 방 진입 + 문밖 경계 | _next_room, _small_stack |
| B03 | 문밖 대기: 둘 다 도착 / 시간 초과(120초) | _stacked |
| B04 | 먼저 들어갈 로봇: 문에 더 가까운 쪽 | _lead |
| B05 | 두 번째 로봇 출발: 두 길이 엇갈리는 점에서 부딪히지 않을 차이가 남 / 시간 초과 | _cross_entry, entry.crossing_gap |
| B06 | 진입 끝: 두 대 모두 문을 지났고 한 대라도 자기 구석에 도착 / 40초 지남. 도착한 로봇부터 수색을 시작한다 | _cross_entry |
| B07 | 한 자리를 끝냄: 짝이 안 보는 다음 자리로 / 볼 곳이 없으면 찾은 테러범이나 짝의 등 뒤를 지켜봄. 서 있는 동안에는 언제나 확인 안 된 쪽이 먼저 | _sweep, _judge, _watch_for, TacticalSearch.look_around, RoomSearch.idle_yaw |
| B08 | 작은 방에 들어간 뒤 테러범이나 인질을 찾음: 합류 | _small_entry, _start_join |
| B09 | 합류 끝: 앞 로봇이 10초 넘게 지켜봤고 짝이 사각지대를 한 번 이상 확인함 / 60초 한도 | _join |
| B10 | 위험 의심 물건: 60도(시연장은 40도) 넘게 다른 방향에서 확인 / 볼 자리 없음 | on_detection, _verify |
| B11 | 방 끝: 두 대 모두 더 볼 곳 없음 | _sweep, _small_entry |
| B12 | 남은 방 있음 / 임무 끝 | _next_room |
| B13 | 이동 실패, 상태 끊김, 재개, 정지, 짝에게 양보(길이 겹치거나 15 cm 안으로 붙을 때) | _patrol, _stacked, _small_entry, _status_lost, stop, TacticalSearch.tick, TacticalSearch.on_failed, TacticalSearch.keep_apart, keep_apart.must_wait |
| B14 | 기존 맵에 없던 물체: 등록 / 다시 보니 없으면 뺌 | on_new_objects |
| B15 | 그 물체의 종류: 박스는 돌아감 / 폭탄, 가방은 B10 / 사람은 보고(작은 방이면 B08) / 모르면 가서 보고, 그래도 모르면 '모름' | _name_objects, _verify, _after_room |

로그 형식: `[B05][robot2] 이유 -> 결과`. 상태가 바뀌면 `[상태] A -> B (방)`.

## 4. 실행

```bash
cd ~/VANGUARD && colcon build --packages-select swat_interfaces swat_tactics && source install/setup.bash
# 로봇 없이 (가상 로봇 두 대 + 진짜 AMCL + 진짜 Nav2)
ros2 launch swat_sim sim.launch.py world:=swat               # 실제 시연장, SLAM 으로 딴 맵
ros2 launch swat_sim sim.launch.py world:=demo               # 실제 시연장, 도면으로 만든 맵
ros2 launch swat_sim sim.launch.py world:=demo wall_error:=0.04   # 실제 벽이 맵과 4 cm 까지 어긋난 경우
ros2 launch swat_sim sim.launch.py                        # 임시 공항 맵
ros2 launch swat_sim sim.launch.py localization:=slam     # 맵 없이 시작하는 방식
# 자리가 맵에 맞게 놓였는지 RViz 로 확인 (로봇은 움직이지 않는다)
ros2 launch swat_tactics show_site.launch.py
ros2 launch swat_tactics show_site.launch.py only_marks:=true   # 이미 켜 둔 RViz 에 /swat/site_markers 만 보낸다
# 실제 로봇: 아래 표의 출발 자세에 놓은 뒤 (노트북을 나눠 쓰면 robot:=robot8, robot:=robot2 를 붙인다)
ros2 launch swat_tactics tactics.launch.py               # 기본값이 swat_real_site.yaml (SLAM 맵)이다
ros2 service call /swat/declare_emergency swat_interfaces/srv/DeclareEmergency "{x: 2.46, y: 0.23}"   # 큰 방 가운데, 맵 좌표
ros2 service call /swat/stop std_srvs/srv/Trigger
# 단위 테스트 (ROS 를 켤 필요 없음)
cd src/swat_tactics && python3 -m pytest test
```

### 실제 로봇 두 대를 켜는 순서

1. **통신:** 팀 설정 그대로 씁니다(`/etc/turtlebot4_discovery/setup.bash`: 도메인 8, 디스커버리 서버, `rmw_fastrtps_cpp`, `ROS_SUPER_CLIENT=True`). tactics.launch 는 이 값을 바꾸지 않습니다. `ros2 topic list` 에 두 로봇의 `/robotN/scan` 이 모두 보여야 합니다.
2. **언도킹:** 도킹 중에는 라이다가 꺼져 있어 위치를 못 잡습니다. 두 대 모두 `ros2 action send_goal /robot8/undock irobot_create_msgs/action/Undock "{}"` (다른 한 대는 robot2).
3. **처음 위치:** 아래 표의 출발 자리에 표의 방향으로 놓습니다. AMCL 처음 위치는 이 값으로 자동으로 들어가므로 RViz 에서 따로 찍지 않아도 됩니다. 라이다와 맵 벽이 어긋나 보이면 RViz 의 2D Pose Estimate 로 고칩니다.
4. **실행:** 그 로봇의 로컬라이제이션이나 Nav2 를 따로 켜 두었다면 **먼저 끕니다**(같은 이름이 둘이 되면 안 됩니다).
   - 노트북 하나에 로봇 한 대씩(권장): 노트북 A(먼저) `ros2 launch swat_tactics tactics.launch.py robot:=robot8`, 노트북 B `... robot:=robot2`
   - 노트북 하나에 두 대: `ros2 launch swat_tactics tactics.launch.py`
   - 임무 판단(mission_manager)과 맵 비교(map_compare)는 전체에 하나만 있어야 해서 1호를 켠 노트북에서만 켜집니다(`center:=true/false` 로 바꿀 수 있음). 이 노트북이 꺼지면 두 대 모두 멈춥니다.
   - 두 노트북은 같은 코드와 같은 `swat_real_site.yaml` 을 써야 합니다. 명령어 전체는 `docs/amr/실행_명령어.md` 에 있습니다.
5. **확인:** 로그에 `[켜기][로봇] Nav2 켜짐` 과 `[B13][로봇] 준비됨` 이 두 대 모두 나오면 `/swat/declare_emergency` 를 부릅니다. **두 대가 바로 움직입니다.** 복도, 큰 방, 작은 방이 끝까지 이어집니다.

`nav_starter` 가 map_server, amcl, (위치가 나올 때까지 기다림), Nav2 순서로 켭니다. 답을 놓치면 실제 상태를 다시 보고 이어서 켭니다. 라이다가 안 나오면 로그에 언도킹하라고 나옵니다.
Nav2 의 벽 여유(inflation_radius)는 0.40 m 입니다. 좁은 곳에서 길을 못 찾으면 `inflation_radius:=0.35` 로 줄입니다.

가상 시험(`sim.launch.py`)은 도메인 77 을 따로 써서 실제 로봇에 명령이 가지 않습니다(`SWAT_SIM_DOMAIN` 으로 바꿀 수 있음). 가상 시험에 `ros2 topic echo` 등을 하려면 그 터미널도 `export ROS_DOMAIN_ID=77` 로 맞추고 디스커버리 서버 설정을 풉니다.

### 좌표: 도면과 맵

방, 문, 자리는 도면 좌표(demo_site.yaml)로 적고, `map_pose` 한 줄로 SLAM 맵에 옮깁니다. SLAM 맵이 도면보다 약 180도 돌아가 있고 2도쯤 기울어서, 방을 반듯한 사각형으로 두려면 이쪽이 단순합니다.

맵 x = 5.096 + cos(177.96°)·x − sin(177.96°)·y,  맵 y = 1.138 + sin(177.96°)·x + cos(177.96°)·y,  방향 + 177.96°

벽 선을 맞춰 따로 구해 보니 (5.094, 1.141, 177.95°)로 거의 같았습니다. 옮긴 벽과 SLAM 맵의 벽은 평균 3.0 cm, 95 % 가 7.3 cm 안, 가장 큰 곳이 12.4 cm 차이입니다.

| 자리 | 1호 (맵 x, y) | 2호 (맵 x, y) |
|---|---|---|
| 출발 (방향 −2도) | −0.18, −0.99 | −0.16, −0.40 |
| 순찰 1 → 2 | (0.55, −1.50) → (0.62, 0.55) | (−0.13, 0.37) → (−0.19, −1.28) |

| 방 | 문 (맵 x, y) | 문밖 대기 왼쪽 | 문밖 대기 오른쪽 |
|---|---|---|---|
| 큰 방 A | 1.38, 0.47 | 0.34, 0.96 | 1.04, 0.08 |
| 작은 방 A1 | 3.54, −1.90 | 3.21, −1.25 | 2.42, −1.59 |

**맵을 다시 땄을 때:** pgm, yaml 을 config 에 넣고 `map:` 과 `map_pose` 만 새로 구합니다. 가림막을 옮겼다면 demo_site.yaml 의 방과 자리도 고칩니다. 그다음 `python3 -m pytest test/test_demo_site.py` 로 자리가 벽에 걸리지 않는지 보고, `show_site.launch.py` 로 눈으로 확인합니다.

**로봇 번호:** `swat_real_site.yaml` 의 `robots: [robot8, robot2]` 에서 앞이 1호, 뒤가 2호입니다. 로봇의 토픽에 같은 네임스페이스가 붙어 있어야 합니다.

한 컴퓨터에서 모두 돌릴 때 `ROS_LOCALHOST_ONLY=1` 은 쓰지 마세요. 기본 통신(FastDDS)이 프로세스를 32개쯤까지만 서로 찾아서, 두 대 전체를 켜면 일부 노드가 보이지 않습니다. `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET` 으로 해결했습니다.

## 5. 시험 결과

### 이 판 (2026-12-31, 가제보, 실물에서는 아직 안 돌림)

| | 고치기 전 (4번 평균) | 1 | 2 | 3 | 1~3 평균 | 노트북 나눠 켜기 (robot8, robot2) |
|---|---|---|---|---|---|---|
| 큰 방 문 앞으로 갈 때부터 끝까지 | 179초 | 138초 | 132초 | 164초 | 145초 | 144초 |
| 복도 확인까지 넣은 전체 | (순찰은 따로) | 162초 | 154초 | 189초 | 168초 | 164초 |
| 그동안 서 있던 시간 (두 대 합, 복도 빼고) | 254초 | 174초 | 154초 | 226초 | 185초 | 183초 |
| 미확인 쪽을 두 대 다 안 보던 시간 | 29초 (16~44) | 18초 | 19초 | 5초 | 14초 | 안 잼 |
| 찾은 물건 | 5개 확정 | 5개 확정 | 5개 확정 | 5개 확정 | | 5개 확정 |
| 부딪힘 / 두 로봇 몸 사이 가장 가까울 때 | 0 / 18~21 cm | 0 / 21 cm | 0 / 21 cm | 0 / 21 cm | | 0 / 21 cm |

- 단위 테스트 163개 통과, 1개 건너뜀. 위치는 시뮬레이터의 실제 값으로, 0.5초마다 쟀습니다. 가제보는 `swat_gazebo`, 노트북 나눠 켜기는 물리 엔진이 없는 `swat_sim` 입니다.
- 고치는 도중의 코드에서는 폭탄을 못 찾고 끝난 적이 한 번 있습니다(아래 28). 고친 뒤 8번은 모두 찾았습니다.
- **미확인 쪽을 아무도 안 보는 순간이 아직 있습니다.** 대부분 큰 방에서 두 대가 함께 돌거나 자리를 옮기는 때입니다. 한 번에 가장 길게 5.5초였습니다.

### 이전 판 (2026-12-29, SLAM 으로 딴 시연장 맵)

- 단위 테스트 155개 통과: 좌표와 맵 검사(도면 맵, SLAM 맵), 시연장 설정, 길 겹침, 맵 비교, 탐지 모으기, 지도 합치기, 볼 자리 고르기, 라이다 거르기, 분기 B01~B15.
- 전체 시험: 가상 로봇 두 대 + 진짜 AMCL + 진짜 Nav2. 46초 순찰한 뒤(당시 방식) 사건을 선포하면 물건을 놓습니다. 큰 방: 박스, 폭탄처럼 보이는 가방. 작은 방 맨 안쪽: 테러범, 인질, 진짜 폭탄. 2호는 일부러 6 cm, 3도 어긋나게 놓았습니다. 물리 엔진은 없습니다.
- 같은 코드로 이어서 6번 돌렸습니다. 가상 라이다에도 짝이 둥근 몸통이 아니라 기둥 네 개와 라이다 상자로 보이게 했습니다. SLAM 맵 시험은 맵에 찍힌 벽을 그대로 실제 벽으로 썼습니다.

| | 1차 (SLAM 맵) | 2차 (SLAM 맵) | 3차 (SLAM 맵) | 4차 (도면 맵, 벽 4 cm 어긋남) | 5차 (도면 맵, 벽 4 cm 어긋남) | 6차 (도면 맵, 벽 4 cm 어긋남) |
|---|---|---|---|---|---|---|
| 선포부터 끝까지 | 148초 | 153초 | 181초 | 143초 | 140초 | 144초 |
| 찾은 물건 | 5개 모두 확정 | 5개 모두 확정 | 5개 모두 확정 | 5개 모두 확정 | 5개 모두 확정 | 5개 모두 확정 |
| 부딪힘 | 0 | 0 | 0 | 0 | 0 | 0 |
| 두 로봇 몸 사이 가장 가까울 때 | 18.6 cm | 19.4 cm | 17.1 cm | 21.1 cm | 17.5 cm | 21.1 cm |
| 위치 오차 (최대) | 0.12 m | 0.12 m | 0.12 m | 0.12 m | 0.14 m | 0.13 m |
| 막혀서 Nav2 가 경로 따라가기를 포기한 횟수 | 0 | 0 | 0 | 0 | 0 | 0 |
| 한 대라도 멈춰 있던 시간 | 59 % | 63 % | 64 % | 62 % | 50 % | 52 % |
| 둘 다 멈춰 있던 시간 | 6 % | 6 % | 9 % | 6 % | 5 % | 3 % |
| 임무 전체에서 둘이 같은 곳을 본 시간 | 7 % | 7 % | 10 % | 16 % | 13 % | 11 % |
| 등 뒤에 확인 안 한 곳이 남아 있던 시간 | 31.2초 | 32.2초 | 40.8초 | 35.0초 | 29.8초 | 39.8초 |
| 문을 지난 시간 차이 | 6.0초 | 6.0초 | 5.5초 | 5.5초 | 6.5초 | 5.0초 |

- **2026-12-30 노트북 나눠 켜기:** 위 표는 12-29 코드의 결과입니다. 아래 18~20 을 고친 뒤(21~23 은 고치기 전) launch 를 둘로 나누고 디스커버리 서버를 넣어 2번 돌렸습니다. 145초, 136초, 5개 모두 확정, 부딪힘 0, 최소 간격 20.5, 21.1 cm, 문 통과 시간차 5.5, 7.0초. 한 노트북에서 두 대를 켜고 벽을 4 cm 어긋나게 한 시험은 163초, 5개 모두 확정, 부딪힘 0, 최소 간격 21.1 cm 입니다. 이 세 번의 로그는 이전 zip(`가제보포함`)에, 위 표 6번의 로그는 이전 zip(`실제로봇준비_함께수색`)에 있습니다.
- **2026-12-30 지금 코드(아래 21~23 까지 고친 뒤):** 네 번 모두 5개 확정, 부딪힘 0 입니다. `docs/amr/test_logs/이전배치_폭탄_테러범옆/` 의 로그가 이 네 번입니다.

| | 가제보 1 | 가제보 2 | 노트북 나눠 켜기 1 | 노트북 나눠 켜기 2 |
|---|---|---|---|---|
| 선포부터 끝까지 | 200초 | 190초 | 176초 | 182초 |
| 두 로봇 몸 사이 가장 가까울 때 | 20.9 cm | 21.1 cm | 19.3 cm | 20.5 cm |
| 문을 지난 시간 차이 | 4.5초 | 5.0초 | 4.5초 | 4.5초 |
| 서 있을 때 고개만 돌리면 미확인 바닥이 보이는데 화면에는 없던 시간 | 10 % | 17 % | 28 % | 20 % |

  고치기 전에는 마지막 줄이 가제보 61, 57 %, 노트북 나눠 켜기 60 % 였습니다. 노트북 나눠 켜기의 전체 시간은 이전(136~145초)보다 늘었습니다. 회전 속도를 실측 지연에 맞춰 낮춘 것(21)이 함께 들어갔기 때문으로 보이지만 따로 재지는 않았습니다.
- 이전 판(확정맵)은 간격이 2 cm 까지 줄었고, 한 대라도 멈춘 시간은 44 %, 48 %, 문 통과 시간차는 5.0초, 4.0초였습니다. **간격을 지키는 대신 기다리는 시간과 문 통과 시간차가 늘었습니다.**
- 이 표에 넣지 않은 중간 시험: 고치는 도중의 코드로 돌린 시험에서 순찰 중 12 cm 까지 붙은 적과 기둥, 칸막이 끝에서 14~25초 멈춘 적이 있어 고쳤습니다(아래 13, 14). 시험 두 번은 처음 켤 때 Nav2 가 켜지다 멈춰 시작하지 못했고(한 번은 다시 켜서 표에 넣음), 아래 17 로 고쳤습니다.
- 로그: `docs/amr/test_logs/`. 분기만 모은 것이 `분기로그_*.txt`, 원본이 `전체로그_*.txt` 입니다. 실물 로그는 `실물_*.txt` 입니다. 임시 공항 맵에서는 이 판을 돌리지 않았습니다.

### 문제 해결 전과 후

1. **짝 로봇 때문에 SLAM 위치가 밀림 (slam 방식에서 찾음).** 두 대가 복도를 같은 방향으로 달리면 짝이 "늘 같은 거리의 벽"처럼 보여 0.79 m, 0.69 m 밀렸습니다. 짝이 안 보이면 0.06 m, 0.04 m 였습니다(`test_logs/SLAM오차_*.txt`). `scan_filter` 가 짝을 지운 라이다를 AMCL 과 SLAM 에 줍니다.
2. **새 물체를 다른 방향에서 볼 자리를 못 찾음.** 찾은 물체가 지도에 벽으로 들어가자, 물체 자신이 시야를 막는 것으로 계산했습니다. 대상 둘레 0.35 m 는 시야를 막지 않는 것으로 고쳤습니다(`test_지도에_찍힌_대상도_볼_자리를_찾는다`).
3. **두 대를 함께 켜면 Nav2 가 안 켜짐.** 위치(TF)가 나오기 전에 Nav2 가 켜지며 시간 초과가 났습니다. 로봇마다 12초 간격으로 차례로 켜고 기다리는 시간을 늘렸으며, Nav2 가 켜진 것을 확인한 뒤에만 임무를 받습니다.
4. **합류할 때 문 앞과 작은 방 안이 좁음.** 먼저 들어간 로봇이 문에서 1.4 m 넘게(자리가 없으면 0.9 m) 떨어져 관찰하고, 문 앞이 빈 뒤에 짝이 들어옵니다.
5. **순찰 때 본 방을 사건 뒤에 다시 안 봄 (시연장 맵에서 찾음).** 1호가 순찰하며 큰 방을 모두 봐 두어, 진입하자마자 "더 볼 곳 없음"으로 끝났습니다. 사건이 나면 본 기록을 지우고 처음부터 봅니다(`forget_seen`).
6. **얇은 판 너머에서 물체를 보려 함.** 물체 둘레 0.35 m 의 벽을 무시한 것이 옆의 진짜 벽까지 무시했습니다. 기존 맵에 없던 칸만 무시하도록 고쳤습니다.
7. **작은 방에서 같은 자리를 12초 맴돎.** 몇 도 어긋나게 서서 작은 틈이 끝내 안 보인 것이 원인입니다. 이미 본 자세는 다시 고르지 않습니다.
8. **좁은 통로에서 짝 옆을 비집고 지나감(가장 가까울 때 4 cm).** 짝의 지금 자리와 가려는 자리를 모두 피하고, 짝 옆 15 cm 를 못 지키는 길은 고르지 않습니다. 고친 뒤 작은 방 안에서는 가장 가까울 때 14 cm 였습니다.
9. **한 대가 자주 멈추고 둘이 같은 곳을 봄.** 한 대 이동, 한 대 정지 엄호를 번갈아 한 것이 원인입니다. 두 대가 동시에 움직이되, 짝이 보게 될 곳은 빼고 반대쪽을 보는 자리에 점수를 더합니다(`next_view` 의 partner_view).
10. **좁은 곳에서 로봇이 2분쯤 멈춤.** 이미 지나간 짝의 자리가 장애물로 남고, 맵의 벽과 라이다의 벽이 이중으로 잡혔습니다. 가상 장애물을 라이다 높이에 넣어 지워지게 하고, 가까운 거리 costmap 에서는 맵의 벽을 뺐습니다.
11. **테러범 옆의 폭탄을 놓침.** 둘이 40 cm 로 붙어 있어 폭탄 자리의 새 물체에 "테러범" 이름이 붙었습니다. 탐지 하나는 물체 하나에만 붙이고, 남은 물체는 가서 확인합니다(`test_B15_테러범_옆의_폭탄을_테러범으로_넘기지_않는다`).

12. **이미 찾은 테러범을 "종류 모름"으로 한 번 더 보고함.** 붙어 있던 덩어리가 사람보다 커서 다시 보러 갔는데, 옆에 다른 것이 없다는 걸 확인하고도 이름을 붙이기 전에 임무가 끝났습니다. 포기하기 전에 가까운 탐지의 이름을 먼저 붙입니다(`test_B15_사람보다_큰_덩어리는_한_번_더_본다`).

13. **큰 방 기둥 옆에서 짝과 2 cm 까지 가까워짐.** 짝의 자리와 목표만 피하고, 짝이 지나갈 **길**은 보지 않은 것이 원인입니다. 서로의 Nav2 경로(`/robotN/plan`)를 보고, 길이 겹치거나 15 cm 안으로 붙을 것 같으면 한 대가 멈춰 기다립니다(`keep_apart.must_wait`). 멈춰 서 있던 로봇이 짝의 길을 막고 있으면 옆으로 비켜 줍니다(`make_way`, `step_aside`).
14. **칸막이 끝에서 25초 멈춤.** Nav2 가 모퉁이를 안쪽으로 잘라 돌아 벽에 닿는다고 판단해 섰습니다. 앞을 보는 거리(`lookahead_dist`)를 0.35 에서 0.27 m 로, 제자리에서 먼저 도는 기준(`rotate_to_heading_min_angle`)을 0.45 에서 0.25 rad 로 줄이고, 벽에 바짝 붙은 자리의 점수를 깎았습니다.
15. **카메라 탐지와 새 물체가 짝지어지지 않아 5개를 10개로 셈 (SLAM 맵으로 바꿀 때).** 가상 카메라가 맵 좌표가 아닌 도면 좌표를 보낸 것이 원인입니다. `Detection` 은 frame_id = map, 곧 맵 좌표로 보내야 합니다. 실제 탐지 노드도 같습니다.

16. **벽이 맵과 어긋나면 짝과 11.6 cm 까지 가까워짐.** 두 로봇이 각자 AMCL 로 짐작한 위치로 간격을 계산한 것이 원인입니다. 내 라이다에 찍힌 짝(기둥 네 개와 라이다 상자)을 찾아 짝의 실제 위치를 재고, 짝의 길과 목표도 같은 만큼 옮깁니다(`partner_range.locate`). 고친 뒤 같은 조건에서 21.1, 17.5, 21.1 cm 였습니다.
17. **Nav2 가 켜지다 멈춤 (실물 robot8, 가상 시험에서도 두 번).** lifecycle_manager 가 "켜라"는 요청의 답을 한 번 놓치면 끝없이 기다립니다. `nav_starter` 가 실제 상태를 보며 이어서 켭니다. 가상 시험에서 planner_server 를 16초 멈춰 일부러 답을 놓치게 했을 때도 끝까지 켜졌습니다.
18. **작은 방 문 앞에서 짝에게 막혀 못 들어감 (노트북 나눠 켜기 시험에서 찾음).** Nav2 가 짝을 비켜 가는 여유가 정지 규칙(15 cm)보다 2~3 cm 좁아, 길은 나오는데 규칙이 계속 세웠습니다. Nav2 에 넣는 짝의 크기를 0.33 에서 0.38 m 로 키우고, 문밖 오른쪽 자리를 13 cm 물리고, 문밖을 지키던 로봇도 길을 비켜 주게 했습니다.
19. **2호 Nav2 가 켜졌는데 길을 끝까지 못 찾음 (디스커버리 서버를 쓴 시험 4번 중 1번).** 맵은 한 번만 오는 신호인데 2호의 길 찾기 지도가 그것을 놓쳤습니다. `nav_starter` 가 맵이 들어갔는지 확인하고, 아니면 planner_server 만 다시 켜서 받습니다. 일부러 못 받게 만들어도 회복했습니다.
20. **새 동작 신호를 놓치면 그 로봇만 옛 동작을 계속함 (예방).** 로봇이 1초 안에 받았다고 답하지 않으면 `mission_manager` 가 다시 보냅니다.
21. **제자리에서 돌 때 좌우로 흔들림 (실측 지연을 넣은 가제보에서 찾음).** 명령이 0.14초 늦게 먹는데 1.0 rad/s 로 돌아 목표를 지나쳤습니다. (이 값은 25 에서 다시 바꿈) `rotate_to_heading_angular_vel` 을 0.7, `max_angular_accel` 을 1.0 으로 낮춰 끝에서 미리 줄이게 했습니다. 18~20 까지의 시험은 이 값을 바꾸기 전의 것입니다.
22. **서 있을 때 이미 확인한 곳을 보고 있음 (팀 지적).** 짝을 기다리거나, 길을 양보하거나, 문밖을 지키는 동안 마지막에 보던 방향이나 짝의 등 뒤, 문 뒤쪽을 봤습니다. 이제 서 있는 동안 0.8초마다 방향을 다시 고릅니다(`RoomSearch.idle_yaw`): 1) 지금 자리에서 바로 확인할 수 있는 바닥이 가장 넓은 쪽, 2) 멀리라도 보이는 쪽, 3) 안 보이면 그곳으로 이어지는 통로 쪽. 지금 클리어하는 방이 먼저이고, 짝이 보고 있는 곳은 뺍니다. 모두 확인한 뒤에만 짝의 등 뒤나 문 뒤쪽을 봅니다. 예외는 둘입니다. 찾은 테러범이나 인질을 지켜볼 때는 그 사람을 화면에 둔 채로 고르고, 폭탄인지 가방인지 다시 보는 로봇은 그 물건만 봅니다.
23. **큰 방에 뒤 로봇이 10초 넘게 늦게 들어감 (가제보에서 찾음).** Nav2 의 길 찾기가 앞서 들어가는 짝을 서 있는 장애물로 보고 돌아가는 길을 냈습니다. 교차 진입(`TacticalTask.CROSS`)만은 곧은 길을 `controller_server` 에 바로 줍니다(`do_cross`). 짝과의 15 cm 는 전과 같이 `keep_apart` 가 지키고, 곧은 길이 막혔거나 한 번 실패하면 Nav2 길 찾기로 돌아갑니다.
24. **launch 할 때 디스커버리 서버 노트북의 핑이 2000 ms 를 넘고 끊김 (실물, 2026-12-30).** 서버와 노트북 두 대를 가상으로 나눠 재 보니, 켠 뒤 90초 동안 서버가 120 MB 를 보내고 순간 352 Mbit/s 까지 튀었습니다. 원인은 둘입니다. (1) `ROS_SUPER_CLIENT=True` 면 프로그램마다 전체 목록을 받습니다. launch 가 노드에는 `False` 를 줍니다. (2) 프로그램이 노트북마다 17~19개였습니다. 위치 추정과 Nav2 를 한 프로그램(`nav2_container`)에 넣고, 쓰지 않는 smoother, route, waypoint, docking 서버와 lifecycle_manager 를 뺐습니다. `nav_starter` 는 다 켜면 스스로 끝납니다. 고친 뒤 노트북마다 3~5개, 서버가 보낸 양 4.8 MB, 순간 최고 23 Mbit/s 입니다(설정 (1) 만 바꾸면 30 MB, 149 Mbit/s). 이 조건으로 전체 임무도 끝까지 됐습니다(148초, 5개 확정, 부딪힘 0, 최소 간격 20.8 cm). 가상 로봇은 진짜 터틀봇보다 프로그램 수가 적고, RViz 와 실제 와이파이는 넣지 않은 값입니다. 대신 Nav2 노드 하나가 죽으면 그 로봇의 Nav2 전체가 함께 꺼집니다. slam 방식(`localization:=slam`)은 예전처럼 따로 켭니다.

25. **서 있는 시간이 김 (실물 주행에서 지적).** 가상 시험에서 재 보니 두 대를 합쳐 300초 남짓 서 있었습니다. 멈추는 횟수가 아니라 서 있는 시간을 줄였습니다.
    - 짝이 앞을 지나갈 때 멈춰 서지 않고 미리 천천히 간다(`keep_apart.ease_off`). 멈췄으면 길이 비는 즉시 다시 간다.
    - 다음 동작을 받으면 이전 이동을 취소하고 기다리지 않고 바로 이어서 보낸다.
    - 1초마다 길을 새로 찾던 것을 길이 막혔을 때만 찾게 했다. 길이 좌우로 바뀌며 제자리에서 돌던 것이 줄었다.
    - 제자리 회전을 0.7 에서 1.0 rad/s 로 되돌리고, 흔들림은 가속(`max_angular_accel` 1.5)과 도착 전 감속으로 줄였다. 목표를 5~18도 지나쳤다 돌아오는 때가 아직 있다.
    - 두 대의 자리를 정할 때 길이 서로 엇갈리는 짝은 피한다(`entry.assign_sides`). 짝에게 더 가까운 자리는 점수를 깎는다(`PARTNER_SIDE`).
    - 지나간 짝의 자리와 라이다가 잘못 찍은 점 하나가 길 찾기 지도에 남지 않게 했다(`virtual_layer`, `denoise_layer`). 충돌을 보는 가까운 지도에서는 점을 지우지 않는다.
26. **각 쪼개기.** 가는 길 80 cm 안에 아직 못 본 사각이 열리면, 그쪽을 먼저 보고 나아갑니다(`RoomSearch.slice_view`). 두 대는 함께 움직이며 서로 다른 쪽을 맡습니다(한 대 서고 한 대 가는 교대 전진이 아님).
27. **선포 한 번으로 끝까지 이어짐.** 복도 확인이 전술 1단계(CORRIDOR)입니다. 두 대가 복도를 다 보면 바로 큰 방 문 앞으로 갑니다. `config/demo_site.yaml` 의 `corridor` 가 그 범위입니다.
28. **짝에게 막힌 로봇을 "볼 곳 없음"으로 넘겨 폭탄을 놓침 (가제보에서 한 번).** 합류할 때 앞 로봇이 좁은 길을 막아 짝이 갈 자리가 없었는데, 그 답을 다음 단계까지 써서 방을 90 % 만 보고 끝냈습니다. 합류 중에는 2초마다 다시 찾고, 단계가 바뀌면 옛 답을 쓰지 않습니다. 확인 안 된 바닥이 0.15 m2 넘게 남으면 짝의 몫까지 넣어 한 번 더 찾습니다.
29. **엄호가 비는 시간.** 문밖 로봇은 문을 화면에 둔 채로 문 안쪽 미확인 바닥을 봅니다. 지금 방에 틈만 남았으면 많이 남은 다음 방 쪽을 봅니다. 크게 돌아 떠나야 할 때는 짝이 미확인 쪽을 볼 때까지 최대 1.5초 지킵니다(`hand_over`, 엄호 넘기기).

## 6. 로봇 수치

| 항목 | TurtleBot 4 | 이 코드 |
|---|---|---|
| 크기 | 342 x 339 x 351 mm | Nav2 몸통 지름 0.378 m (turtlebot4_navigation 기본값) |
| 최고 속도 | 0.31 m/s (안전 모드) | 0.26 m/s |
| 회전 | 1.90 rad/s | 가상 로봇의 한계도 1.90 rad/s |
| 라이다 | RPLIDAR A1M8, 12 m (R4 이하 구형은 6 m) | 최대 12 m, 맵 비교에는 4 m 안쪽만 사용 |
| 카메라 | OAK-D Pro | 시야각은 camera_info 에서 읽음, 3 m 까지 본 것을 확인으로 침 |

## 7. 아직 안 되는 것

- 이 판은 실제 로봇에서 돌려 보지 않았습니다. 실물에서 완주한 것은 이전 판(통신량줄임, 2026-12-30)입니다. 1.0 rad/s 회전이 실물에서 흔들리는지 먼저 확인해야 합니다. 흔들리면 `nav_params.py` 의 `rotate_to_heading_angular_vel` 을 0.7 로 줄입니다.
- 폭탄과 가방은 두 방향(40도 넘게 차이)에서 봐야 확정합니다. 가림막이나 물건 자리가 바뀌면 한쪽에서만 보일 수 있고, 그때는 "의심, 미확정"으로 보고합니다. 확정도 카메라가 붙인 이름일 뿐이므로 최종 판단은 관제 요원이 합니다.
- **로봇 사이 간격은 가상 시험에서만 확인했습니다.** 6번 모두 17.1 cm 이상이었지만, 실물은 미끄러짐과 통신 지연 때문에 더 가까워질 수 있습니다. 로봇에 물건을 얹어 라이다 높이의 모양이 달라지면 `core/partner_range.py` 의 SHAPE 도 고쳐야 합니다. 정지 명령을 준비하고 지켜보며 돌리세요.
- SLAM 맵에서 안쪽이 안 찍힌 곳(기둥 속, 칸막이 뒤)은 막힌 곳으로 봅니다. 실제로 놓인 가림막이 맵과 같은지는 시연 직전에 RViz 에서 라이다와 겹쳐 확인해야 합니다.
- 탐지는 더미 데이터입니다. 실제 탐지 파트(amr_detector)가 `Detection` 메시지로 이름표를 보내야 합니다. 이름표: terrorist, hostage, bomb, bag, box, transparent_box.
- 지금 배치에는 투명 박스가 없지만, 다시 넣는다면 라이다에 안 보여 카메라로만 찾습니다. 카메라가 1.6 m 안에서만 알아본다고 가정하면 놓칠 수 있습니다(이전 임시 공항 맵 시험에서 한 번 놓침). 시연에서는 띠 테이프를 둘러 주세요.
- 벽에 14 cm 보다 가깝게 붙은 물체는 라이다로는 벽과 구분하지 못합니다. 카메라 탐지로만 찾습니다.
- 기존 맵에 있던 것이 없어진 경우는 알리지 않습니다.
- 도킹, 배터리 교대, 강화학습은 들어 있지 않습니다. 다음 자리는 규칙(점수 계산)으로 고릅니다.
