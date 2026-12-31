# Vanguard PSIM 관제 UI 시스템 아키텍처

**현재 배포 단위는 브라우저에서 여는 HTML 한 개와 예시 사진 두 장이다.** 장비 상태, 최근 사건, 선택한 사건은 브라우저 메모리에 있다. 실장비 연동 설계에서는 관제 PC가 장비 데이터를 수신하고 현장 상태와 이벤트 이력을 관리한다. 브라우저에는 화면 표시에 필요한 데이터와 채널 영상을 전달한다.

![전체 연결도](Vanguard_PSIM.png)

[편집용 draw.io](Vanguard_PSIM.drawio) · [최신 HTML](../vanguard_psim.html) · [현재 화면](../관제화면_미리보기.png)

## 화면이 사용하는 세 종류의 상태

| 상태 | 현재 HTML의 소유자 | 대표 화면 동작 |
|---|---|---|
| 장비의 현재값 | 장비 키별 `deviceState`, 각 채널 타일과 AMR 카드 | 상단에는 연결된 CCTV·AMR 수와 이상 장비 수를 표시한다. 이상 장비 수는 연결이 끊겼거나 경보가 있는 장비를 한 대씩 센 값이다. |
| 사건의 발생 기록 | `recordEvent` → `recent` | 발생 시각 내림차순으로 5건을 보관한 뒤 전체·경고 필터를 적용한다. 새로고침하면 모의 데이터로 다시 시작한다. |
| 운영자가 선택한 사건 | `inspectEvent` → `selectedEvent` | 지도에서 원인 장비를 강조한다. 우측에는 선택한 사건의 원인·시각과 그 장비의 **현재** 영상 타일을 함께 표시한다. 장비 표식이나 장비 트리를 선택하면 별도의 팝업이 열린다. |

통합관제 모드는 지도와 CCTV 2채널을, 영상 전용 모드는 CCTV·AMR 4채널을 표시한다. 지도 전용 모드도 있다. 두 AMR의 상태 카드는 우측에 표시한다. SOP 인지, ACS 조작, AMR 작업 전환 시뮬레이터는 로컬 UI 동작이다. 예를 들어 ACK는 현재 코드에서 고정된 `cctv2`를 출처로 기록한다. 운영자 식별과 실제 장비 명령 인터페이스는 별도 설계가 필요하다.

## 인터페이스 표

**근거 표기**에서 H는 [최신 HTML](../vanguard_psim.html), M은 [인수인계 ZIP](../../인수인계/Vanguard_UI_인수인계.zip) 안의 `명세와_이전구성도/관제 인터페이스 명세 초안 v0.2.md`, P는 이번 설계 제안이다. 명세의 노드·토픽은 연동 후보이며 실제 장비에서 조회한 이름은 아니다. `{cam}`은 cctv1·cctv2, `{robot}`은 robot2·robot8이다.

### 관제 PC · ROS 2 및 저장

| 발행자 → 구독자 또는 호출 방향 | 토픽·경로 | 메시지 타입 | 장비 ID | 발생·수신 시각 | 화면 반영 | 상태·근거 |
|---|---|---|---|---|---|---|
| CCTV 카메라 → 물품 감지 노드, web_bridge | /{cam}/image | sensor_msgs/msg/Image | {cam} | 촬영 stamp와 관제 최종 정상 수신 시각 구분 제안 | CCTV 타일·상세 | 명세 M |
| AMR 카메라 → web_bridge | /{robot}/image | sensor_msgs/msg/Image | {robot} | 위와 동일 | 4분할·AMR 팝업·상세 | 명세 M |
| camera_monitor → web_bridge | /{cam}/link | swat_msgs/msg/CameraLink | {cam} | 연결 전이 시각·최종 프레임 수신 시각의 필드 매핑 미정 | 노이즈·장비 수신 현황 | 명세 M |
| map_server → web_bridge | /map | nav_msgs/msg/OccupancyGrid | 공용 | 지도 stamp 사용 방식 미정 | 현장 지도 | 명세 M. 현재 H는 내장 SVG |
| pose_bridge → web_bridge | /{robot}/pose | geometry_msgs/msg/PoseStamped | {robot} | 자세 stamp, 수신 시각 별도 | 지도 표식 | 명세 M. 현재 H는 예시 위치 |
| AMR 배터리 노드 → web_bridge | /{robot}/battery | sensor_msgs/msg/BatteryState | {robot} | 센서 stamp·수신 시각 매핑 미정 | 상태 카드·팝업 | 명세 M |
| task_state_bridge → web_bridge | /{robot}/task_state | 커스텀 타입 미정 | {robot} | 작업 변경 시각 → updatedAt 제안 | 작업·마지막 상태 갱신 | 제안 P. H에는 브라우저 입력만 있음 |
| 감지 노드·camera_monitor → site_manager, event_store | /events | swat_msgs/msg/Event | source → 장비 ID 매핑 | occurred_at, 저장 시 received_at | 사건 기록·현장 판정 입력 | 명세 M. web_bridge의 직접 구독은 P |
| site_manager → event_store | /events | swat_msgs/msg/Event | source 및 cause_event_id | 전환 발생 시각·저장 수신 시각 | 상태 변경 근거·이력 | 명세 M. 웹 전달은 P |
| site_manager → web_bridge | /site/state | swat_msgs/msg/SiteState | 현장 전체 | 상태 전환과 원인 사건 시각 연결 제안 | 상단 현장 상태·SOP | 명세 M. H는 로컬 판정 |
| web_bridge → site_manager → 호출자 | /site/clear 서비스 | std_srvs/srv/Trigger | 현장 전체 | 해제 사건을 /events에 기록 | 응답 후 /site/state로 표시 갱신 | 명세 M. H의 모의 리셋과 다름 |
| event_store → DB | events 테이블 | event_id, source, kind 등 | source | occurred_at, received_at | 재접속 시 조회할 이력 | 저장 명세 M. SQLite는 기존 팀 설계 |
| 웹 조회 계층 → DB → 브라우저 | 최근 5건 조회 API | URL·전송 형식 미정 | 장비별 source | 발생 시각순, 같은 시각의 정렬 키 합의 필요 | 초기 이벤트 목록 | 제안 P |

### 브라우저 경계

ROS 메시지를 브라우저에 전달할 웹 프로토콜, 영상 포맷, 재접속 절차는 미정이다. 현 HTML의 `swat:*`는 페이지 내부 `CustomEvent`다. `swat:video`는 영상 픽셀 대신 **채널 메타데이터**를 전달하며 시범 영상 소스는 사진이다.

| 발행자 → 구독자 | 이벤트·API | 타입·주요 필드 | 장비 ID | 시각 | 화면 반영 | 상태·근거 |
|---|---|---|---|---|---|---|
| 페이지 내 입력 → renderVideo | swat:video | CustomEvent.detail, connected | channel | receivedAt은 정상 프레임 시각, occurredAt은 연결 사건 시각 | 영상 타일·노이즈·KPI·선택 상세·열린 팝업 | 구현 H:814 |
| 시뮬레이터 → AMR 리스너 | swat:amr | detail.task, battery, connected, cameraHeadingDeg | robot | updatedAt은 작업 상태 시각 | 작업 카드·배터리·표식·예시 시야각·조건부 경보 | 구현 H:850 |
| 시뮬레이터 → CCTV 리스너 | swat:cctv | detail.kind | camera | occurredAt | 사건 로그·현장 경보·장비 강조 | 구현 H:964 |
| 이벤트 행 → inspectEvent | 로컬 함수 호출 | entry.source, message, warning | source | entry.timestamp 고정 | 우측 원인·발생 시각, 지도 강조, 현재 영상 | 구현 H:671 |
| web_bridge → 브라우저 어댑터 | 상태 스냅샷·변경 알림·영상 | 전송·타입 미정 | 공통 장비 키 | 장비 발생·서버 수신·마지막 정상 프레임을 구분 | /site/state, /map, /pose, 영속 이벤트용 새 수신 처리 필요 | 제안 P |

## 운영 화면에서 따라가는 두 사례

**1. CCTV 02의 영상이 끊겼다가 복구된다.** 아래 시각은 동작을 설명하는 예시다.

- 14:32:08에 마지막 정상 수신을 기록한다. 14:32:09에 `channel=cctv2, connected=false, occurredAt=14:32:09`를 받으면 CCTV 02 타일에 노이즈가 나타난다. 지도 표식과 연결 수가 바뀌고 목록에는 14:32:09의 ‘영상 수신 중단’이 들어간다. 타일의 마지막 정상 수신 표시는 14:32:08에 머문다.
- 그 사건을 선택한 뒤 14:32:20에 정상 수신이 재개되면 해당 타일과 우측 영상이 복구되고 ‘영상 수신 재개’가 기록된다. 우측 상세의 **사건 시각은 14:32:09**, **영상 수신 시각은 14:32:20**이다. 단순 영상 단절만으로 HTML이 현장 전체를 테러 상태로 바꾸지는 않는다. 별도 `camera_destroyed` 입력은 현장 경보를 발생시킨다.

**2. 운영자가 과거 AMR 02 사건을 선택한다.** 초기 모의 데이터에서 ‘작업 상태 · 순찰 중’ 사건의 출처는 `robot2`, 발생 시각은 14:32:07이다. 초기 AMR 02 영상 타일의 수신 시각은 14:32:02이다. 행을 누르면 `inspectEvent`가 기존 팝업을 닫고 해당 표식을 강조한다. 우측에는 AMR 02·예시 구역 ‘방 1’·사건 내용·14:32:07과, 현재 타일이 보유한 14:32:02 영상 상태가 함께 표시된다. 이후 새 프레임이 들어오면 영상 시각만 바뀐다. 장비 표식을 직접 눌러야 작업 상태와 배터리가 담긴 팝업이 열린다. 과거 시점의 영상 재생이나 위치 복원은 구현 범위 밖이다.

## 팀에서 결정할 항목

- **현장 상태와 해제 권한.** v0.2는 SAFE·DANGER·TERROR 세 단계이고, 해제 후 CCTV 연결 상태로 재판정한다. 현재 HTML은 안전·테러 두 단계이며 특정 CCTV 사건과 AMR 발견 상태에서 경보를 표시한다. 모의 리셋은 모든 채널을 정상으로 설정한다. 실연동 시에는 판정 주체, 단절과 물리적 파괴의 구분, ACK와 상황 해제의 권한·효과를 합의해야 한다.
- **시각과 중복.** v0.2는 event_id·occurred_at·received_at을 구분한다. HTML은 event_id 없이 발생 시각을 저장하고 누락 시 로컬 현재 시각을 사용한다. 이벤트의 중앙 발행과 웹의 로컬 재기록을 함께 쓰면 같은 사건이 두 행이 될 수 있다. 연동 시 사건 ID, 재전송 처리, 클록 기준과 누락 시각 정책을 정한다. 최근 5건은 표시 한도이며 DB 보존 기간은 미정이다.
- **지도와 시야.** 114 × 78셀, 0.05m/셀 PGM을 180° 회전한 뒤 벽을 직각 정렬한 도면과 실측 셀 레이어가 HTML에 내장돼 있다. 장비 좌표와 AMR 60° 시야각은 예시다. 실위치 연동 전 지도 기준점과 화면 방향을 맞추고, 로봇 자세와 카메라 설치 방향을 따로 확인해야 한다.
- **연결 상태의 의미.** 현재 AMR 영상 입력과 AMR 작업 입력이 같은 connected 값을 갱신한다. 실연동 전 영상 스트림, 작업 데이터, 장비 자체 연결 중 어느 값을 상단 KPI에 쓸지 정한다.
- **전송 규약.** v0.2는 /map, /site/state, /{cam}/link에 transient_local을 제안한다. 실제 장비의 토픽·메시지 정의, QoS 호환성, 브라우저 영상 전송 방식과 API는 미확정이다.
