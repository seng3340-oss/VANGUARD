# VANGUARD 관제 기록 MongoDB 설계안

한 번의 관제를 `data` 한 건으로 저장한다. 관제 화면에서 세션과 시각을 선택하면 그때의 **카메라별 영상과 로봇별 위치**를 함께 재생할 수 있다. 실시간 화면은 ROS 2 토픽을 받는 즉시 갱신하고, 이력 저장은 영상과 좌표를 각각 모아 처리한다.

[관제 수신](app/services/monitor.py)과 [MongoDB 이력 저장](app/services/archive.py)은 다음 8개 컬렉션을 사용한다. 영상과 좌표는 각 버퍼에서 10건 도달 또는 첫 수신 후 500ms 경과 중 먼저 충족한 조건으로 묶는다. 배터리, 오도메트리와 추적 상태별 건수는 실시간 화면에서만 사용한다.

[상황 이력 저장](app/services/situations.py)은 탐지 ID별로 문서를 만들고 발생과 종료를 같은 문서에서 갱신한다. 확정 위치와 재시도 규칙은 [상황 이력 설계](SITUATION_DESIGN.md)에 정리했다.

## 1. 컬렉션 관계

```mermaid
erDiagram
    data ||--o{ cctv_recordings : dataId
    cameras ||--o{ cctv_recordings : cameraId
    cctv_recordings ||--o{ cctv_frames : recordingId
    data ||--o{ situations : dataId
    cameras o|--o{ situations : cameraId
    cctv_recordings o|--o{ situations : recordingId
    data ||--o{ robot_tasks : dataId
    robots ||--o{ robot_tasks : robotId
    robot_tasks ||--o{ robot_positions : taskId
```

| 컬렉션 | 문서 한 건의 단위 | 참조하는 필드 |
|---|---|---|
| `data` | 관제 시작부터 종료까지 한 세션 | — |
| `cameras` | 고정 카메라 한 대 | — |
| `cctv_recordings` | 카메라 한 대의 연속 녹화 구간 | `dataId → data._id`, `cameraId → cameras._id` |
| `cctv_frames` | 압축 영상 프레임 한 장 | `recordingId → cctv_recordings._id` |
| `robots` | 로봇 한 대 | — |
| `robot_tasks` | 로봇 한 대가 한 세션에서 수행한 작업 구간 | `dataId → data._id`, `robotId → robots._id` |
| `robot_positions` | 특정 시점의 유효한 위치와 방향 한 건 | `taskId → robot_tasks._id` |
| `situations` | 같은 세션·발행 카메라·ROS 상황 번호의 탐지부터 종료까지 한 건 | `dataId`, `cameraId`, `recordingId` |

관제 시작 시 서버가 `data._id`를 한 번 발급한다. 수집기는 활성 세션과 장비별 녹화·작업 ID를 메모리에 유지한다. 토픽을 받을 때 해당 ID를 문서에 넣으므로 매 프레임이나 좌표마다 DB에서 부모를 조회할 필요가 없다. 부모 문서를 먼저 저장하고, 한 번 배정한 참조 ID는 저장 재시도 중에도 유지한다.

## 2. 문서 형식

모든 문서의 `_id`와 참조 ID는 문자열이다. 장비는 `cctv1`, `cctv2`, `robot2`, `robot8`처럼 고정 ID를 쓴다. 세션·녹화·작업·프레임·좌표는 수집기가 UUID 문자열을 발급한다. 아래 예시는 관계를 따라가기 쉽도록 짧은 ID를 쓴다.

| 컬렉션 | `_id` 외 필드와 BSON 타입 |
|---|---|
| `data` | `startedAt: date`, `endedAt: date 또는 null` |
| `cameras` | `name: string`, `location: string`, `topic: string` |
| `cctv_recordings` | `dataId: string`, `cameraId: string`, `startedAt: date`, `endedAt: date 또는 null` |
| `cctv_frames` | `recordingId: string`, `capturedAt: date 또는 null`, `receivedAt: date`, `sequence: long`, `format: string`, `image: binData` |
| `robots` | `name: string`, `model: string` |
| `robot_tasks` | `dataId: string`, `robotId: string`, `rosTaskId: long 또는 null`, `taskName: string`, `startedAt: date`, `endedAt: date 또는 null` |
| `robot_positions` | `taskId: string`, `measuredAt: date 또는 null`, `receivedAt: date`, `frameId: string`, `x: double`, `y: double`, `yaw: double` |

### 시간과 구간

- 서버는 ROS 메시지를 받을 때 UTC 시각을 `receivedAt`에 기록한다. 버퍼에서 대기한 시간과 DB 쓰기 시간은 수신 시각에 포함하지 않는다.
- 세션, 녹화, 작업은 서버 시간 기준으로 `startedAt ≤ 시각 < endedAt`을 적용한다. 진행 중에는 `endedAt`이 `null`이다. 같은 장비의 구간을 전환할 때 이전 구간의 끝과 다음 구간의 시작에 같은 시각을 사용한다.
- `capturedAt`과 `measuredAt`은 유효한 ROS 헤더 시각을 UTC로 변환해 보관한다. 0이거나 UTC에 대응시킬 수 없는 시뮬레이션 시각은 `null`로 둔다. 기본 재생 기준은 모든 장비의 `receivedAt`이다. 장비 시계가 동기화되고 원본 시각이 유효하면 촬영·측정 시각으로 함께 재생할 수 있다.
- 녹화가 끊기면 해당 구간을 닫고 재연결 시 새 녹화 ID를 발급한다. 작업이 바뀌거나 세션 경계를 넘으면 새 작업 ID를 발급한다. 대기 중에도 경로를 남길 때는 `taskName="대기"`, `rosTaskId=null`인 구간을 사용한다. 같은 ROS 작업 번호가 반복 수신되는 동안에는 현재 구간을 재사용한다.

### 토픽에서 저장할 값

| 입력 | 저장 규칙 |
|---|---|
| `/cam{N}/rgb/compressed` | JPEG·PNG 원본 바이트를 `image`에 BSON Binary로 저장한다. `format`은 판별한 `jpeg` 또는 `png`다. `sequence`는 녹화별로 0부터 증가시키며 큐에 넣기 전에 부여한다. |
| `/robot2/tactical_status`, `/robot8/tactical_status` | `task_id`를 `rosTaskId`로 보관한다. `position_valid=true`인 경우에만 좌표를 쓴다. 통합 지도는 `site`의 `x, y, yaw`, 개별 지도는 `map_x, map_y, map_yaw`를 사용한다. |

`frameId`는 좌표계 이름이다. `x, y`는 미터, `yaw`는 라디안이다. 작업 설명은 작업 시작 시의 상태 설명을 사용한다. 위치가 무효여도 작업 전환은 처리한다. 서로 다른 좌표계의 점은 하나의 이동 경로로 잇지 않는다.

## 3. 카메라 두 대와 로봇 두 대가 동시에 동작하는 예

2027년 1월 2일 한국 시간으로 10시부터 10시 10분까지 관제한 예다. 표의 시각은 모두 같은 날짜이며 DB에는 BSON Date로 저장한다. 프레임과 좌표는 10시 5분의 일부만 발췌했다.

**`data`**

| _id | startedAt | endedAt |
|---|---|---|
| session-001 | 10:00:00 | 10:10:00 |

**`cameras`**

| _id | name | location | topic |
|---|---|---|---|
| cctv1 | 카메라 1 | 정문 | /cam1/rgb/compressed |
| cctv2 | 카메라 2 | 중앙 복도 | /cam2/rgb/compressed |

**`cctv_recordings`**

| _id | dataId | cameraId | startedAt | endedAt |
|---|---|---|---|---|
| rec-001 | session-001 | cctv1 | 10:00:00 | 10:10:00 |
| rec-002 | session-001 | cctv2 | 10:00:00 | 10:10:00 |

**`cctv_frames`**

| _id | recordingId | capturedAt | receivedAt | sequence | format | image |
|---|---|---|---|---:|---|---|
| frame-001 | rec-001 | 10:05:00.000 | 10:05:00.032 | 3000 | jpeg | 정문 JPEG 원본 |
| frame-002 | rec-002 | 10:05:00.000 | 10:05:00.045 | 3000 | jpeg | 복도 JPEG 원본 |
| frame-003 | rec-001 | 10:05:00.100 | 10:05:00.131 | 3001 | jpeg | 정문 JPEG 원본 |
| frame-004 | rec-002 | 10:05:00.100 | 10:05:00.148 | 3001 | jpeg | 복도 JPEG 원본 |

**`robots`**

| _id | name | model |
|---|---|---|
| robot2 | 로봇 2 | TurtleBot 4 |
| robot8 | 로봇 8 | TurtleBot 4 |

**`robot_tasks`**

| _id | dataId | robotId | rosTaskId | taskName | startedAt | endedAt |
|---|---|---|---:|---|---|---|
| task-001 | session-001 | robot2 | 41 | 중앙 복도 순찰 | 10:00:00 | 10:08:00 |
| task-002 | session-001 | robot8 | 42 | 정문 출입구 확인 | 10:02:00 | 10:10:00 |

**`robot_positions`**

| _id | taskId | measuredAt | receivedAt | frameId | x | y | yaw |
|---|---|---|---|---|---:|---:|---:|
| pos-001 | task-001 | 10:05:00.000 | 10:05:00.021 | site | 3.20 | 1.50 | 0.00 |
| pos-002 | task-002 | 10:05:00.000 | 10:05:00.028 | site | 8.10 | 4.20 | 1.57 |
| pos-003 | task-001 | 10:05:00.200 | 10:05:00.222 | site | 3.26 | 1.50 | 0.00 |
| pos-004 | task-002 | 10:05:00.200 | 10:05:00.231 | site | 8.10 | 4.25 | 1.57 |

## 4. 실시간 수신과 이력 저장

```mermaid
flowchart LR
    C[카메라 1·2] --> F[프레임 검증]
    R[robot2·robot8] --> P[로봇 상태 검증]
    F --> L[최신 영상·상태 메모리]
    P --> L
    L --> W[WebSocket 관제 화면]
    F --> B1[영상 버퍼]
    P -->|유효 좌표| B2[좌표 버퍼]
    B1 -->|10건 또는 500ms| S1[영상 저장 작업]
    B2 -->|10건 또는 500ms| S2[좌표 저장 작업]
    S1 --> D1[(cctv_frames)]
    S2 --> D2[(robot_positions)]
```

두 버퍼에 독립적인 타이머와 저장 작업을 둔다. 한 버퍼 안에서는 장비를 합쳐 센다. 예를 들어 카메라 1의 7장과 카메라 2의 3장이 모이면 영상 10건을 즉시 저장 대상으로 넘긴다. 이때 좌표 버퍼의 대기 시간과 건수는 유지된다.

| 조건 | 동작 |
|---|---|
| 빈 버퍼에 첫 건 도착 | 단조 시계로 500ms 후의 마감 시각을 정한다. 이후 데이터가 들어와도 마감 시각을 연장하지 않는다. |
| 10번째 문서 도착 | 즉시 10건을 저장 작업에 넘기고 다음 묶음을 받는다. |
| 첫 건부터 500ms 경과 | 1~9건도 즉시 넘긴다. 새 메시지가 없어도 타이머가 동작한다. 빈 버퍼는 쓰기를 생략한다. |
| 관제 종료 | 해당 세션의 수신을 마감하고 두 버퍼의 잔여분을 즉시 넘긴다. 진행 중인 쓰기와 재시도까지 확인한다. |

500ms는 묶음을 만들어 저장 작업에 넘기기까지의 최대 대기 시간이다. 저장 작업의 대기열, 네트워크, DB 처리 및 재시도에 걸리는 시간은 별도다. 한 묶음은 최대 10개의 독립 문서로 기록한다.

### 500ms 동안의 동작 예

카메라 두 대가 각각 100ms마다, 로봇 두 대가 각각 200ms마다 동시에 전송한다고 가정한다.

| 첫 수신 후 | 영상 버퍼 | 좌표 버퍼 |
|---:|---|---|
| 0ms | 2건, 타이머 시작 | 2건, 타이머 시작 |
| 100ms | 4건 | 2건 |
| 200ms | 6건 | 4건 |
| 300ms | 8건 | 4건 |
| 400ms | **10건 일괄 쓰기** | 6건 |
| 500ms | 다음 묶음 2건, 새 타이머 시작 | **시간 만료로 6건 일괄 쓰기** |

### 저장 실패와 메모리 관리

- 수신 시 각 문서의 `_id`를 한 번 생성한다. 저장은 기존 백엔드의 `bulk_write` 방식대로 `UpdateOne`에 `_id` 조건, `$setOnInsert`, `upsert=True`를 사용하고 `ordered=False`로 실행한다. 일부만 성공해도 같은 ID로 재시도하면 이미 저장된 문서가 중복되지 않는다.
- 일시적인 DB 장애가 발생하면 실패한 묶음을 유지하고 재시도한다. 영구적인 형식 오류는 해당 문서 ID와 원인을 기록하고 다른 정상 문서의 저장을 계속한다. DB 응답을 기다리는 동안에도 다음 묶음의 수신과 타이머 처리를 계속한다.
- 저장 대기 한도는 영상과 좌표가 각각 2,048건이다. 영상은 한 장에 최대 8MiB, 저장 대기 중인 이미지 합계는 최대 64MiB로 제한한다. 버퍼, 큐, 전송 및 재시도 중인 문서를 모두 포함한다.
- 한도에 도달하면 해당 버퍼의 새 기록을 제외하고 영상·좌표별 누락 건수를 올린다. 실시간 화면은 계속 갱신한다. 메모리에만 있던 기록은 프로세스가 강제 종료되면 유실될 수 있다.
- 정상 종료 시 수신을 멈추고 잔여분을 즉시 전송한다. 작성 중인 두 묶음과 열린 구간을 모두 저장한 후 세션을 닫는다. 15초 안에 저장을 확인하지 못하면 종료 시각을 미확정 상태로 두고 세션 ID와 미저장 건수를 서버 로그에 남긴다.

## 5. 조회와 인덱스

기본 재생 기준인 서버 수신 시각에 맞춘 인덱스다. 장비 정보는 기본 `_id` 인덱스로 조회한다.

```js
db.data.createIndex({ startedAt: -1 })
db.cctv_recordings.createIndex({ dataId: 1, cameraId: 1, startedAt: 1 })
db.robot_tasks.createIndex({ dataId: 1, robotId: 1, startedAt: 1 })
db.cctv_frames.createIndex({ recordingId: 1, sequence: 1 }, { unique: true })
db.cctv_frames.createIndex({ recordingId: 1, receivedAt: 1, sequence: 1 })
db.robot_positions.createIndex({ taskId: 1, receivedAt: 1, _id: 1 })
```

### 특정 시점의 영상과 좌표

1. 세션 ID로 녹화 구간과 작업 구간을 조회한다. 장비별로 재생 시각을 포함하는 구간을 찾는다.
2. 해당 구간에서 재생 시각 이하인 가장 최근 프레임과 좌표를 선택한다. 수신이 끊겨 기록이 오래됐거나 구간에 데이터가 없으면 미수신으로 표시한다.
3. 연속 재생은 구간별로 필요한 시간 범위를 한 번에 조회한 뒤 시각 순으로 재생한다. 영상은 프레임 간 실제 시간 차이를 적용한다. 메타데이터만 조회할 때는 `image`를 제외한다.

아래는 위 예시의 10시 5분 0.050초에 정문 영상과 robot2 좌표를 조회하는 mongosh 예다.

```js
const t = ISODate("2027-01-02T10:05:00.050+09:00")
const active = {
  dataId: "session-001",
  startedAt: { $lte: t },
  $or: [{ endedAt: null }, { endedAt: { $gt: t } }]
}
const recording = db.cctv_recordings.findOne({ ...active, cameraId: "cctv1" })
const task = db.robot_tasks.findOne({ ...active, robotId: "robot2" })

if (recording) {
  db.cctv_frames.find(
    { recordingId: recording._id, receivedAt: { $lte: t } },
    { image: 0 }
  ).sort({ receivedAt: -1, sequence: -1 }).limit(1).forEach(printjson)
}
if (task) {
  db.robot_positions.find(
    { taskId: task._id, receivedAt: { $lte: t } }
  ).sort({ receivedAt: -1, _id: -1 }).limit(1).forEach(printjson)
}
```

예상 결과는 `frame-001`과 `pos-001`이다. 같은 시각에 `cctv2`와 `robot8`을 선택하면 `frame-002`와 `pos-002`가 나온다.

## 6. 적용 전 확인할 항목

- 두 카메라가 각각 초당 10장, 두 로봇이 각각 초당 5건을 10분간 보내면 영상 12,000건과 좌표 6,000건이 생성된다. 유효한 메시지를 모두 받은 경우 장비별 건수와 재생 순서를 대조한다.
- 10건 도달, 한 건 수신 후 500ms 동안 무수신, 10건 미만에서 관제 종료를 각각 확인한다. 한쪽 버퍼를 저장해도 다른 쪽 타이머는 유지돼야 한다.
- 녹화 재연결과 작업 전환 직전에 대기하던 문서가 기존 부모 ID로 기록되는지 확인한다. 일부 쓰기 성공 후 재시도했을 때 중복 건수는 0이어야 한다.
- 실제 장비에서 영상·좌표별 대기열 길이, 가장 오래된 기록의 대기 시간, DB 쓰기 소요 시간, 누락 건수, 평균 프레임 크기를 측정한다. 영상 저장량은 카메라 수 × 초당 프레임 수 × 평균 압축 크기 × 녹화 시간으로 추산한다.
