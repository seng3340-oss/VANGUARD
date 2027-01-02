# 상황 상태와 최종 좌표 이력

`situations`는 CCTV가 처음 감지한 상황과 운영자가 발생을 확정한 상황을 구분한다. 관제 세션의 종료와 상황 종료에는 각각 별도 시각을 기록한다.

## 1. 관제 세션과 상황을 연결하는 방법

`data` 하나에 상황 여러 건이 연결된다. 같은 세션과 같은 카메라에서 동일한 상황 번호를 반복 수신하면 최초 탐지 시각을 유지하고 마지막 탐지 수신 시각을 갱신한다. [설치 코드](app/database/situations.py)에 문서 검증 규칙과 인덱스가 있다.

```mermaid
erDiagram
    data ||--o{ situations : dataId
    cameras ||--o{ cctv_recordings : cameraId
    data ||--o{ cctv_recordings : dataId
    cctv_recordings ||--o{ cctv_frames : recordingId
    cctv_recordings o|--o{ situations : recordingId
    data ||--o{ robot_tasks : dataId
    robots ||--o{ robot_tasks : robotId
    robot_tasks ||--o{ robot_positions : taskId
```

- 세션을 시작할 때 발급한 `data._id`를 `dataId`로 넣는다. 관제가 시작되고 **해당 상황을 처음 수신했을 때** 문서를 만든다. 버튼을 누르기 전의 탐지 시각도 남길 수 있다.
- ROS의 `situation_id`는 CCTV가 최초 탐지 때 발급한다. 같은 번호가 다른 세션이나 카메라에서 쓰일 수 있어 DB의 문서 ID는 별도의 UUID 문자열로 둔다.
- 현재 카메라 한 대가 공통 토픽 `/cam/detect`를 발행한다. `header.frame_id=map`은 좌표계다. 카메라 식별은 발행기 설정으로 확인하고, 여러 대를 연결할 때는 카메라별 토픽 또는 탐지 메시지에 장비 ID를 추가해야 한다. 연결되지 않은 녹화 구간이나 카메라 ID는 추정해서 채우지 않는다.
- 상황 하나에 작업 여러 건이 연결될 수 있으므로 향후 `robot_tasks.situationId`에 상황 문서의 `_id`를 넣는 방안을 권장한다. 순찰 작업은 `null`로 둔다. 현재 Atlas 검증 규칙을 변경할 때만 이 필드를 추가할 수 있다.

## 2. 상황 한 건의 필드

| 필드 | BSON 타입 | 생성 및 갱신 기준 |
|---|---|---|
| `_id` | string | 백엔드가 발급하는 상황 문서 UUID |
| `dataId` | string | `data._id` 참조 |
| `rosSituationId` | long | ROS `uint64 situation_id` 중 현행 JSON 범위인 0 이상 2⁵³ 미만 |
| `cameraId` | string 또는 null | 발행 카메라를 확인한 경우 `cameras._id` 참조 |
| `recordingId` | string 또는 null | 마지막 탐지를 수신했을 때 같은 세션·장비에 열려 있던 녹화 ID |
| `status` | string | `DETECTED`, `REPORT_PENDING`, `CONFIRMED`, `END_PENDING`, `ENDED` |
| `detectedAt` | date | 관제에서 해당 상황 ID를 처음 수신한 UTC 시각 |
| `lastDetectionReceivedAt` | date | 마지막 탐지를 관제 서버가 수신한 시각. ROS 관측 시각과 구분하고 영상 탐색에 사용 |
| `requestedAt` | date 또는 null | 최초 발생 요청을 관제 서버가 받은 시각 |
| `confirmedAt` | date 또는 null | CCTV가 발생을 확인한 서비스 응답을 받은 시각 |
| `endedAt` | date 또는 null | 같은 ID의 종료 성공을 확인한 시각 |
| `finalPosition` | object 또는 null | 성공한 서비스 응답의 좌표와 좌표계, 마지막 관측 시각. 확정 후 변경 금지 |
| `endRequestId` | string 또는 null | 기존 종료 요청 UUID. 응답 지연 시 같은 값으로 재시도 |
| `lastError` | string 또는 null | CCTV가 반환한 실패 사유 또는 통신 오류 유형 |
| `updatedAt` | date | DB에서 마지막 상태 전환을 반영한 시각 |

예를 들어 카메라 1이 복도에서 상황 17을 감지하고 2초 뒤 운영자가 발생을 확정하면 아래와 같이 기록한다. 예시 ID는 읽기 쉽게 줄여 썼다.

```js
{
  _id: "incident-001",
  dataId: "session-001",
  rosSituationId: NumberLong("17"),
  cameraId: "cctv1",
  recordingId: "rec-001",
  status: "CONFIRMED",
  detectedAt: ISODate("2027-01-02T10:05:00.010+09:00"),
  lastDetectionReceivedAt: ISODate("2027-01-02T10:05:02.082+09:00"),
  requestedAt: ISODate("2027-01-02T10:05:02.105+09:00"),
  confirmedAt: ISODate("2027-01-02T10:05:02.133+09:00"),
  endedAt: null,
  finalPosition: {
    frameId: "map",
    x: 3.25, y: 1.42, z: 0.0,
    stamp: { sec: 1798851902, nanosec: 75000000 }
  },
  endRequestId: null,
  lastError: null,
  updatedAt: ISODate("2027-01-02T10:05:02.133+09:00")
}
```

`finalPosition.stamp`에 `position.header.stamp`의 두 정수 값을 그대로 두면 BSON Date의 밀리초 아래 정밀도까지 비교할 수 있다. `receivedAt` 기준으로 저장한 프레임은 서버의 마지막 탐지 수신 시각으로 근사하여 찾는다. 정확한 프레임 귀속에는 동기화된 촬영 시각 또는 영상·탐지가 공유하는 프레임 ID가 필요하다.

## 3. 상태 변경과 장애 복구

| 사건 | 상태 변경 | 처리 규칙 |
|---|---|---|
| 새 상황 ID 수신 | 최초 → DETECTED | 활성 여부와 좌표 유효 여부를 구분한다. 빈 배열로 상황을 새로 만들지 않는다. |
| 상황 발생 클릭 | DETECTED → REPORT_PENDING | 해당 ID가 아직 활성일 때만 ROS 서비스를 호출한다. |
| 서비스 성공 | REPORT_PENDING → CONFIRMED | 성공 응답의 최종 위치와 확정 시각을 한 문서에서 함께 갱신한다. 이후 탐지 정지는 정상이다. |
| ID 불일치, 위치 무효 | REPORT_PENDING → DETECTED | 원인을 남긴다. 다음 유효 좌표가 발행되면 재요청한다. |
| 통신 시간 초과 | REPORT_PENDING 유지 | CCTV가 처리한 뒤 응답만 유실됐을 수 있다. 같은 상황 ID로 서비스 결과를 다시 확인한다. |
| 종료 요청 | DETECTED 또는 CONFIRMED → END_PENDING | 기존 종료 요청 UUID를 보존한다. 오탐도 종료할 수 있어 확정 좌표는 선택 필드다. |
| 종료 응답 성공 | END_PENDING → ENDED | 같은 ID의 종료 시각을 기록하고 최초 확정 좌표를 유지한다. |
| 종료 응답 실패 | 이전 상태로 복귀 | 재시도 전 활성 ID를 확인한다. 응답이 유실되면 동일 요청 UUID를 사용한다. |

여러 화면에서 동시에 눌러도 `_id`와 이전 `status`를 함께 필터링해 한 요청만 상태를 변경한다. 같은 상황의 재요청은 기존 확정 결과를 사용한다. **종료는 명시적인 응답으로 확인**한다. 주기 발행 중단, 통신 장애, 관제 세션 종료만으로 상황이 끝났다고 기록하지 않는다. 시간 초과 뒤 재시도할 수 있도록 미확정 상태와 상황 ID를 남긴다.

## 4. 상황이 발생했을 때 관제 화면에서 확인할 정보

1. 상황 번호와 시각으로 세션을 찾고, 해당 상황의 확정 좌표와 진행 상태를 읽는다.
2. `recordingId`를 조건으로 `cctv_frames.receivedAt ≤ lastDetectionReceivedAt`인 가장 최근 프레임과 앞뒤 10초 영상을 가져온다. 녹화가 그때 중단됐다면 다음 구간의 첫 영상을 당시 장면으로 대체하지 않는다.
3. 같은 `dataId` 아래에서 robot2와 robot8이 각각 상황 확정 시각에 수행했던 작업을 찾는다. 작업 ID별로 그 시각 이전의 최근 좌표를 가져온다. `site`와 `map`이 다르면 해당 지도를 기준으로 따로 표시한다.
4. 확정 시각이 없는 오탐과 미처리 요청은 탐지 시각을 기준으로 검색한다. 응답의 확정 좌표에 기본값을 임의로 채우지 않는다.

## 5. 조회와 인덱스

`GET /api/events/situations?data_id=세션ID`는 문서의 `_id`를 `situationId`로 반환한다. 장비에 명령을 보낼 때는 `rosSituationId`를 사용한다.

| 키 | 용도 |
|---|---|
| `{ dataId: 1, cameraId: 1, rosSituationId: 1 }` 고유 | 같은 활성 상황이 반복 수신돼도 문서 한 건만 생성한다. |
| `{ dataId: 1, detectedAt: 1 }` | 관제 세션의 전체 상황을 발생 순서대로 재생한다. |
| `{ status: 1, updatedAt: -1 }` | 미처리 요청과 아직 종료되지 않은 상황을 복원한다. |

상황 상태의 전환은 요청이 드문 제어 기록이므로 즉시 반영한다. 프레임과 좌표는 지금처럼 서로 독립된 10건 또는 500ms 버퍼를 사용한다. 관제 서버가 재시작하면 같은 카메라의 마지막 확정 또는 처리 대기 문서를 읽어 화면을 복구한다. 종료 응답이 유실된 경우 같은 상황 번호와 저장된 종료 요청 UUID로 결과를 다시 확인한다.

탐지 수신 콜백은 DB 응답을 기다리지 않는다. 최초 탐지는 저장 작업을 깨우고, 이후 반복 탐지는 500ms 간격으로 모아 갱신한다. 버튼을 누르면 남은 탐지 정보를 먼저 저장한 뒤 요청 상태를 기록하고 CCTV에 제어를 보낸다. 응답 직후 DB 연결이 끊기면 프로세스가 응답을 보관해 쓰기를 재시도한다. 저장이 완료되기 전에 프로세스까지 중단되면 대기 상태에서 같은 ID로 결과를 다시 확인해야 한다.
