# 1차 통합 · CCTV와 AMR 두 대의 ROS 2 시험

한 PC에서 CCTV팀의 합성 영상 발행 노드와 AMR팀의 Dock·Undock 액션 클라이언트를 함께 실행한다. 이 단일 PC 가상 시험에서는 두 AMR 노드가 CCTV 토픽을 직접 구독한다. 장비 시험용 Task Manager와 AMR팀 patrol 노드의 실행 방법은 [실제 통합 패키지](../vanguard_interface/README.md#장비-시험용-task-manager)에서 확인한다. 도킹 장치 두 대는 메모리에서 도킹 상태를 관리하는 모의 Create 3 액션 서버다. 한 번 실행하면 합성 상황 한 건을 처리하고 결과를 출력한다.

## 실행

ROS 2 Jazzy, `irobot_create_msgs`, Python Pillow가 설치된 환경에서 다음 명령을 실행한다.

```bash
cd ~/rokey_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select detecting vanguard_interface
source install/setup.bash
/usr/bin/python3 src/amr/move/phase1_lab.py
```

실행기는 도메인 99와 localhost 검색을 사용하고, 각 시험에 고유한 ROS 경로를 할당한다. CCTV 소스는 `fake`, 인터페이스는 JSON이다. 마지막 로그의 `PASS: both docked; common hold ...s`에서 두 번째 언도킹부터 첫 재도킹까지 측정한 시간을 확인할 수 있다.

## 한 사이클

| 순서 | 누가 무엇을 전달하는가 | 완료 기준 |
| --- | --- | --- |
| 1 | CCTV 노드가 `/cam/detect`에 `std_msgs/msg/String` JSON을 발행한다. `robot2`와 `robot8`이 같은 토픽을 각각 구독한다. | 두 노드가 합성 상황 ID를 수신한다. 반복 메시지는 추가 언도킹을 일으키지 않는다. |
| 2 | 각 AMR이 기존 액션 클라이언트로 자기 모의 베이스에 Undock을 요청한다. 성공하면 `/{robot}/undocked` 토픽으로 상황 ID와 완료 시각을 상대 AMR에 보낸다. | 같은 상황에 대한 두 대의 언도킹 성공이 확인된다. |
| 3 | 각 AMR은 두 완료 시각 중 늦은 시각을 기준으로 15초를 기다린다. | 공통 대기 시간이 지나면 각각 Dock을 요청한다. |
| 4 | `robot2`가 CCTV 종료 요청 토픽에 한 번 발행하고 요청 ID와 일치하는 성공 응답을 확인한다. | 두 모의 베이스가 각각 한 번씩 언도킹·재도킹했고 공통 대기가 15초 이상이면 시험이 통과한다. |

표의 토픽과 액션에는 실행 시 시험별 접두사가 붙는다. 완료 시각은 이 시험의 두 프로세스가 공유하는 호스트의 monotonic clock을 사용한다. 액션 실패, 상대 AMR의 완료 미수신, CCTV 종료 확인 실패는 시험 실패로 처리한다.

[통합 실행기](../amr/move/phase1_lab.py) · [AMR 액션 클라이언트](../amr/move/patrol.py) · [CCTV 발행 코드](../vision/cctv/detecting/detecting/node.py)
