# AMR 파트 (S.W.A.T 두 대용)

| 폴더 | 내용 |
|---|---|
| [`swat_interfaces/`](swat_interfaces/README.md) | ROS 2 메시지 7종, 좌표 서비스와 관제용 명령 클라이언트 (ament_python) |
| `swat_tactics/` | 임무 알고리즘(순찰, 교차 진입, 수색, 엄호, 합류)과 Nav2 연결. 움직임 코드는 실물에서 전체 임무를 마친 것과 같고, JSON 통신으로 바꾼 뒤에는 가상에서만 확인 |
| `swat_sim/` | 화면 없는 가상 로봇 두 대(시험용) |
| `swat_gazebo/` | 가제보 시연장과 터틀봇4 두 대, 실물 움직임 측정값(시험용) |
| `move/` | 도킹, 언도킹 순차 실행 |

실행 방법과 설계도는 `docs/amr/`, 강화학습은 `isaac/swat_rl/` 에 있습니다. VANGUARD 폴더에서 빌드합니다.

    colcon build --packages-select swat_interfaces swat_tactics

실제 시연장 SLAM 맵(`SWAT_map.pgm`, `SWAT_map.yaml`)은 공개 저장소에 없을 수 있습니다. 없으면 AMR 담당자에게 받아 `swat_tactics/config/` 에 넣고 빌드합니다. 맵이 없으면 실물 launch 와 맵을 쓰는 테스트가 동작하지 않습니다.
