# AMR 파트 (S.W.A.T 두 대용)

| 폴더 | 내용 |
|---|---|
| `swat_interfaces/` | 메시지와 서비스 |
| `swat_tactics/` | 임무 알고리즘(순찰, 교차 진입, 수색, 엄호, 합류)과 Nav2 연결. 실물에서 전체 임무를 마친 코드 |
| `swat_sim/` | 화면 없는 가상 로봇 두 대(시험용) |
| `swat_gazebo/` | 가제보 시연장과 터틀봇4 두 대, 실물 움직임 측정값(시험용) |
| `move/` | 도킹, 언도킹 순차 실행 |

실행 방법과 설계도는 `docs/amr/`, 강화학습은 `isaac/swat_rl/` 에 있습니다. VANGUARD 폴더에서 빌드합니다.

    colcon build --packages-select swat_interfaces swat_tactics
