# 두 대 교차 진입과 엄호 강화학습

최종 임무 코드는 규칙 기반(`src/amr/swat_tactics`)이고, 이 폴더는 비교와 연구용입니다. 실물에는 아직 넣지 않았습니다.

- `sim.py`: 가벼운 2D 시뮬, `isaac_env.py`: 아이작심 5.1.0 PhysX 환경, `ppo.py`: 학습, `config.py`: 설정
- `train_light.sh`, `train_isaac.sh`: 학습 실행, `bench*.py`, `eval.py`, `newplace.py`: 시험
- `measured/`: robot2, robot8 실물 측정값, `runs/log.jsonl`: 학습 기록, `결과.md`: 결과
- 학습된 신경망(`runs/*.pt`)은 저장소 규칙에 맞춰 올리지 않았습니다. 필요하면 AMR 파트에 요청하세요.
