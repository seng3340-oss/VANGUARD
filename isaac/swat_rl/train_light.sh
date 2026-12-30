#!/bin/bash
# 가벼운 시뮬에서 이어서 학습: ./train_light.sh 이름 시드 횟수 시작할_신경망.pt   멈춤: systemctl --user stop cqb-light-이름
N=$1; W=$(realpath "$4"); D=$(cd "$(dirname "$0")" && pwd)
systemd-run --user --unit="cqb-light-$N" --working-directory="$D" -p Restart=on-failure -p RestartSec=10 \
  -p StandardOutput=append:"$D/runs/$N.txt" -p StandardError=append:"$D/runs/$N.txt" \
  systemd-inhibit --what=sleep:idle --who=cqb --why=training $(which python3) -u ppo.py --name "$N" --seed "$2" --iters "$3" --init "$W"
