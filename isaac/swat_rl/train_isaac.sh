#!/bin/bash
# 배경에서 돌고, 죽으면 마지막 저장부터 스스로 잇는다. 멈춤: systemctl --user stop cqb-place-이름
N=$1; S=${2:-0}; I=${3:-300}; V=${4:-1024}; W=$(realpath "$5"); D=$(cd "$(dirname "$0")" && pwd)
systemd-run --user --unit="cqb-place-$N" --working-directory="$D" -E OMNI_KIT_ACCEPT_EULA=YES -p Restart=on-failure -p RestartSec=15 \
  -p StandardOutput=append:"$D/runs/$N.txt" -p StandardError=append:"$D/runs/$N.txt" \
  systemd-inhibit --what=sleep:idle --who=cqb --why=training "$D/../isaac_env/bin/python" -u train_isaac.py --name "$N" --seed "$S" --iters "$I" --envs "$V" --init "$W" --every 20
