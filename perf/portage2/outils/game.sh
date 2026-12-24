#!/bin/bash
# game.sh <side> <map> <seed> <tag> -> /tmp/pb/games/<tag>_<side>.txt + boîte noire debug_export/slam/<tag>_<side>.bb.jsonl
side=$1; map=$2; seed=$3; tag=$4
mkdir -p /tmp/pb/games
cd /home/user/swarm-rescue
zones="NO_COM_ZONE NO_GPS_ZONE KILL_ZONE"
env OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 SLAM_CARRY_SIDE=$side SWARM_RESCUE_USE_SHADERS=false \
  xvfb-run -a /tmp/venv_sr/bin/python perf/slam/swarm_bench.py --map $map --seed $seed --brain enchere --walltime 100000 --steps 0 \
  --zones $zones --every 500 --bb ${tag}_${side} 2>&1 | grep -v -E "ALSA|antialias" > /tmp/pb/games/${tag}_${side}.txt
