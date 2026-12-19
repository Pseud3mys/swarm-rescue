#!/bin/bash
# p01.sh <pair 0|1> <seed> [map] -> /tmp/pb/games/p01_s<seed>_pair<p>.txt + boîte noire
p=$1; seed=$2; map=${3:-MapPortage01}
mkdir -p /tmp/pb/games
cd /home/user/swarm-rescue
env OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 SLAM_PAIR=$p SLAM_CARRY_SIDE=auto SWARM_RESCUE_USE_SHADERS=false \
  xvfb-run -a /tmp/venv_sr/bin/python perf/slam/swarm_bench.py --map $map --seed $seed --brain enchere --walltime 100000 --steps 0 \
  --zones NO_COM_ZONE NO_GPS_ZONE KILL_ZONE --every 500 --bb p01_s${seed}_pair$p 2>&1 | grep -v -E "ALSA|antialias" > /tmp/pb/games/p01_s${seed}_pair$p.txt
