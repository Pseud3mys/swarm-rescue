#!/bin/bash
# f02.sh <pair 0|1> <seed> [video] -> /tmp/pb/games/f02p_s<seed>_pair<p>.txt + boîte noire (+ vidéo de debug)
p=$1; seed=$2; vid=$3
cd /home/user/swarm-rescue
extra=""
[ -n "$vid" ] && extra="--debug-video f02_s${seed}_pair$p.mp4 --dv-every 4"
env OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 QT_QPA_PLATFORM=offscreen SLAM_PAIR=$p SLAM_CARRY_SIDE=auto SWARM_RESCUE_USE_SHADERS=false \
  xvfb-run -a /tmp/venv_sr/bin/python perf/slam/swarm_bench.py --map MapFinal_2025_26_02 --seed $seed --brain enchere --walltime 100000 --steps 0 \
  --zones NO_COM_ZONE NO_GPS_ZONE KILL_ZONE --every 500 --bb f02p_s${seed}_pair$p $extra 2>&1 | grep -v -E "ALSA|antialias" > /tmp/pb/games/f02p_s${seed}_pair$p.txt
