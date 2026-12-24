#!/bin/bash
# batch.sh <out_dir> <mode> <env...> ; liste cartes x graines dans MAPS SEEDS
out=$1; mode=$2; shift 2
mkdir -p $out
for m in $MAPS; do for s in $SEEDS; do
  echo "$m $s"
done; done | xargs -P ${PAR:-4} -L1 bash -c 'cd /home/user/swarm-rescue; env OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 '"$*"' SWARM_RESCUE_USE_SHADERS=false xvfb-run -a /tmp/venv_sr/bin/python perf/slam/hand_bench.py --map $0 --seed $1 --side '"$mode"' --steps 2500 2>&1 | grep -v -E "ALSA|antialias" > '"$out"'/$0_$1.txt'
