#!/bin/bash
# M02, toutes zones, réglages par défaut, sur un arbre de travail du main mis à jour (ROOT) : graines 1 à 3, 3 à la fois.
ROOT=${ROOT:-/home/user/sr_main_maj}; OUT=${OUT:-/mnt/project-files/eval_main_2026-12-20/main_maj}; PY=/home/user/venv/bin/python
export ROOT OUT PY QT_QPA_PLATFORM=offscreen
mkdir -p $OUT
run() { cd $ROOT; env OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 SWARM_RESCUE_USE_SHADERS=false \
  xvfb-run -a $PY perf/slam/swarm_bench.py --map MapMedium02 --seed $1 --brain enchere --walltime 100000 --steps 5000 \
  --zones NO_COM_ZONE NO_GPS_ZONE KILL_ZONE --every 500 --bb $OUT/M02_g$1 < /dev/null 2>&1 | grep -v -E "ALSA|antialias" > $OUT/M02_g$1.txt; }
export -f run
printf "1\n2\n3\n" | xargs -P 3 -n1 bash -c 'run $0'
