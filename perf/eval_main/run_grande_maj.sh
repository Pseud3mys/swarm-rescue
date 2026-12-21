#!/bin/bash
# G01 (MapGrande01) avec vidéos, sur l'arbre de travail du main mis à jour (ROOT), une partie, sans relance.
ROOT=${ROOT:-/home/user/sr_main_maj}; OUT=${OUT:-/mnt/project-files/eval_main_2026-12-20/main_maj}; mkdir -p $OUT/videos; cd $ROOT
export QT_QPA_PLATFORM=offscreen
env OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 SWARM_RESCUE_USE_SHADERS=false \
  xvfb-run -a /home/user/venv/bin/python perf/slam/swarm_bench.py --map MapGrande01 --seed 1 --brain enchere --walltime 100000 --steps 15000 \
  --zones NO_COM_ZONE NO_GPS_ZONE KILL_ZONE --every 500 --bb $OUT/G01_g1 --debug-video $OUT/videos/G01_g1_debug.mp4 --video $OUT/videos/G01_g1_sim.mp4 < /dev/null 2>&1 \
  | grep -v -E "ALSA|antialias" > $OUT/G01_g1.txt
