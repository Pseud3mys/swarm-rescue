#!/bin/bash
# G01 (MapGrande01), 1 graine (avec vidéo), sans relance, après la série run_all.sh. Vidéos (debug + simulateur) pour la graine 1.
#   bash perf/eval_main/run_grande.sh [dossier_sortie]
OUT=${1:-/mnt/project-files/eval_main_2026-12-20}
PY=${PY:-/home/user/venv/bin/python}
ROOT=$(cd "$(dirname "$0")/../.." && pwd)
mkdir -p "$OUT/parties" "$OUT/videos"
export QT_QPA_PLATFORM=offscreen
while [ ! -f "$OUT/FINI" ]; do sleep 30; done       # attend la fin de la série principale
cd "$ROOT"
for seed in 1; do
  name=G01_g$seed; dv=""
  [ $seed = 1 ] && dv="--debug-video $OUT/videos/${name}_debug.mp4 --video $OUT/videos/${name}_sim.mp4"
  env OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 SWARM_RESCUE_USE_SHADERS=false \
    xvfb-run -a $PY perf/slam/swarm_bench.py --map MapGrande01 --seed $seed --brain enchere --walltime 100000 --steps ${GSTEPS:-15000} \
    --zones NO_COM_ZONE NO_GPS_ZONE KILL_ZONE --every 500 --bb "$OUT/parties/$name" $dv < /dev/null 2>&1 \
    | grep -v -E "ALSA|antialias" > "$OUT/parties/$name.txt"
done
echo FINI > "$OUT/FINI_G01"
