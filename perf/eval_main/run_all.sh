#!/bin/bash
# Évaluation générale de agent_slam (main, réglages par défaut, toutes zones), autonome.
#   bash perf/eval_main/run_all.sh [dossier_sortie]
# M02 x10 graines, F01 / F02 / F03 (MapFinal_2025_26_0x) x3 graines, 2 parties à la fois.
# Par partie : <carte>_g<graine>.txt (sortie du banc), .bb.jsonl (boîte noire). Vidéo de debug pour les graines 1 et 2.
OUT=${1:-/mnt/project-files/eval_main_2026-12-20}
PY=${PY:-/home/user/venv/bin/python}
ROOT=$(cd "$(dirname "$0")/../.." && pwd)
mkdir -p "$OUT/parties" "$OUT/videos"
export OUT PY ROOT
# F01/F02/F03 : graines 1 a 3 (memoire : 3 a 5 Go par partie) ; M02 : graines 1 a 5
for s in 1 2 3; do for m in F01:MapFinal_2025_26_01 F02:MapFinal_2025_26_02 F03:MapFinal_2025_26_03; do echo "${m%%:*} ${m##*:} $s"; done; done > /tmp/eval_jobs.txt
for s in 1 2 3 4 5; do echo "M02 MapMedium02 $s"; done >> /tmp/eval_jobs.txt
export QT_QPA_PLATFORM=offscreen
one() {
  tag=$1; map=$2; seed=$3; name=${tag}_g${seed}
  grep -q "^RESULTAT" "$OUT/parties/$name.txt" 2>/dev/null && return 0   # déjà faite
  steps=7200; [ "$tag" = M02 ] && steps=5000      # limites officielles des cartes
  dv=""; [ "$seed" -le 2 ] && dv="--debug-video $OUT/videos/${name}_debug.mp4 --video $OUT/videos/${name}_sim.mp4"
  cd "$ROOT"
  env OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 SWARM_RESCUE_USE_SHADERS=false \
    xvfb-run -a $PY perf/slam/swarm_bench.py --map $map --seed $seed --brain enchere --walltime 100000 --steps $steps \
    --zones NO_COM_ZONE NO_GPS_ZONE KILL_ZONE --every 500 --bb "$OUT/parties/$name" $dv < /dev/null 2>&1 \
    | grep -v -E "ALSA|antialias" > "$OUT/parties/$name.txt"
}
export -f one
xargs -P ${PAR:-2} -L1 bash -c 'one $0 $1 $2' < /tmp/eval_jobs.txt
echo FINI > "$OUT/FINI"
