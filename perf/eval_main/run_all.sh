#!/bin/bash
# Évaluation générale de agent_slam (main, réglages par défaut, toutes zones), autonome.
#   bash perf/eval_main/run_all.sh dossier_sortie ["M02 F01 F02 F03" ["graines"]]
# Par défaut M02 graines 1 à 5, F01 / F02 / F03 (MapFinal_2025_26_0x) graines 1 à 3, 2 parties à la fois (3 à 5 Go chacune).
# Ordre libre : JOBS="F01:1 F02:1 M02:4" remplace cartes et graines.
# Une partie déjà faite (ligne RESULTAT, sans EXCEPTION) n'est pas refaite : relancer la même commande reprend la série.
# Une partie déjà en cours (même $WORK) est attendue, pas doublée.
# Par partie : <carte>_g<graine>.txt (sortie du banc), .bb.jsonl (boîte noire). Vidéos (libegl1 et libxkbcommon0 requis) pour les graines 1 et 2.
# Tout est écrit sur le disque local ($WORK), puis copié dans le dossier de sortie à la fin de chaque partie.
OUT=${1:?dossier de sortie}
MAPS=${2:-M02 F01 F02 F03}
SEEDS=$3
PY=${PY:-/home/user/venv/bin/python}
WORK=${WORK:-/tmp/eval_main}
ROOT=$(cd "$(dirname "$0")/../.." && pwd)
mkdir -p "$OUT/parties" "$OUT/videos" "$WORK/parties" "$WORK/videos"
export OUT PY ROOT WORK
if [ -z "$JOBS" ]; then
  for m in $MAPS; do
    def="1 2 3"; [ "$m" = M02 ] && def="1 2 3 4 5"
    for s in ${SEEDS:-$def}; do JOBS="$JOBS $m:$s"; done
  done
fi
for j in $JOBS; do
  m=${j%:*}; map=MapFinal_2025_26_${m#F}; [ "$m" = M02 ] && map=MapMedium02
  echo "$m $map ${j#*:}"
done > "$WORK/jobs.txt"
export QT_QPA_PLATFORM=offscreen
one() {
  tag=$1; map=$2; seed=$3; name=${tag}_g${seed}
  f="$OUT/parties/$name.txt"
  while pgrep -f -- "--bb $WORK/parties/$name( |$)" > /dev/null; do sleep 5; attendu=1; done
  [ -n "$attendu" ] && sleep 10                   # le temps de sa copie
  grep -q "^RESULTAT" "$f" 2>/dev/null && ! grep -q "^EXCEPTION" "$f" && return 0   # déjà faite, sans erreur
  steps=7200; [ "$tag" = M02 ] && steps=5000      # limites officielles des cartes
  dv=""; [ "$seed" -le 2 ] && dv="--debug-video $WORK/videos/${name}_debug.mp4 --video $WORK/videos/${name}_sim.mp4"
  cd "$ROOT"
  env OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 SWARM_RESCUE_USE_SHADERS=false \
    xvfb-run -a $PY perf/slam/swarm_bench.py --map $map --seed $seed --brain enchere --steps $steps \
    --zones NO_COM_ZONE NO_GPS_ZONE KILL_ZONE --every 500 --bb "$WORK/parties/$name" $dv < /dev/null 2>&1 \
    | grep -v -E "ALSA|antialias" > "$WORK/parties/$name.txt"
  cp "$WORK/parties/$name".* "$OUT/parties/"
  for v in "$WORK/videos/${name}"_*.mp4; do [ -f "$v" ] && cp "$v" "$OUT/videos/"; done
  return 0
}
export -f one
xargs -P ${PAR:-2} -L1 bash -c 'one $0 $1 $2' < "$WORK/jobs.txt"
date -u +%FT%TZ > "$OUT/FINI"
