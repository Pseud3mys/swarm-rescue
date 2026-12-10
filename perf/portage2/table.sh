#!/bin/bash
# Tableau complet du banc : toutes les cartes, 1 et 2 drones, une partie à la fois. Sortie : debug_export/portage2/table_$1.txt
cd "$(dirname "$0")/../.."
out=debug_export/portage2/table_$1.txt
: > $out
export POLKW=v_frac=1.0 STAND=25
for L in libre droit porte coude zig epingle; do
  for n in 1 2; do
    timeout 280 .venv312/Scripts/python.exe -u perf/portage2/lab.py --layout $L --n $n --policy tandem --steps ${STEPS:-1000} 2>&1 | grep -aE "^(libre|droit|porte|coude|zig|epingle) " >> $out
  done
done
echo FIN >> $out
