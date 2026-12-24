#!/bin/sh
# Refait docs/carte_agent/graphe_agent.html et graphe_fonctions.json depuis le code. Demande python3, git et graphviz.
#   sh docs/carte_agent/outil/generer.sh
set -e
cd "$(dirname "$0")"; S="$(git rev-parse --show-toplevel)/src/swarm_rescue/solutions/agent_slam"
python3 extract.py "$S" traces liens.json
python3 build.py liens.json "$S" > /dev/null
python3 - <<'P'
import json
d=open('data.json').read(); n=len(json.loads(d)['games'])
h=open('page.html').read().replace('/*DATA*/null',d.replace('</','<\\/')).replace('/*NG*/',{1:'une partie simulée',2:'deux parties simulées',3:'trois parties simulées'}.get(n,f'{n} parties simulées'))
open('../graphe_agent.html','w').write(h)
P
rm -f data.json liens.json; rm -rf __pycache__
