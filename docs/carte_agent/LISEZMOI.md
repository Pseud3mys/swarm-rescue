# Carte de l'agent agent_slam

Demande d'Alexandre (2026-12-24) : identifier les sous-systèmes de l'agent, puis un graphe précis à
la fonction (une fonction = un nœud), reliées par leurs différents flux, avec une vue lisible des sous-systèmes.

- `graphe_agent.html` : le graphe, à ouvrir dans un navigateur. Vue des 17 sous-systèmes, vue des 664 fonctions.
- `graphe_fonctions.json` : les mêmes données (fonctions, sous-système, liens par flux).
- `outil/` : le générateur. `sh docs/carte_agent/outil/generer.sh` refait les deux premiers fichiers.

## D'où viennent les liens

Quatre flux : appel, rappel (fonction confiée à une autre), donnée (l'une écrit un état, l'autre le lit), radio.
Appels et données sont lus dans le code (`outil/extract.py`). Les types qui manquent au code et les appels réels ont été
relevés dans des parties simulées (`outil/traces/`). Un lien « pas vu en partie » n'a pas tourné dans ces parties : ce
n'est pas la preuve qu'il est inutile. Journaux, mesures de temps et réglages fixes ne comptent pas comme données.

## À tenir à jour à la main, dans `outil/desc.py`

- `SS` et `O` : le découpage en sous-systèmes (choix de l'agent qui a fait la carte, pas une structure du code).
- `RADIO` : qui émet et qui reçoit chaque canal ; à compléter quand un canal est ajouté dans `Body._wire_net`.
- `D` : la description des fonctions sans docstring. Une fonction renommée arrête la génération avec son nom.
- Les flèches du plan d'ensemble sont `FL`, dans `outil/build.py`.

## Refaire les relevés

Depuis la racine du dépôt, avec un écran ou `xvfb-run -a`, dans un Python 3.12 ou plus qui a les dépendances du projet
(`LIM` : arrêt au bout de tant de secondes) :

    LIM=330 python docs/carte_agent/outil/releve_appels.py docs/carte_agent/outil/traces/g1.json perf/slam/swarm_bench.py --map MapMedium02 --steps 2500 --bb non
    python docs/carte_agent/outil/releve_types.py docs/carte_agent/outil/traces/types.json perf/slam/swarm_bench.py --map MapMedium02 --steps 700 --bb non
