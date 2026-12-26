# Banc rapide : jouer le vrai agent sans affichage ni rendu

Pour essayer un réglage ou une règle sur beaucoup de graines. Une partie de F01 prend 9 à 10 min au lieu de 16 (4 parties à la
fois sur 4 cœurs).

```bash
# des graines, des réglages, un tableau comparé graine par graine (la première valeur est la référence)
python perf/slam/serie_rapide.py --map MapFinal_2025_26_01 --graines 1-12 --var SLAM_FORCES=1,0 --jobs 4
# une seule partie : toutes les options de swarm_bench.py marchent
python perf/slam/swarm_bench.py --rapide --map MapFinal_2025_26_03 --seed 1 --steps 0 --brain enchere \
    --zones NO_COM_ZONE NO_GPS_ZONE KILL_ZONE --bb f03_s1
```

La boîte noire est la même qu'en vraie partie (`docs/OUTILS.md`) : `bb.py`, `bouchons.py` et les scripts d'analyse marchent sans
changement. `serie_rapide.py --lire DOSSIER` refait le tableau sans rien rejouer ; une partie déjà finie n'est pas rejouée. Sous
Linux sans écran, rien d'autre à régler.

## Ce qui est vrai, ce qui est simplifié

| | |
|---|---|
| Agent (SLAM, route, enchères, main, radio) | **vrai code**, à chaque pas |
| Physique, chocs, saisie, portage, dépose, sauvetage | **vrai simulateur** : elle coûte quelques % du temps, l'enlever ne ferait rien gagner |
| Radio, zones, bruit des capteurs, score | **vrai simulateur** |
| Lidar et sémantique | recalculés (`rapide.Rayons`) : décor dessiné une fois, drones et blessés cherchés à part avec leur vrai dessin. 99,6 % des rayons sont à moins de 3 px de ceux du simulateur ; le reste frôle un bras de drone |
| Fenêtre, vidéo du simulateur | absentes (`--video` ne marche pas ; `bb.py video` après coup, oui) |
| Limite de temps réel | absente |

Une partie rapide ne rejoue donc pas la même partie que la vraie avec la même graine : au premier rayon différent, les deux
divergent. Ce sont les moyennes sur plusieurs graines qui se comparent.

## Comparé aux vraies parties (F01, 3 zones, 2026-12-26)

17 vraies parties et 11 rapides ([préférence de direction](preference_direction.md) à 0, 20, 35 ou 50 % ; moyenne ± erreur type) :

| | vraies | rapides |
|---|---|---|
| score | 96,00 ± 0,10 | 95,88 ± 0,16 |
| dernier sauvetage (pas) | 2742 ± 64 | 2850 ± 105 |
| fin de l'exploration (pas) | 2428 ± 83 | 2583 ± 113 |
| exploration refaite sans radio (drone x pas) | 6107 ± 517 | 6725 ± 426 |
| exploration refaite avec radio (drone x pas) | 4143 ± 169 | 4302 ± 250 |
| vitesse en exploration (px/pas) | 5,23 ± 0,03 | 5,29 ± 0,04 |
| approche et saisie (pas) | 14,5 ± 0,4 | 14,3 ± 0,7 |
| vitesse d'un porteur avant le pas 1000 (px/pas) | 2,38 ± 0,01 | 2,40 ± 0,01 |
| vie perdue (pv) | 3,7 ± 0,6 | 3,0 ± 0,8 |

Seul écart vu : l'aide au porteur (`pair.py`) s'accroche dans 8 parties rapides sur 11 contre 4 vraies sur 11, à code égal. C'est
peut-être le hasard. À revérifier avant de s'en servir pour régler cette aide.

## D'où vient le temps, et pourquoi pas plus vite

Presque tout le temps restant est le calcul de l'agent (15 à 20 ms par drone et par pas, 10 drones), étalé sur des dizaines de
fonctions : zones, carte, régions, route. Aller nettement plus vite demande d'alléger l'agent lui-même, donc de ne plus
mesurer le vrai. `perf/modele/` est un modèle de ce genre, plus rapide et moins fidèle.
