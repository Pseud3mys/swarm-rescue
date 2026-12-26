# Préférence de direction en exploration : essayée, en pause

**En pause depuis le 2026-12-26, retirée du code.** Aucune des forces essayées (20, 35, 50 %) ne change de façon mesurable les
doublons ni le score. Elle ne nuisait pas non plus.

## Le problème visé

Sur la moitié droite de F01, sans radio, les drones ne savent pas ce que les autres ont vu ou pris. Avec la même carte, ils font
les mêmes choix : graine 1, sept drones ont fouillé les mêmes endroits pendant qu'un blessé attendait dans le couloir du haut.

L'idée d'Alexandre : donner à chaque drone une préférence légère et fixe pour une direction, liée à son numéro, pour que deux
drones qui ne s'entendent pas fassent des tours un peu différents, sans aller vers une mauvaise frontière.

## Ce qui a été codé

Dans `brains/enchere.py`, au calcul de l'offre d'une frontière (`generate_tasks`), un bonus de plus :

```python
# me : numéro du drone ; pos : ma position ; pt : la frontière ; cost : px de route ; FORCE = 0.2
a = math.pi * (3.0 - math.sqrt(5.0)) * me                  # angle d'or : directions bien réparties quel que soit le nombre
dx, dy = pt[0] - pos[0], pt[1] - pos[1]
bonus += min(FORCE * cost, 500.0 * FORCE) * (dx * math.cos(a) + dy * math.sin(a)) / math.hypot(dx, dy)   # 0 si d < 1 px
```

Une frontière du côté préféré compte donc jusqu'à 20 % plus proche, une à l'opposé jusqu'à 20 % plus loin, 100 px au plus.

1. PR 41 : active partout. Un bonus fixe de 40 px a aussi été essayé.
2. PR 44 : active seulement en zone sans radio (`f.comm_ok` faux), car avec la radio l'enchère sépare déjà les drones.
3. 35 et 50 % essayés sans radio, jamais fusionnés.

## Comment ça a été mesuré

Doublon (« exploration refaite ») : un pas où un drone en exploration est dans une case de 60 px où un autre drone est déjà passé.
Compté dans la boîte noire, avec et sans radio à part. F01, trois zones, 10 drones, mêmes graines avec et sans la préférence ;
écart moyen graine par graine ± erreur type. Un écart plus petit que deux erreurs types ne prouve rien.

**Mesure retenue** : parties rapides ([`BANC_RAPIDE.md`](BANC_RAPIDE.md)), 12 graines (11 pour 50 %, une partie coupée), active sans
radio seulement, code de main `9972123`. À 0 % : score 95,83, 6515 pas-drone refaits sans radio.

| Force | Score | Refait sans radio (pas-drone) | Dernier sauvetage (pas) |
|---|---|---|---|
| 20 % | +0,18 ± 0,20 | +140 ± 605 (+2 %) | -89 ± 136 |
| 35 % | 0,00 ± 0,20 | +388 ± 769 (+6 %) | +17 ± 136 |
| 50 % | +0,18 ± 0,30 | +299 ± 1155 (+5 %) | -135 ± 200 |

**Vraies parties**, avant, avec trop peu de graines :

- Active partout, 8 graines : score 96,14 sans, 96,17 à 20 %, 96,16 avec 40 px fixes. La baisse de 16 % des doublons annoncée alors
  n'a pas été retrouvée en recomptant (-2 % sans radio, +6 % avec radio).
- Active sans radio seulement, 5 graines : 35 % : score -0,24 ± 0,43 ; 50 % : -0,64 ± 0,25. Les 12 graines rapides ne confirment
  pas cette baisse à 50 %.
- F02, F03 (graines 1 à 3) et M02 (1 à 4), active partout à 20 % : 85,28 → 85,15, 96,28 → 96,21 et 95,34 → 95,80, sans erreur type.

## Ce qu'on ne sait pas

- Un effet de moins de 15 à 20 % sur les doublons serait passé inaperçu avec 12 graines.
- Les forces de 35 et 50 % n'ont été essayées que sur F01.
- Pourquoi elle n'aide pas n'a pas été établi. Un cas observé, F01 graine 3 à 20 % : plusieurs drones sans radio visaient
  quand même le même point (683, -79) entre les pas 1500 et 2000.

## La remettre

Le code et ses tests sont dans l'historique : `git show 010c9a3:src/swarm_rescue/solutions/agent_slam/brains/enchere.py` et
`git show 010c9a3:tests/agent_slam/test_taste.py`. Pour comparer : `serie_rapide.py --var SLAM_TASTE=0,0.2` une fois le réglage
remis. Prévoir bien plus de 12 graines pour voir un petit effet.
