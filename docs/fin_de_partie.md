# Fin de partie : être rentré à temps

Demande d'Alexandre (24/12/2026) : un retour fiable et bien pensé, pas une marge ajoutée après coup, aussi bien pour la
limite de pas que pour la limite de temps réel ; le temps réel doit pouvoir être coupé quand plusieurs parties tournent
à la fois.

Code : `brains/common.py` (`EndOfGameBudget`), `Body.drones_outside`, `Body._parked_others`, `Navigator._is_parked`.
Mesure d'une partie : `python perf/slam/retour.py PARTIE.bb.jsonl`.

## Ce qui faisait perdre des drones

F01 graine 2 du 20/12 : cinq drones dehors à la fin, 10 points. Ils partent 440 à 560 pas avant la fin et sont devant
la zone de retour 100 à 200 pas plus tard. Ils y restent arrêtés plus de 300 pas : la règle Q (la file) les fait
attendre derrière un drone **déjà garé** à l'entrée, qui n'ira jamais plus loin. Sur F01 graine 1, un drone seul attend
au même endroit plus de 400 pas. Une marge plus grande ne corrige pas cela : elle fait attendre plus longtemps.

Donc : quand je rentre, un drone arrivé à sa place (place et position annoncées par radio, `("spot",)`) n'est plus une
tête de file. Les drones encore en route restent suivis. C'est la même règle que l'approche finale (`parking.md`).
(Depuis le 25/12, la file n'existe plus : un garé est poussé, `forces.py`.)

Deuxième cause, vue sur F03 (avant et après la première correction) : un drone garé s'écarte **hors de la zone** pour
laisser passer un porteur, et y attend encore à la fin. Un drone écarté dehors revient maintenant quand il ne lui reste
que le temps de revenir, et ne sort plus après. De même, dans les 40 derniers pas, un drone déjà dans la zone y reste :
il ne la traverse plus pour rejoindre une autre place (F01 graine 2 : ressorti au bord, rentré 9 pas avant la fin).

## La règle

Pas restants = le plus petit des deux :

- limite de pas - pas ;
- temps réel restant / (1,2 x secondes par pas, moyenne glissante), si le temps réel compte.

Durée d'un retour = route / 3 px par pas + 40 pas d'entrée + 25 pas par autre drone encore dehors. L'entrée se prend un
par un : le dernier attend tous les autres. Si tous sont déjà rentrés, ce terme vaut 0.

- **Rentrer maintenant** (`must_go_home`) : refait à chaque décision avec la vraie route. C'est la seule garantie.
- **Partir ou non pour une tâche** (`fits_time`) : aller + retour avec la même durée de retour. Pour un blessé, il faut
  aussi le temps de le porter (1,9 px par pas).
- Un porteur finit toujours sa livraison. Un témoin de zone mortelle rentre comme les autres. Un drone n'offre plus son
  aide à un porteur s'il n'a pas le temps de finir.

## Temps réel

- Coupé dans les bancs : `swarm_bench.py` sans `--walltime` n'a aucune limite de temps réel, ni pour la partie ni pour
  les drones. `--walltime 150` la remet pour les deux.
- Actif dans la soumission (`MyDroneEval.USE_WALLTIME`). `SLAM_WALLTIME=0` l'y coupe aussi (plusieurs parties à la
  fois avec `MyDroneEval`), `SLAM_WALLTIME=1` l'active partout.
- Durée d'un pas prévue par la moyenne glissante (18 parties enregistrées, 500 pas à l'avance) : le réel dépasse la
  prévision de 19 % au plus dans 95 % des cas. D'où le facteur 1,2.

## Vérification hors ligne

Boîtes noires du 20/12 (18 parties), retours aboutis de plus de 120 px, durée prévue au départ contre durée réelle. Les
aides de portage, qui restent en mission « rentrer », sont écartées.

| Retours | Nombre | Durée réelle moyenne | Durée prévue moyenne | Prévision suffisante |
|---|---:|---:|---:|---:|
| Sans attente derrière un garé | 96 | 214 pas | 453 pas | 98 % |
| Avec attente derrière un garé (corrigée depuis) | 15 | 527 pas | 540 pas | 73 % |

Sans le terme de file, la prévision ne suffirait que dans 83 % des 96 premiers. L'ancienne formule
(1,5 x route / 4 + 150) donnait 96 %, et 53 % des 15 autres.
Vitesse sur la route à vide : médiane 3,8 px par pas. Blessé en main, 264 portages : médiane 1,9.
Approche et saisie, 250 sauvetages : elles tiennent dans route / 3 (15 pas de moins, en médiane).

## Vérification en partie (24/12/2026)

Fin avancée (`swarm_bench.py --steps N`), main avec les blessés fantômes corrigés, avant / après, une graine par ligne.

| Partie | Rentrés avant | Rentrés après | Sauvés avant | Sauvés après |
|---|---:|---:|---:|---:|
| F01 graine 2, fin au pas 700 (première version) | 9/10 | 10/10 | 2 | 1 |
| F01 graine 2, fin au pas 1200 | 9/10 | 10/10 | 9 | 8 |
| F03 graine 1, fin au pas 1200 | 9/10 | 10/10 | 8 | 7 |

F01 graine 2 avec une limite de temps réel de 240 s (avant les deux dernières corrections, qui ne touchent que les
derniers pas) : arrêt au pas 857, 10 rentrés sur 10, le dernier 151 pas avant la fin.

**Limite connue** : dans ces parties très courtes, un blessé de moins est sauvé à chaque fois. Une graine par ligne : en
partie du hasard, mais la place réservée à la file (225 pas si les 9 autres sont dehors) arrête aussi l'exploration plus
tôt. Sur les vraies durées (7200 pas), le dernier blessé des parties du 20/12 est ramené entre les pas 2800 et 5200.
