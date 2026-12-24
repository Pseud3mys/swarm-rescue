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

## La règle

Pas restants = le plus petit des deux :

- limite de pas - pas ;
- temps réel restant / (1,2 x secondes par pas, moyenne glissante), si le temps réel compte.

Durée d'un retour = route / 3 px par pas + 40 pas d'entrée + 25 pas par autre drone encore dehors. L'entrée se prend un
par un : le dernier attend tous les autres. Si tous sont déjà rentrés, ce terme vaut 0.

- **Rentrer maintenant** (`must_go_home`) : refait à chaque décision avec la vraie route. C'est la seule garantie.
- **Partir ou non pour une tâche** (`fits_time`) : aller + retour avec la même durée de retour. Pour un blessé, il faut
  aussi le temps de le saisir (60 pas) et de le porter (1,9 px par pas).
- Un porteur finit toujours sa livraison. Un témoin de zone mortelle rentre comme les autres. Un drone n'offre plus son
  aide à un porteur s'il n'a pas le temps de finir.

