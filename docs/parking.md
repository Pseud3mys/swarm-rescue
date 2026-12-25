# Parking « aimants » (retour en zone de retour)

Code : `src/swarm_rescue/solutions/agent_slam/parking.py` (pur, testé seul : `tests/agent_slam/test_parking.py`),
branché dans `body.py` (`go_home`, `_park_drive`, `_announce_spot`, `_heard_spot`, `_claims`).
L'écart des garés devant un porteur (`routes.py`, `Body._yield_check`) est inchangé : voir `routes_base.md`.

## Pourquoi une refonte (2026-12-19)

Sur MapDepose01 (graines 1 et 5, `main` 7299d67), des drones finissaient dehors ou rentraient très tard. Trois causes,
lues dans les boîtes noires :

1. **Retour d'écart hors zone.** Un drone idle dans le couloir nord s'écarte pour un porteur ; son « point de retour »
   est là où il attendait, dans le couloir. Il passe en « rentrer » pendant l'écart, puis, l'écart fini, repart tout
   droit à ce point, à contresens de la file qui rentre (g5 : D1 quitte la zone au pas 1508 et bouche la bouche du
   couloir jusqu'à la fin ; g1 : D3, même chose).
2. **La file attend sans fin.** La règle Q suivait un drone arrêté sur son dernier sens de marche retenu pendant
   300 pas : derrière un garé ou un idle, la file s'arrêtait. Et deux drones presque côte à côte se voyaient chacun
   « devant » l'autre : les deux s'arrêtaient (g5, pas 2000, couloir nord).
3. **« Parking bloqué -> garé sur place ».** Après 80 pas sans avance, un drone se garait là où il était (souvent
   sur la bouche d'entrée), ce qui bloquait les suivants.

Les rustines de la branche `wty3ak` (règle D, point d'entrée, écart ramené dans la zone) ne sont pas reprises.

## Les règles

1. **Places.** Une grille fixe dans l'emprise des places de départ (`Body._home_spots`), la même chez tous. Une place
   trouvée hors zone (capteur) est rentrée de 12 px vers le centre (`_spot_nudge`, inchangé).
2. **Qui va où : une seule affectation commune** (`parking.assign`, depuis le 2026-12-25). Chaque drone qui rentre
   annonce par radio (flux `etat`, clé `("spot",)`, tous les 10 pas et à chaque changement, durée de vie 40 pas) sa
   place, sa position et s'il est arrivé. Chacun refait le même calcul sur la même table d'annonces (il s'y compte tel
   qu'il s'est annoncé), à chaque pas une fois garé ou à moins de 40 px de sa place, tous les 5 pas en route.
   - **Arrivés** (garés, ou à moins de 150 px de route de la première place, la leur ou non) : moindre total des distances **au carré**.
     Plusieurs décalages d'une place coûtent moins qu'un long trajet : le nouveau prend l'entrée, la ligne se décale d'un
     cran, tous en même temps, et personne ne se croise.
   - **Pas de mouvement inutile** : rester ne coûte rien à un garé, même un peu poussé, et changer de place coûte 15² px².
   - **Encore loin** : ils prennent les places qui restent et ne font bouger personne.
   - Un drone écarté pour un porteur garde sa place (clé `("park",)`), hors du calcul.
   - Remplace « la libre la plus proche » et l'échange à deux (19/12). L'échange ne partait que si l'arrivant était à
     moins de 80 px d'un garé voisin de la place libre (F01 graine 2 : 360 pas d'attente), jamais entre deux drones pas
     encore garés (F01 graine 5 : 415 pas face à face), et un échange sur deux visait une place qu'un autre prenait
     aussi. Une affectation globale existait avant le 19/12 (coût d**1,15) ; ici le coût est au carré, les drones
     lointains ne déplacent personne et tous calculent sur les annonces, pas chacun sur sa propre vue.
   - Essayé puis retiré (19/12) : « la plus loin de moi » pour remplir la zone par le fond. MapDepose01 a deux entrées
     (nord et sud) : les drones traversaient toute la zone en longeant les garés et le centre de secours.
3. **Conduite.** Loin de ma place : la route. À moins de 40 px : approche directe, attirée par la place
   (2 px/pas au plus) et repoussée par tout drone à moins de 36 px entre centres. Garé (à moins de 8 px de ma place
   et dans la zone, capteur officiel) : rien, le repos de la conduite laisse passer les autres (`idle_push`). Cette
   approche n'applique pas la règle Q : un garé n'est pas une tête de file.
4. **Après un écart pour un porteur**, un drone qui rentre ne revient pas au point de départ de l'écart : sa place le
   rappelle.

## File (règle Q, `avoid.follow_file`)

- `BEHIND_D = 12` px (essai de 8375c20, devenu le défaut) : je ne suis un drone que si je suis derrière lui dans SON
  sens de marche ; deux drones presque côte à côte ne s'attendent plus l'un l'autre (`SLAM_BEHIND_D=0` : ancien
  comportement). MapDepose01 g3 : 2 pv perdus au lieu de 8, g5 : 14 au lieu de 17.
- Essayé puis laissé coupé : ne plus suivre un drone arrêté depuis plus de 60 pas (`SLAM_STOP_MEM=60`, défaut 300 =
  comme avant). La file contournait plus tôt, mais avec plus de contacts (g3 : 18 pv perdus contre 9). Avec le
  parking réécrit, la file ne bute plus sur un garé : l'approche de place n'applique pas Q, et plus personne ne
  ressort de la zone à contresens.

## Journal

`garé`, `décalé` (garé, je change de place pour en accueillir un autre), `place changée` (en route, l'affectation m'en
donne une autre), `place hors zone`.

## Mesures de l'affectation commune (2026-12-25)

Toutes les zones, cerveau enchere. « main » : boîtes noires du 24/12 (afd91ed ; F01 graine 2 rejouée). Attente : pas
passés près de la zone, à l'arrêt, loin de sa place. Comptes par drone qui se gare, `scripts/cmp.py` et `inutile.py` dans
`audits/attribution_places_2026-12-25` (fichiers du projet).

| Partie | Attente, main -> nouveau | Le plus long pour se garer | Garés déplacés |
|---|---|---|---|
| F01 g1 | 97 -> 111 | 78 -> 78 | 27 -> 14 |
| F01 g2 | 3693 -> 93 | 3751 -> 103 | 7 -> 6 |
| F01 g3 | 1008 -> 137 | 274 -> 110 | 42 -> 12 |
| F01 g5 | 1278 -> 93 | 446 -> 85 | 27 -> 13 |
| F01 g8 | 581 -> 88 | 240 -> 119 | 23 -> 8 |
| M02 g1 | 93 -> 82 | 49 -> 81 | 22 -> 5 |
| M02 g2 | 262 -> 28 | 160 -> 76 | 11 -> 10 |

Aucun garé n'est revenu à son ancienne place dans les 60 pas avec le nouveau code. Le score ne dépend presque pas du
parking (il compte le dernier sauvetage), et deux parties de même graine divergent avant le premier retour.

Bruit d'une partie à l'autre : main rejoué le 25/12 donne 93,9 sur F01 g1 (95,3 la veille) et 94,7 sur F01 g3 (95,9) ; le
nouveau code, 93,4 et 94,8. Avec cette relecture de main, l'attente est de 159 pas (g1) et le plus long 388 pas (g3).

Vérification avec le main du 25/12 au soir (main -> nouveau) : MapDepose01 graine 5, le plus long pour se
garer 170 -> 51 pas, attente 134 -> 42 ; graine 1, 152 -> 76 et 257 -> 53 ; F03 graine 3, 97 -> 114 et 42 -> 57. Aucun
garé n'est revenu à son ancienne place. MapDepose01 graine 1 finit mal dans les deux cas (67,0 et 72,5) : deux porteurs,
D5 et D7, avancent côte à côte à environ 0,1 px/pas dans le couloir nord, du pas 400 au pas 2300. Rien à voir avec le parking.
