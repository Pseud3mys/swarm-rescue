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
2. **Qui va où.** Chaque drone qui rentre annonce par radio (flux `etat`, clé `("spot",)`, tous les 10 pas, durée de
   vie 40 pas) sa place et le pas où il l'a prise. Une place est à celui qui l'a prise le premier (égalité : le plus
   petit numéro) ; un drone écarté pour un porteur garde la sienne (clé `("park",)`). Je garde ma place tant qu'elle
   est à moi. Sinon j'en prends une libre :
   - **dehors** : la plus loin de moi. On arrive du même côté, la zone se remplit par le fond, et l'entrée reste
     libre pour les suivants (les premiers garés ne bouchent pas le passage vers le fond) ;
   - **dedans** : la plus proche (je ne traverse pas les garés).
3. **Conduite.** Loin de ma place : la route. À moins de 40 px : approche directe, attirée par la place
   (2 px/pas au plus) et repoussée par tout drone à moins de 36 px entre centres. Garé (à moins de 8 px de ma place
   et dans la zone, capteur officiel) : rien, le repos de la conduite laisse passer les autres (`idle_push`). Cette
   approche n'applique pas la règle Q : un garé n'est pas une tête de file.
4. **Après un écart pour un porteur**, un drone qui rentre ne revient pas au point de départ de l'écart : sa place le
   rappelle.

## File (règle Q, `avoid.follow_file`)

- Un drone arrêté depuis plus de `STOP_MEM = 60` pas n'est plus une tête de file : glisser à droite et le filtre de
  sécurité le contournent (`SLAM_STOP_MEM` pour essayer une autre valeur).
- `BEHIND_D = 12` px : je ne suis un drone que si je suis derrière lui dans SON sens de marche ; deux drones côte à
  côte ne s'attendent plus l'un l'autre (`SLAM_BEHIND_D=0` : ancien comportement).

## Journal

`garé`, `place perdue` (ma place était à un autre qui l'avait prise avant : rare, annonces croisées), `place hors zone`.
