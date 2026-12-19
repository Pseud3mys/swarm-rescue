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
2. **Qui va où.** Chaque drone qui rentre annonce par radio (flux `etat`, clé `("spot",)`, tous les 10 pas et à
   chaque changement, durée de vie 40 pas) sa place, le pas et la distance où il l'a prise, et sa position.
   - Une place est à celui qui l'a prise le premier ; prises dans la même fenêtre de 20 pas (fin de partie : tous
     rentrent ensemble), au plus proche ; puis au plus petit numéro. Un drone écarté pour un porteur garde la sienne
     (clé `("park",)`).
   - Je garde ma place tant qu'elle est à moi et qu'aucune place libre n'est plus proche de moi d'un pas de grille.
     Sinon je prends la place libre la plus proche.
   - **Échange (glissement).** Garé, si un drone qui rentre, à moins de 80 px, vise une place voisine de la mienne
     et que la mienne est sur son chemin (plus proche de lui de 10 px), je prends sa place avec sa priorité, un poil
     devant ; il voit la sienne prise et prend la plus proche libre : la mienne. Je glisse d'une place, il se gare,
     personne ne traverse un garé.
   - Essayé puis retiré : « la plus loin de moi » pour remplir la zone par le fond. MapDepose01 a deux entrées (nord
     et sud) : les drones traversaient toute la zone en longeant les garés et le centre de secours.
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

`garé`, `échange` (j'ai pris la place voisine d'un drone qui rentre, il prend la mienne), `place perdue` (ma place
était à un autre qui l'avait prise avant, ou une place libre bien plus proche), `place hors zone`.
