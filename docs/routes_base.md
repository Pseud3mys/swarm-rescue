# Laisser passer les porteurs à la base (routes annoncées, écart dynamique des garés)

Code : `src/swarm_rescue/solutions/agent_slam/routes.py`, branché dans `body.py` (`_announce_route`, `_heard_route`,
`_heard_park`, `_yield_check`, `_park_drive`, `go_home`). Tests : `tests/agent_slam/test_routes.py`.

**Portée volontairement limitée à la base.** La radio de route ne sert qu'aux drones arrêtés près de la zone de retour
(garés, ou idle). Les bouchons ailleurs (couloirs, face à face) restent gérés sans radio par `avoid.py`.

## Historique

La première version (branche l7qhz3, fusionnée sur main en `f4ae4f2`) mettait un surcoût sur les places de parking :
places sur une route annoncée, couloir de livraison appris, et une bande a priori du centre de secours au milieu de la
zone. Sur M02 cette bande couvrait 10 places sur 12, et le surcoût dépendait de l'état de chaque drone : les affectations
divergeaient d'un drone à l'autre, un arrivant tardif était envoyé au fond et restait bloqué dehors (~2 points par partie).
Audit : `audits/audit_4_branches_2026-12-17.md` (fichiers du projet). **Tout ça est retiré** : pas de couloir réservé,
pas de surcoût sur les places.

## Ce qui est fait

1. **Places de parking d'origine.** `Body.go_home` est revenu à l'affectation d'avant l7qhz3 (globale 1-à-1, coût
   `d**1.15`, léger biais vers le fond, la même chez tous). Les routes n'y entrent pas. Deux ajouts seulement :
   - un garé garde sa place tant qu'une route est annoncée (pas de réaffectation pendant un passage) ;
   - un drone écarté compte, chez les autres, à sa place (annoncée, clé `("park",)`), pas là où il attend : personne ne
     la prend pendant qu'il est dehors.
2. **Annonce.** Un porteur publie, tous les 8 pas, le début de sa route (520 px au plus, un point tous les 40 px) :
   flux `etat`, clé `("route",)`, durée de vie 40 pas. Une annonce vide (`None`) l'efface quand il ne porte plus.
3. **Écart dynamique, plan commun** (`routes.yield_plan`, appelé tous les 4 pas par `Body._yield_check`). Quand un
   drone arrêté à la base est dans le couloir d'un porteur (à moins de 44 px de sa route, à moins de 260 px devant lui
   le long de la route), tous les drones arrêtés près de la base calculent le même plan :
   - affectation 1-à-1 de chaque drone arrêté à un point de la grille des places prolongée de 140 px
     (`spot_lattice`) : deux drones ne visent jamais le même point ;
   - rester ne coûte rien, bouger coûte 30 + la distance : peu de drones bougent, chacun peu. Si la place d'à côté
     est prise, son occupant se décale d'une place (déplacements parallèles) au lieu d'être traversé ;
   - interdit : rester dans un couloir, traverser une route (on reste de son côté), un point ou un trajet tout droit
     qui touche un mur ou un drone qui reste, un point à moins de 80 px du centre de secours. Sortir de la boîte des
     places de départ coûte 40 de plus ;
   - le drone va à son point tout droit à 2,5 px/pas au plus, et y reste tant qu'une route passe à moins de 94 px
     de sa place. 10 pas après, il revient à sa place, tout droit, par le même chemin.
   Journal : `écart porteur`, `retour place`, `écart impossible` (gênant sans point possible : il reste),
   `écart abandonné` (le cerveau lui a donné une tâche pendant l'écart).
4. **Banc.** L'arrêt anticipé de `swarm_bench.py` ne compte plus comme garé un drone en écart ou en retour d'écart.

## Limites connues

- Le plan dépend des positions vues par chacun (radio jusqu'à 60 pas, balises 15) : deux vues un peu différentes donnent
  en général le même plan (grille fixe, test `test_yield_plan_is_the_same_for_slightly_different_views`), mais pas
  toujours. Chacun n'exécute que sa ligne ; la sécurité lidar reste là.
- Plusieurs porteurs qui se suivent gardent les garés dehors tout le temps du passage (une route encore annoncée).
- Seuls les porteurs sont annoncés : un drone qui repart de la base à vide passe par l'évitement ordinaire.
