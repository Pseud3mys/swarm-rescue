# Laisser passer les porteurs à la base (routes annoncées, couloir de livraison)

Code : `src/swarm_rescue/solutions/agent_slam/routes.py`, branché dans `body.py` (`_announce_route`, `_heard_route`,
`go_home`, `_park_drive`). Tests : `tests/agent_slam/test_routes.py`. Audit d'origine :
`audits/audit_bouchons_etats_gris_2026-12-17.md`, § 3 (dans les fichiers du projet).

**Portée volontairement limitée à la base.** La radio de route ne sert qu'aux garés de la zone de retour. Les
bouchons ailleurs (couloirs, face à face) restent gérés sans radio par `avoid.py`.

## Ce qui est fait

1. **Annonce.** Un porteur publie, tous les 8 pas, le début de sa route (520 px au plus, un point tous les 40 px) :
   flux `etat`, clé `("route",)`, durée de vie 40 pas. Une annonce vide (`None`) l'efface quand il ne porte plus.
   Coût radio : une quinzaine de points par porteur, tous les 8 pas.
2. **Écart unique.** Les places de parking restent l'affectation globale 1-à-1 de `Body.go_home` (même calcul chez tous).
   On lui ajoute seulement un **surcoût par place** (`DeliveryRoutes.penalty`) : 1500 pour une place à moins de 52 px d'une
   route annoncée. L'affectation minimise le déplacement total : seuls les garés dont la place est sur la route bougent,
   chacun vers la place libre la plus proche, **et restent là** ensuite (sa place n'est plus sur aucune route, plus rien ne
   le ramène : contrairement à `swarm/`, pas de retour, donc un seul déplacement). Déplacement tout droit, à 2 px/pas
   au plus (`SHIFT_V`), jamais vers une place occupée (l'affectation est 1-à-1 et les places sont à 45 px).
   Journal : événement `écart porteur` (place sur la route) ou `garé déplacé` (autre raison).
3. **Couloir de livraison, sans radio.** Les routes entendues, aux abords de la zone de retour (boîte des places de départ
   + 60 px), sont gardées en cases de 20 px : c'est le couloir où les porteurs passent vraiment. Il coûte 140 aux places
   **neuves** (un drone déjà posé à moins de 20 px de sa place n'est pas déplacé pour ça : un déplacement pour rien).
   Tant qu'aucune route n'a été entendue : bande a priori du centre de secours au milieu de la zone.

Les places restent toutes dans la liste, identique chez tous : seul le coût diffère, une divergence entre deux drones ne
produit donc jamais deux affectations incompatibles dues à des listes décalées.

## Mesure (F02, graine 7, cerveau `enchere`, sans zones)

| | pas « porteur ralenti, autre drone à moins de 70 px » aux abords de la zone | dernier sauvetage | pv perdus |
|---|---:|---:|---:|
| avant (`main` 28d8553) | 754 sur 3 310 pas porteur | 4981 | 0 |
| après | 167 sur 2 373 pas porteur | 4455 | 0 |

Les parties divergent vite (chaotique) : une seule graine, tendance seulement. M02 graines 7 et 11 : aucune perte de pv
liée au parking (les 1-2 pv perdus le sont avant le pas 320, en exploration).

## Limites connues

- Un même garé peut être déplacé plusieurs fois s'il y a plusieurs porteurs par des routes différentes (F02 : 3 fois pour
  les plus touchés, 15 écarts pour 19 dépôts).
- Le couloir appris n'est pas partagé par radio (chacun apprend ce qu'il entend) ; l'a priori est une simple bande.
- Déplacement tout droit : on compte sur la sécurité lidar (`secure_default`) pour un mur ou un autre drone ; si le
  garé n'avance plus (`PARK_STALL`), il reste là où il est (règle existante).
