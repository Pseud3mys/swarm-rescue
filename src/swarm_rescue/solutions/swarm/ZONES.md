# Zones spéciales : plan de mise en œuvre (no-com, mortelle)

État au 2026-11-23. Code d'essai : `kill_detect` (désactivé par défaut, cf. `perf/batch.py`).

## Ce que montrent les cartes du dépôt
- Zone sans communication : grande (400 x 250 à 765 x 1075 px), traversable et explorable ; sur MapFinal_2023_24_01
  elle couvre toute la moitié ouest (les derniers blessés). La radio est coupée, PAS les capteurs.
- Zone mortelle : petite (90 x 80 à 120 x 110 px), souvent un tronçon qui ferme un couloir ; le drone est détruit.
- Le simulateur dit au drone si SON émetteur est coupé (`communicator_is_disabled()` -> `SensorFrame.comm_ok`).

## Objet de base : point d'entrée orienté (`gate`)
(position sur la limite, direction vers l'intérieur, sorte no-com / mortelle, statut confirmé / probable, observateur).
Une zone no-com en accumule plusieurs (entrées / sorties observées) ; une zone mortelle en a un, probable, avec une
profondeur par défaut (~120 px) dans la direction indiquée. Diffusion : champ `gates` de l'état publié (comme `kills`).

## Briques déjà en place
| besoin | brique |
|---|---|
| ma radio est coupée | `SensorFrame.comm_ok` |
| un voisin silencieux est vivant | `tracker.py` (sémantique + lidar, position et vitesse) |
| diffuser | `AgentState` (`task`, `bid`, `trail`, `kills`) + gossip |
| éviter / pénaliser dans les routes | `world.blocked_discs` lu par `PlanGrid` |
| reprendre sa tâche après un détour | `_task_list` (mode tasks) + engagement |
| tests | MapMedium02 toutes zones, `MapMedium02NoCom` (perf/test_maps.py), MapFinal_2025_26_02 toutes zones |

## À faire, dans l'ordre
1. Historique court de MA pose (file) : point d'entrée = dernière pose radio OK, direction = sens de marche.
2. Champ `gates` dans `AgentState` + fusion à la réception (comme `kills`).
3. Champ d'intention dans `AgentState` : (tâche, pas de retour prévu, point de sortie).
4. `brain.py` : radio coupée dans une zone INCONNUE -> demi-tour jusqu'à la retrouver -> publier l'entrée et
   l'intention -> reprendre la tâche ; zone CONNUE -> publier l'intention avant d'entrer ; radio revenue -> point de sortie.
5. `kill_detect` tient compte des intentions : silencieux avec échéance non dépassée = pas suspect.
6. Debug : flèches des points d'entrée (couleur par sorte).
7. Mesures : détruits, morts répétées au même endroit, délai avant que la zone soit connue de tous, santé, sauvetages
   (MapMedium02 toutes zones pour les essais courts, MapFinal_2025_26_02 pour les longs).

## Ce qu'on ne fait pas
Pas de « communication » détournée par le mouvement (débit ~1 bit / 5-10 pas, fragile, coûte la mission) ; la présence
VUE (tracker) suffit pour l'évitement et pour savoir qu'un voisin silencieux est vivant.
