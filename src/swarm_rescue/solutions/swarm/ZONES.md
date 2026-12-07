# Zones spéciales (sans communication, mortelles) : ce qui est fait, ce qui reste

Écrit le 2026-11-24, complété jusqu'au 2026-12-01 (entrées et sorties des zones sans radio), revu le 2026-12-07 (les
noms cités existent dans le code ; les méthodes `brain._x` sont dans `brain_zones.py`). Résultats les plus récents par
zone (une graine) : `docs/serie_e9db78b_2026-12-04.md` (F01 sans radio, F02 zone mortelle, F03 sans GPS, M02 toutes zones).
Analyse sans vidéo : `python perf/zone_events.py <log>` (morts, suspects, vérifications, zones provisoires, fausses
alertes) ; parties : `perf/record_debug.py` (`--zones NO_COM_ZONE NO_GPS_ZONE KILL_ZONE`).

## Ce que montrent les cartes du dépôt
- Zone sans communication : grande (400 x 250 à 765 x 1075 px), traversable et explorable. La radio est coupée, PAS
  les capteurs. Le simulateur dit au drone si SON émetteur est coupé (`SensorFrame.comm_ok`).
- Zone mortelle : petite (90 x 80 à 120 x 110 px), souvent un tronçon qui ferme un couloir. Le drone tué se tait,
  GLISSE sur sa lancée (jusqu'à ~100 px) puis reste sur place : l'épave est VISIBLE au sémantique et bloque, mais le
  simulateur la compte vivante (santé non nulle ; `perf/record_debug.py` compte les vrais morts : `is_dead`).

## Fait
### Zone sans communication
| quoi | où | détail |
|---|---|---|
| passage d'entrée / sortie orienté | `brain_zones._nocom_watch`, `AgentState.gates`, `world.gate_mem` | radio perdue : ma dernière position avec radio, orientée dans mon sens de marche (trop peu bougé : direction de ma route) ; radio retrouvée : passage de sortie (orienté vers l'intérieur) ; un passage connu à moins de 30 px est réutilisé. Mémoire fusionnée, republiée en entier |
| entrées, zones, comptage | `zones.py` | entrée = passages de proche en proche (30 px) ; région d'une entrée = bulle après chaque passage + rectangle derrière la ligne (20 px devant, 300 derrière, ligne + 40 px de large) ; zone = entrées reliées par un lien (entré par l'une, ressorti par l'autre) ; dedans / en route ; plafond `nocom_cap` |
| demi-tour sur une zone nouvelle | `brain_zones._nocom_watch` / `_control` (`_probe` "out") | hors de la région d'une entrée connue et hors du prolongement de sa ligne (`zones.on_line` : même orientation, 150 px le long ; les soupçons ne comptent pas) : je ressors jusqu'à retrouver la radio (`nocom_probe_max` pas au plus) |
| transmettre l'entrée | `_probe` "tell" | radio retrouvée mais personne à portée : route de la base (là où l'essaim passe) jusqu'à en entendre un, 300 pas au plus (avant : dernier point connu d'un voisin, souvent parti : 300 pas d'attente devant l'entrée sur M02) |
| ne pas s'y ruer | `tasks.build` (`nocom_cap`) | au plus 5 drones dedans ou en route ; au-delà, ses cibles (dans la région d'une entrée) ne sont plus proposées (sauf à ceux déjà dedans). Plus de surcoût devant une entrée (retiré le 01/12) |
| debug | `debug_view.py`, journal `zone_why` (passage, lien, demi-tour, zones sans radio), `perf/zone_trace.py` | flèches jaunes (vers l'intérieur) ; chronologie et état des zones à un pas donné, avec dessin |

### Coupures et zones mortelles
| quoi | où | détail |
|---|---|---|
| suspect (coupure vue de l'extérieur) | `brain._watch_silences`, `AgentState.suspects` | voisin entendu, < 200 px, en marche, qui se tait (moi avec la radio), hors de la région d'une entrée sans radio connue ; diffusé ; levé s'il reparle |
| vérification | `tasks.build` (tâche `("v", o)`), `verify_delay`, `verify_bonus`, `verify_back` | après 30 pas de silence (plus qu'un demi-tour), priorité d'un blessé : UN drone proche va voir depuis l'extérieur, d'un poste hors du disque `kill_radius` autour du point de coupure |
| épave | `brain._detect_kills` (à chaque pas), `_still` | drone vu, que personne n'annonce, alors qu'il MANQUE quelqu'un (un muet a pu y aller) ; immobile = moyenne des 10 dernières positions = moyenne des 10 premières à 10 px (le bruit de piste est centré, un porteur lent dérive) ; pas cherchée dans une zone sans radio connue |
| prudence immédiate | `_control` (`_unclaimed`) | je me dirige vers un tel drone : vitesse selon la distance (pleine à 150 px, ~0,15 à 80 px) |
| témoin qui regarde | `_watch_until` | épave immobile 20 pas en vue : je m'arrête jusqu'à confirmation (`kill_confirm`) |
| zone provisoire | `AgentState.wrecks`, `pathing.disc_mask` | épave possible (20 pas) ou suspect : GRAND CERCLE `kill_radius` (murs ignorés), diffusé tout de suite |
| zone confirmée | `pathing.kill_mask`, `AgentState.kills` | « goutte d'eau » depuis l'épave : case à case (4 voisins), arrêtée par les murs (épaissis) et par les endroits où un drone VIVANT est passé (positions, traces), rayon `kill_radius` ; rattachée au drone tu dont la marche y mène, sinon par atteignabilité, sinon sans propriétaire |
| évitement | `PlanGrid` (`world.kill_mask`), `_route_blocked`, `_control` | routes interdites ; zone à 40-60 px devant : vitesse x0,4 ; à 20 px : recul ; drone dans une zone interdite : alentours (40 px) ouverts pour en sortir |
| debug | `debug_view.py` | orange = provisoire, rouge = confirmée (masques réellement utilisés), croix = mort détecté, trait orange = suspect |

### Mesures (graine 7)
- MapFinal_2025_26_02 toutes zones, 900 pas : 3 morts au même endroit -> 1, zone confirmée 92 pas après, 0 fausse
  alerte, vitesse d'exploration inchangée (3,8 px/pas).
- MapMedium02NoComWest (radio coupée sauf la bande de la base) : 6/6, 0 fausse zone (une version intermédiaire prenait
  les drones vivants dans la zone pour des épaves : 3/6).

- MapMedium02 toutes zones, graine 7, 1200 pas (2026-12-01, entrées / sorties, e242ed2, contre 8ce081d) : score 52,86
  contre 49,9 ; 1 mort contre 2 (le vérificateur ne meurt plus : poste hors du disque kill_radius) ; exploration 99,3
  contre 95,0 ; 1 contact contre 3 ; santé ramenée 40,0 contre 29,5. Tous les drones vivants finissent avec les mêmes
  zones sans radio (2 zones, 5 entrées, 8 liens) et la même zone mortelle (416-419 cases). Une seule graine : à
  confirmer. Dossier `debug_export/entrees_nocom_2026-12-01` ; `perf/zone_trace.py` pour tout relire.
- MapMedium02 toutes zones, graine 7, partie COMPLÈTE (vidéo de debug) : après correction (demi-tour seulement hors du
  prolongement de la ligne d'une entrée connue, « tell » vers la base, comptage sans états de plus de 600 pas,
  kill_radius 110 -> 75) : 94,9, 6/6 sauvés au pas 1338, fin au pas 1801, 1 mort, 7 contacts, 1 seul demi-tour (transmis
  aussitôt). Avant correction : 94,24 (demi-tours sur une limite déjà connue, « tell » de 140 et 300 pas devant
  l'entrée) ; nuit du 01/12 (suivi précis) : 94,42. Zone rouge : 192 cases contre 350, la même chez tous.

## À faire
1. Intention annoncée AVANT d'entrer dans une zone sans radio connue (tâche, retour prévu, point de sortie) : les
   voisins savent qu'il va se taire et quand le revoir ; `_watch_silences` / la vérification en tiennent compte.
2. Zone mortelle dans la région d'une entrée sans radio connue (300 px derrière la ligne) : non détectée (épave pas cherchée là). Plus loin dedans : un drone vivant garé, vu depuis dehors, peut encore être pris pour une épave. Piste : immobilité très
   longue, ou témoin sans radio.
2 bis. Épave attribuée à un drone vivant : M02 complète v2, D8 attribue l'épave de D2 à D0 (vivant, hors de portée de
   D8 depuis un moment : « muet dont la marche y mène »). La zone est juste (doublon fusionné), mais tout l'essaim croit D0
   mort. Piste : n'attribuer qu'à un drone dont le silence a commencé près de l'épave (soupçon), sinon sans propriétaire.
3. Un explorateur seul meurt sans témoin (D5 sur MapFinal_2025_26_02). Les suiveurs ont été retirés (02/12) ; le
   maximum possible suppose de toute façon un drone perdu par zone mortelle (`docs/serie_e9db78b_2026-12-04.md`, § 5).
4. MapMedium02NoComWest reste lente (dernier sauvetage ~2400 pas) : chocs et évitement sans radio.
5. ~~Partie entière MapFinal_2025_26_02~~ : faite (série e9db78b : 85,22 sur 85,50 possibles, 19/20, 1 mort dans la
   zone mortelle, 5 points de vie perdus).
6. Santé dans la zone sans radio de F01 : 15 des 23 points de vie perdus dans le couloir de droite (série e9db78b,
   § 7.1) ; à analyser avant de décider d'un sens de passage.

## Ce qu'on ne fait pas
Pas de « communication » détournée par le mouvement (débit ~1 bit / 5-10 pas, fragile, coûte la mission) ; la présence
VUE (`tracker.py`) suffit pour l'évitement et pour savoir qu'un voisin silencieux est vivant.
