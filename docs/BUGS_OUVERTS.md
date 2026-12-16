# Bugs ouverts et chantiers en cours — `agent_slam` (2026-12-14)

État du socle `src/swarm_rescue/solutions/agent_slam/` après le passage en couche de couverture native (`cov_cls` + `cov_t` à 6 px sur `Grid`/`Submap`/`Slam`).

## 1. Bugs ouverts / points à surveiller

### A. Zones spéciales (`zones.py`, `world.py`)
- **2026-12-16 : étape 5 du plan d'unification faite, adaptée** (`docs/AUDIT_UNIFICATION_AGENT_SLAM.md`, § 5) : `NoComModel`
  (lobe derrière les passages + cellules 24 px « sans radio » lues dans la sémantique), `Suspect` / `Wreck`, capsules
  hors de `wrecks`, plus d'orange en NoComZone connue, plus d'effacement d'épave près d'une entrée, `ALIVE_NOGPS_R`
  dans `alive_ahead`, hystérésis 30/25, silence jugé une fois. En plus, vus dans les journaux M02 graine 11 (déjà sur
  `main`) : « vu immobile » comptait le temps hors de vue (rouges sur des drones vivants immobiles depuis 12 à 40 pas)
  -> remise à zéro après `SEEN_GAP = 20` pas hors de vue ; `NOCOM_CONFIRM` 150 -> 400 pas (drones vivants coincés
  « home » 157 à 192 pas) ; un drone idle (ou garé sans but) sans radio repart vers son dernier point avec radio
  (`Body._leave_nocom`). Tests : `tests/agent_slam/test_zones.py`. Reste : `zcell` partagé (étape 4) et `COV_BODY`
  (après l'étape 3, choix d'Alexandre) ; soupçon orange qui dure quand le drone tu est entré par une porte que
  l'observateur ne connaît pas encore (M02 graine 7, D7 au sud-ouest) ; porteur très lent dans la zone NoCom + NoGPS
  de M02 (graine 11, 800 pas pour sortir, aussi sur `main`).
- **Validation complète sur `MapFinal_2025_26_03` (`NO_GPS_ZONE`)** : le correctif `ALIVE_NOGPS_R = 95 px` + vérification d'atteignabilité dans `_unexplained_mute` + condition `alert` pour les disques orange en zone comm a été validé par tests unitaires et sur `MapMedium02`, mais **pas encore rejoué en intégralité sur `F03`** (où 6 fausses épaves avaient piégé D2/D5 en salle sud-est sur `0c55c02`).
- **Disques orange / rouges vs couche `cov_cls` (`COV_BODY`)** : un disque provisoire (orange) ou une suspicion dans une case déjà traversée physiquement par un drone vivant (`cov_cls == COV_BODY` et `cov_t` récent) pourrait être levé automatiquement via la nouvelle couche carte (à brancher proprement sans masquer une vraie `KillZone`).
- **Rebond `NoComZone` (`nocom_bounce`)** : le premier drone qui entre dans une `NoComZone` inconnue ressort prévenir l'essaim ; la suite (garder un guetteur / limiter le nombre de drones qui entrent simultanément et relayer qui fait quoi) n'est pas encore implémentée.
- **Drone isolé en `NoComZone` (`m02_cov`)** : sur `MapMedium02` (`m02_cov`), `D3` est resté ~800 pas (`t=1400..2200`) sans radio à tenter d'atteindre une frontière en `(-241, -120)` avant de se débloquer et rentrer (sans impact sur le score officiel **95,13**, 6/6 au pas 1385, mais retarde l'arrêt anticipé). À analyser via `m02_cov.bb.jsonl.gz`.

### A bis. Blessés (`tracks.py`, `world.py`, `body.py`, `handling.py`)
- **2026-12-16 : étape 6 du plan d'unification faite** (`docs/AUDIT_UNIFICATION_AGENT_SLAM.md`, § 4.3) : au sol un
  blessé est `Present` (`("w_pres", id)`, `Item.t` = pas vu, pistes confirmées `n >= KEEP_N` ou posées : `tag`) ou
  `Absent` (`("w_abs", gx, gy, dur)`, `taken` / `empty_far` / `empty_site`) ; porté, il n'est plus une piste (Hand le
  garde, le remet au sol à la pose avec `tag = "relais" / "mur"`, ou sans tag s'il tombe). Supprimés : états
  `libre/tenu/pris/pose/sauve/oublie`, canal `vide`, `_an`, `_saved`, `_free_pos`, `posed_at`, `held/saved/posed`.
  Un seul point d'entrée `World._absent` (miens + reçus) : Present annulés purgés, mes pistes retirées
  (`Body._on_absent`, remplace `_heard_taken`). `world.wounded(tracks, t)` pur et en cache. Écarts au plan, voulus :
  annulation stricte `t_p < t_a` (un blessé vu au pas même de l'Absent est un voisin) ; rayons `taken` 40 px (= GATE de
  fusion), `taken` vu chez un autre 25 px, `empty_far` 30 px, `empty_site` 50 px ; l'effacement « vu porté » garde la
  piste la plus proche à < 35 px qui n'a pas été revue libre ce pas (pas seulement les perdues : à la saisie, la piste
  de l'observateur est encore active) ; une piste publiée qui disparaît chez son auteur (saisie, annulée, fondue) est
  aussi retirée sous sa clé (`w_pres` -> None) : sans GPS, l'Absent spatial converti dans un repère qui a dérivé peut
  tomber loin du Present reçu plus tôt. En plus : une piste de blessé n'est plus recalée au lidar sur l'amas d'un drone
  reconnu ce pas (M02 graine 11 : la piste glissait sur le porteur et republiait le blessé après sa saisie).
  Tests : `tests/agent_slam/test_wounded_model.py`. Validation M02 5 graines : voir `docs/replays_2026-12-16/README.md`.
- **Fantôme qui dure tant que le porteur est seul** (M02 graine 7) : un porteur sans voisin radio garde son Absent
  « taken » ; un Present relayé avant (par un drone passé près de lui) circule seul jusqu'à son retour (~300 pas) ->
  une visée imaginaire. Même cas sur F03 graine 7 (porteur seul 900 pas, 5 drones visent le blessé déjà pris en fin
  de partie). Limite radio, pas du modèle.

### B. Exploration & couverture (`gridmap.py`, `slam.py`, `frontiers.py`, `isolated.py`)
- **Simplification de `isolated.py` et `wall_seen` grâce à `cov_cls` / `cov_t`** : la couche native (`0=non vu`, `1=lidar`, `2=sémantique <= 185 px`, `3=corps traversé <= 24 px`, + `cov_t` dernier pas) est désormais calculée dans `Grid.insert`, transmise avec chaque sous-carte (`SlamComm`) et fusionnée dans `Slam.render_map`. Prochaines intégrations possibles :
  - ré-exploration périodique des portes susceptibles de s'ouvrir en s'appuyant sur `t - cov_t` (à la place de `wall_seen`) ;
  - recherche ciblée des blessés mobiles perdus dans les zones les plus anciennes (`cov_t`) ;
  - ~~simplification du filtrage des amas isolés douteux (`isolated.py`) dès qu'une case est passée à `COV_SEM`~~ : fait (étape 3 du plan d'unification, `IsolatedFilter.promote`).
- ~~**Correction de pose tardive (fermeture de boucle)**~~ : corrigé (étape 3) : quand une sous-carte bouge, `Slam._update_cov` efface son ancienne boîte (ROI) et y replaque toutes les sources qui la recoupent ; `cov_t` des sous-cartes reçues est daté de `scan_t`, plus de la correction `C_t`. Couverture dérivée du libre 3 px du scan (pooling 2×2 exact) : plus de fuite derrière un mur fin.

### C. Attribution des tâches & cerveau (`brains/enchere.py`, `brains/essaim.py`)
- **Arbitrage sauvetage / exploration et relais (modèle réel)** : `EnchereBrain` est volontairement resté un socle simple (enchères locales avec `W_PRIO = 900`, `WLEASE = 250`, pas de verrou `_homing`). L'intégration du cerveau intelligent issu de `perf/modele/` (répartition entre grandes zones, arbitrages de dépose intermédiaire / relais sur `MapGrande01`) reste à faire sur ce socle propre.
- **Validation longue sur `MapGrande01` (`3400×2200`, 31 blessés)** : le run monitoré sur `be9d9b6` (`docs/replays_2026-12-14/g01_debug.mp4`, `g01.bb.jsonl.gz`) a atteint **2 205 pas** (`65,3 %` explo, `20` visés → `20` saisis → `14` déposés, `0` choc, `0` mort, `16,8 ms/drone/pas`) avant d'être coupé par la limite de temps mural. Un run complet jusqu'à 10 000 pas (avec et sans zones) reste à faire une fois le cerveau multi-zones branché.

### D. Carte `MapFinal_2025_26_02`
- **20e blessé muré dans le centre de secours** (`(-778, 496)`) : problème de la carte elle-même (`19/20` = 100 % des blessés atteignables ; vérifié dans la boîte noire `f02_val2`).

### E. Performance CPU (`perf/slam/`, `agent_slam`)
- **Points chauds restants sur `MapGrande01` (`3400×2200`)** d'après `cProfile` (200 pas, `16,8 ms/drone/pas` en moyenne) :
  1. `route.py:_block` (`dijkstra` intra-bloc sur les blocs de 96 px lors des rafraîchissements) ;
  2. `slam.py:_plaque` (`cv2.warpAffine` sur les sous-cartes pivotées) ;
  3. `gridmap.py:insert` (`cv2.fillPoly` + `polylines` à chaque insertion) ;
  4. `semantic.py:update` (`~65 ms` toutes les 40 itérations par drone, étalé) ;
  5. `tracks.py:update` (suivi lidar+sémantique).
  - *Note simulateur* : sur `MapGrande01`, le coût `paquet max` monte à ~3,2 Mo quand deux groupes se reconnectent après longtemps (débit radio simulé sans perte mais mémoire/copie à surveiller).

### F. Parking en zone de retour (`body.py` : `go_home`, `_home_spots`) — corrigé à l'étape 7 (2026-12-16)
- **Drone « garé » hors de la zone de retour** (`MapMedium02` graine 7 : D8 arrêté à 15 px de sa place de coin, dehors,
  −2 pts). Corrigé : grille de places tenue dans l'emprise des places de départ (plus de marge de 8 px vers l'extérieur),
  « garé » = à moins de 8 px de sa place **et** `is_inside_return_area` vrai (capteur officiel, documenté dans le
  README : c'est exactement ce que compte le score), approche finale directe des 40 derniers px (la route s'arrêtait
  à 25 px), hystérésis 22 px, place hors zone rentrée de 12 px vers le centre, et si le passage est fermé par des garés
  (80 pas sans avance) : garé sur place s'il est déjà dans la zone, sinon droit vers le centre (les garés s'écartent).
- **Partie qui ne s'arrêtait pas** (banc, `--idle-stop`) : des drones garés à 17-19 px de leur place franchissaient le
  seuil de 18 px et relançaient un but de 5 pas, ce qui remettait le compteur d'arrêt à zéro (F01 : +600 pas, F03 :
  +700 pas). Corrigé par ce qui précède. Reste (hors étape 7) : un drone qui explore encore des frontières en zone sans
  radio alors que l'essaim a déjà tout vu (M02 graine 11, D7 de 1100 à 1700), puis rentre très lentement en zone sans
  GPS ni radio (400 pas pour 800 px). Rappel : le simulateur officiel ne s'arrête jamais en avance ; seul le banc le fait.

### G. Dépose bloquée contre le centre de secours — corrigé à l'étape 7 (2026-12-16)
- `3ptknr` seul (b973093), M02 graine 7 : D6 a poussé son blessé contre le bout d'un mur collé au centre de secours de
  1100 à la fin (score 77,57). Causes : « points de surface » du centre faux (points lidar vus dans la direction du
  centre sur un drone ou un blessé devant lui, gardés pour toujours dans `slam.rescue_pts`), et `DEPOSE_STALL` qui
  repassait en « porte » puis redéposait aussitôt sur la même face (boucle). Corrigé : `Hand` émet `drop_blocked`,
  recule 18 pas ; `Body._drop_blocked` bannit la face et sa place 400 pas, efface les points de surface à moins de
  18 px, choisit une autre face (tout est réautorisé après 3 échecs sans autre face). Rejoué : 95,48, blocage levé
  en 39 pas.
