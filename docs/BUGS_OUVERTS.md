# Bugs ouverts et chantiers en cours — `agent_slam` (2026-12-14, revu le 2026-12-16 après les étapes 1 à 7)

> Revu le 2026-12-16 sur `main` @ `a9b7a90` : tests `tests/agent_slam` 81/81, M02 graines 7 et 11 rejouées
> (95,51 et 94,80, identiques à `docs/replays_2026-12-16_etapes6-7/`, boîtes noires relues). Ce qui reste du plan
> d'unification : `docs/AUDIT_UNIFICATION_AGENT_SLAM.md`, § 11. Ce qui reste en comportement : § 2 ci-dessous.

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
  (`Body._leave_nocom`). Tests : `tests/agent_slam/test_zones.py`. Fait depuis : `zcell` partagé (`9417655`) et `COV_BODY`
  branché sur les soupçons seulement (`body_visited`, `since_t = 0` ; pas sur les épaves, décision du 2026-12-16,
  `88f7ab9`). Reste : soupçon orange qui dure quand le drone tu est entré par une porte que
  l'observateur ne connaît pas encore (M02 graine 7, D7 au sud-ouest) ; porteur très lent dans la zone NoCom + NoGPS
  de M02 (graine 11, 800 pas pour sortir, aussi sur `main`).
- **Validation complète sur `MapFinal_2025_26_03` (`NO_GPS_ZONE`)** : le correctif `ALIVE_NOGPS_R = 95 px` + vérification d'atteignabilité dans `_unexplained_mute` + condition `alert` pour les disques orange en zone comm a été validé par tests unitaires et sur `MapMedium02`, mais **pas encore rejoué en intégralité sur `F03`** (où 6 fausses épaves avaient piégé D2/D5 en salle sud-est sur `0c55c02`).
- ~~**Disques orange / rouges vs couche `cov_cls` (`COV_BODY`)**~~ : fait pour les soupçons (`Zones._body_ahead`, test
  `test_zones.py`). Écarté pour les épaves (décision du 2026-12-16) : `cov_t` est le dernier pas vu, pas le pas de la
  traversée, et lèverait à tort une vraie épave regardée par un témoin (en tête de `zones.py`).
- **Orange possible en zone sans radio connue mais pas encore parcourue** (soupçon en relisant, certitude moyenne,
  pas vu en partie) : `w.inside` n'est vrai que dans le lobe de 240 × 160 px derrière un passage ou près d'une cellule
  `zcell`. M02 (414 × 254) dépasse le lobe : un collègue arrêté dans une partie jamais parcourue reprend la branche
  `NOCOM_PRUD` de `_discs`. À faire : un test avec la zone à moitié en cellules, puis chercher le cas dans une boîte
  noire M02 avant de changer le lobe.
- **Rebond `NoComZone` (`nocom_bounce`)** : le premier drone qui entre dans une `NoComZone` inconnue ressort prévenir l'essaim ; la suite (garder un guetteur / limiter le nombre de drones qui entrent simultanément et relayer qui fait quoi) n'est pas encore implémentée.
- **Drone isolé en `NoComZone` (`m02_cov`)** : sur `MapMedium02` (`m02_cov`), `D3` est resté ~800 pas (`t=1400..2200`) sans radio à tenter d'atteindre une frontière en `(-241, -120)` avant de se débloquer et rentrer (sans impact sur le score officiel **95,13**, 6/6 au pas 1385, mais retarde l'arrêt anticipé). Toujours là sur `main` @ `a9b7a90` : voir § 2, point 1.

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
  **Visées fantômes, analyse du 17/12 (F02, 21 sur une partie) : l'approche finale n'est pas en cause**, les annonces
  sont à jour mais de trois sortes. (1) Le blessé MOBILE (~1 px/pas) vu il y a 300 à 1800 pas : sa place est une rumeur,
  et chaque drone sans mission y allait (priorité W_PRIO pleine, souvent dans le couloir des porteurs) ; corrigé :
  `EnchereBrain.priority`, la priorité décroît de `STALE_FROM` = 150 à `STALE_TO` = 500 pas après la dernière vue.
  (2) L'ancienne annonce d'un mobile qui a marché restait à côté de la fraîche (fusion à GATE = 40 px seulement) ;
  corrigé : `world._merge_gate`, deux annonces de mobile fusionnent jusqu'à 40 + 1 px x écart de pas (au plus 100) ;
  lecture seule, rien n'est perdu : si le blessé frais est saisi, l'autre revient seul. (3) Absent « taken » raté de
  0,3 px (annonce d'un autre à 40,3 px, R_TAKE = 40) ; corrigé : R_TAKE = 1,5 x GATE. Reste : l'Absent d'un porteur qui
  repart loin n'arrive aux autres que 250 à 550 pas plus tard (radio par rencontres), soit la limite ci-dessus.
  Mesure F02 graine 7 : visées imaginaires 24 -> 15, 2 210 -> 1 680 pas x drone.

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
- **Revérifié le 2026-12-16** (`main` @ `a9b7a90`, M02 graines 7 et 11) : santé rendue 90,0 % et 89,8 %, soit les 9
  drones vivants comptés dans la zone de retour, aucun garé dehors. Les deux « reste » sont toujours là : § 2.

### G. Dépose bloquée contre le centre de secours — corrigé à l'étape 7 (2026-12-16)
- `3ptknr` seul (b973093), M02 graine 7 : D6 a poussé son blessé contre le bout d'un mur collé au centre de secours de
  1100 à la fin (score 77,57). Causes : « points de surface » du centre faux (points lidar vus dans la direction du
  centre sur un drone ou un blessé devant lui, gardés pour toujours dans `slam.rescue_pts`), et `DEPOSE_STALL` qui
  repassait en « porte » puis redéposait aussitôt sur la même face (boucle). Corrigé : `Hand` émet `drop_blocked`,
  recule 18 pas ; `Body._drop_blocked` bannit la face et sa place 400 pas, efface les points de surface à moins de
  18 px, choisit une autre face (tout est réautorisé après 3 échecs sans autre face). Rejoué : 95,48, blocage levé
  en 39 pas.
- **Revérifié le 2026-12-16** (`main` @ `a9b7a90`, M02 graine 7) : 95,51, 6/6, dernier sauvetage au pas 1246, aucun
  `drop_blocked` dans la boîte noire (le blocage ne se produit même plus).
- **Fin de l'étape 7** : les deux mécanismes (place atteinte sans voir le centre dans `Body`, face poussée sans avancer
  dans `Hand`) sont une seule règle, `Hand._ban_face` (même durée, comptés ensemble, points de surface effacés
  seulement si l'on a poussé contre).

### H. Bouchon « cas D3 » (porteur et drone à vide face à face) — corrigé (règle C, `b973093`)
- Un drone à vide en E (face à face) ou S (couloir) contre un porteur s'écarte de côté hors de sa file au lieu de
  reculer devant lui. Tests : `test_nav_fixes.py` (`test_yield_to_carrier_steps_aside_not_back`,
  `test_lane_conflict_with_carrier_steps_aside_at_mouth`). Revérifié le 2026-12-16 sur M02 : graine 7, 0 E, 0 F, 7 S ;
  graine 11, 2 E, 0 F, 6 S ; 0 choc entre drones (un seul choc, contre un mur). `MapBouchon01` (90,73 après la
  fusion 1-5, aucune paire à moins de 30 px) n'a pas été rejoué après les étapes 6-7.

### H bis. Bouchons porteur contre drones à vide, sans radio (2026-12-17) : diagnostic, et ce qui est branché

Audit de départ : `audits/audit_bouchons_etats_gris_2026-12-17.md` § 1 (F02, « coude » vers `(-250, -420)`).
Mesure à garder : `python perf/slam/porteurs_lents.py PARTIE.bb.jsonl.gz` (part des pas de porteur qui avancent de
moins de 0,8 px/pas, chocs) ; trace des règles sur un drone : `SLAM_TRACE=drone:pas0:pas1` (`avoid.TRACE`).

**Ce que la boîte noire montre (mesuré, F02 graine 7 et M02 graines 1, 2, 7).**
- Le « coude » de F02 n'est pas un couloir : c'est une zone ouverte d'environ 150 px près d'une porte entre deux
  blocs de murs, où deux flux se croisent (porteurs vers le centre de secours, drones à vide en `explore` vers
  les frontières de l'autre côté). Six à sept drones y restent 300 à 400 pas ; les commandes changent de signe d'un
  relevé à l'autre.
- La cause directe est **la règle B** (`keep_gap`) : un porteur qui a un drone devant lui dans sa file, à moins de
  ~54 px et plus lent que lui (un drone à vide qui rampe, un idle), reçoit `lim = 0` (trace `SLAM_TRACE` : `want`
  (3, -0,7), vitesse rendue (0, 0), pendant des centaines de pas). Le porteur devant lui, lui-même retenu par les
  drones à vide du coin, fait la file : on voit des convois de porteurs à 0,2-0,4 px/pas. L'idle qui bloque la file
  n'est pas poussé non plus tant que le porteur ne « vient » pas sur lui (`idle_push` lit la vitesse du porteur, qui est
  nulle à cause de B) : chacun attend l'autre.
- Le bruit est énorme : sur la même carte et la même graine, les parties diverges tôt ; la part de pas de porteur
  lents va de 14 % à 25 % (F02 `main`), 2 946 pas lents sur la partie de référence contre 924 à 5 027 dans les
  parties précédentes. Un seul score ne dit rien.

**Essayé, mesuré, et coupé par défaut (`SLAM_ANT=1` les rallume ; tests dans `test_nav_fixes.py`).** Une priorité
unique porteur > en marche > arrêté (ce que les capteurs permettent de lire : `avoid.rank_seen` ; « saisie » et
« explorateur » se ressemblent de l'extérieur sans radio) et quatre façons de la faire respecter :
1. recul immédiat du drone à vide jusqu'à la sortie du passage (S) ou en biais (E) devant tout porteur qui vient en face :
   S passe de 6 à 57-84 déclenchements sur F02, chocs entre drones 1 -> 15 pv, 17 à 18 blessés sauvés sur 19 : **retiré**,
   un long recul devant un porteur est lui-même un bouchon ;
2. écart de côté dans la niche la plus proche (règle C, mais tout de suite : `give_priority`) ;
3. au repos (idle hors zone de retour), niche pour un porteur qui vient, ou arrêté tout près (`rest_step`) ;
4. dans le libre, un drone à vide ne pousse pas sa route à travers un porteur et libère la file d'un porteur qui le rattrape
   (`carrier_field`).
Résultat M02, 5 graines (1, 2, 3, 7, 11), contre `main` @ `28d8553` : 95,36 en moyenne pour `main` ; 94,15 avec 2 à 4
rallumés ; part de pas de porteur lents 16,8 % -> 25,4 % (graine 1 : 17 % -> 50 %). Aucun gain mesuré, donc coupé. Ce
qui reste à comprendre avant de les rallumer : les mouvements supplémentaires ne dégagent pas la file, ils ajoutent des
drones qui bougent dans la même zone (C passe de 7 à 13-46 déclenchements). Les pistes qui paraissent saines :
- couper le trafic inutile à la source (fantômes, voir l'audit § 1 point 3 ; aller-retour `explore` <-> `idle` § 2) :
  dans toutes les parties mesurées, la zone du bouchon est pleine de drones à vide qui n'ont rien d'utile à y faire ;
- une règle B qui connaisse la priorité : un porteur ne devrait pas tomber à `lim = 0` derrière un drone à vide
  (reste en dessous de 1,5 px/pas, comme face à un drone arrêté), et c'est au drone à vide devant lui de libérer la file ;
  à tenter seule, avec les 4 cartes de validation.

**Blessés dans la route (branché).** Les blessés sont retirés du lidar et de la carte (ce ne sont pas des murs) : la route
doit les connaître d'ailleurs. Avant : seules mes pistes vues (`Tracker.wounded`) étaient des obstacles de route ; un
blessé vu par un autre ou que ma piste a perdu de vue n'existait pas pour la route. Maintenant (`Body._route_bodies`) :
- vu par moi : obstacle de route, comme avant ; il ferme un couloir où le corps ne tient pas à côté de lui ;
- connu mais pas vu (annoncé par un autre, ma piste perdue) : un **poids** de route (`RoutePlanner.set_soft`, `HALO_W`,
  `HALO_R`), jamais un mur. Tous en murs, F02 graine 7 : 85,45 -> 78,48 (une visée fantôme ou un blessé parti ferme un
  couloir pour rien, des blessés ne sont plus rejoints) ;
- le coût des routes (`cost_to`, les offres du cerveau) garde son retard d'origine : les blocs sont rafraîchis tous les
  100 pas, un blessé neuf ne ferme donc un couloir pour les offres qu'à ce moment (la route elle-même le voit tout de
  suite : `path()` force le calcul quand un obstacle neuf est sur son chemin). Essayé : tout refaire tout de suite quand
  l'ensemble des corps change : F03 graines 3 et 7, 95,76 -> 94,76 (flush seul) -> 92,13 (avec les poids), derniers
  sauvetages 700 à 2 400 pas plus tard ; retiré. Piste de la cause (non vérifiée) : un blessé voisin d'un autre devient un
  mur pour le coût du second, qui n'est plus joignable avant le sauvetage du premier ;
- la largeur d'un couloir (`avoid.width`, `lane_end`, `lane_conflict`) compte les blessés : un blessé couché dans un couloir
  de 90 px le rend à un seul drone ; le recul S ne le prend pas pour un mur (cul-de-sac) ; `_seg_ok` (écart de côté) non plus.
**Contrôle de la version branchée** (poids + largeur de couloir, règle A coupée), `main` @ `28d8553` entre parenthèses, même
conteneur : M02 graines 1, 2, 3, 7, 11 : moyenne 95,03 (95,36), pas de porteur lents 12 % (17 %) ; F02 graine 7 : 85,49,
dernier sauvetage 5450 (85,45, 6068) ; F03 graine 3 : 95,14 (95,76) ; **F03 graine 7 : 92,84 (95,22), derniers blessés
trouvés 1 600 pas plus tard : non expliqué** (la même baisse apparaissait avec le rafraîchissement immédiat des blocs,
retiré, mais elle reste sans lui sur cette graine ; à rejouer sur d'autres graines avant de conclure que c'est le code
plutôt que la divergence de la partie). Bruit à connaître : environ +-1,2 pt par partie sur M02.
Limites : le poids ne décrit pas la taille réelle de l'encombrement d'un blessé mobile entre deux annonces.

## 2. Reste à faire en comportement (parties trop longues) — relevé le 2026-12-16

Tout vu dans `MapMedium02` graine 11 (`main` @ `a9b7a90`, 94,80, 6/6, dernier sauvetage 1574). L'exploration réelle est
à **100 % dès le pas 1000**, mais la partie ne s'arrête au banc qu'au pas **2300**. Aucun de ces trois points ne
change le score officiel (le simulateur ne s'arrête jamais en avance, et le score compte le dernier sauvetage),
sauf s'ils retardent un sauvetage ou exposent un drone. Les numéros de drone sont ceux de la boîte noire (0 à 9).

1. **Un drone explore encore sans radio alors que tout est vu** (D0, de 1100 à 1700 ; même cas que `m02_cov` D3).
   Dans la zone NoCom + NoGPS, il garde des frontières `(-439, -54)`, `(-403, -162)`, `(-475, 168)` que les autres ont
   déjà vues : sans radio, il ne reçoit pas leurs sous-cartes. Piste : un drone sans radio depuis longtemps
   abandonne une frontière au bout de N pas sans progrès ou quand la frontière est dans une partie que la sémantique
   reçue avant la coupure donne vue (`cov_t`), et sort retrouver la radio (`_leave_nocom` existe déjà pour un drone
   idle : l'étendre à « exploration sans progrès »). À confirmer avec Alexandre : est-ce que la règle doit rester
   « explorer tant qu'il reste une frontière locale » en zone sans radio ?
2. **Témoin inutile sur une épave déjà confirmée** (D0, de 1799 à 1950, 150 pas `WATCH_T` immobile en `(70, 167)`).
   À la sortie de la zone, D0 voit le drone mort (vrai `(-63, 3)`) en `(-66, -4)` comme épave **non confirmée**, alors
   que l'épave confirmée reçue est en `(-53, 28)`, à ~33 px, au-delà de `MATCH_R = 30` (dérive de pose sans GPS). Il
   a donc deux épaves pour un seul mort et devient témoin de la seconde. Piste : avant de devenir témoin (et avant de
   compter une épave nouvelle), rapprocher d'une épave confirmée à moins de ~60 px, ou élargir l'appariement quand le
   drone est sans GPS ou vient de retrouver la radio.
3. **Retour lent sans GPS ni radio** (D0, de 1950 à ~2100 pour rejoindre la zone, et en 1700-1800 de `(-340, -72)` à
   la sortie) ; même cause pour le porteur lent de la graine 11 (D1 en `rescue` de < 1000 à ~1550). Piste : regarder
   dans la boîte noire la vitesse commandée et les replanifications dans la zone NoGPS (pose dérivée → route
   recalculée, ou pilote prudent sans GPS) avant de toucher à quoi que ce soit.

Ce qu'il faut faire concrètement pour chaque point : un test unitaire qui reproduit la décision (frontière gardée
sans radio ; deux épaves à 33 px ; vitesse en zone NoGPS), le correctif, puis M02 graines 7 et 11 avec la boîte noire.

## 2 bis. Validation de la fin de l'étape 7 (2026-12-16)

`MapMedium02`, zones NO_COM, NO_GPS, KILL, `--brain enchere --walltime 100000 --steps 0`, sans shader, `main` @ `6a2cab9`
rejoué dans le même conteneur pour la référence. Tests `tests/agent_slam` : 87/87.

| Graine | `main` | fin étape 7 | Dernier sauvetage (main → étape 7) |
|---:|---:|---:|---|
| 1 | 95,32 | 94,82 | 1316 → 1589 |
| 2 | 96,92 | 96,92 | 1490 → 1490 |
| 3 | 95,11 | 95,11 | 1369 → 1369 |
| 7 | 95,51 | 93,85 | 1246 → 2050 |
| 11 | 94,80 | 94,63 | 1574 → 1661 |
| **moyenne** | **95,53** | **95,07** | |

6/6 partout, une mort (premier drone dans la KillZone), aucune approche coupée ni saisie ratée, aucun « lâché devant le
centre ». Graines 2 et 3 : parties identiques (la saisie part un pas plus tôt, sans rien changer d'autre) : le
comportement est le même. Graines 1, 7, 11 : la partie diverge dès le premier blessé (un pas d'écart à la saisie) et
l'écart vient de deux causes déjà connues, pas du nouveau code : graine 1, le blessé du nord-ouest trouvé au pas 926
au lieu de 403 ; graine 7, deux porteurs dans la zone sans radio et sans GPS qui se gênent dans le même passage vers
`(-330, 180)` de 1000 à 1500 (même cause que le « porteur très lent » du § 1 A). À traiter avec le § 2.

### Audit de la baisse de la graine 7 (93,85 contre 95,51) : vraie cause, corrigée

Rejeu CPU des deux commits (`6a2cab9` et `43147b0`) dans le même conteneur, boîtes noires comparées pas à pas.
- **Ce que change `43147b0` dans cette partie** : rien d'autre que le moment où la saisie est traitée (événement
  `grasped` au pas même, donc `deliver()`, `_drop_point()` et l'Absent « taken » un pas plus tôt) et le cap du porteur
  lu dans `DriveIn.load` (`pivot_off`, égal à `load_off` à l'arrondi près). Preuve : `43147b0` avec la saisie traitée
  un pas plus tard et sans `DriveIn.load` redonne **exactement** `6a2cab9` (95,51, boîte noire identique à chaque pas).
  Ni la règle unique de dépose bloquée (aucun `drop_blocked`), ni l'approche, ni `_on_target`, ni l'enchère ne jouent.
- **Pourquoi un pas d'écart coûte 1,7 point** : la partie diverge au pas 66 et, plus tard, deux porteurs (D0 et D5)
  arrivent ensemble au carrefour `(-325, 170)` de la zone sans radio, nez à nez, leurs blessés presque collés
  (~22 px). Bug ancien de `tracks.py` : quand je porte, un blessé vu porté à moins de `MINE_R = 50` px de moi était
  pris pour le mien et ignoré. Or le mien est **invisible** à mes capteurs (`invisible_when_grasped=True` pour le
  lidar et le sémantique) : ce test ne masquait que le blessé de l'autre porteur. Chacun croyait donc l'autre à vide ;
  la règle E (`must_yield`) dit alors « le porteur passe » des deux côtés : aucun ne cède, ~450 pas de blocage
  (1050-1500), avec quatre drones à vide qui tournent dans le même couloir sans radio. Le même masque gênait déjà D8 et
  D0 vers `(-330, 50)` de 600 à 750 (5 042 détections du blessé d'un autre masquées dans la partie).
- **Correctif** : plus d'exception `MINE_R` ; un blessé vu porté est toujours celui d'un autre (`carried_now`).
  Test `test_carrier_sees_other_carrier_load_even_close` (`tests/agent_slam` 88/88). M02 (mêmes réglages que le
  tableau ci-dessus) : graine 7 **95,30** (dernier sauvetage 2050 -> 1350, E 14 -> 1, 0 choc) ; graines 1, 2, 3, 11 :
  94,82, 96,92, 95,11, 94,63, inchangées ; moyenne **95,36** (étape 7 : 95,07 ; `6a2cab9` : 95,53).
- Reste (déjà connu, § 1 A) : un porteur met encore 700 à 800 pas à traverser la zone sans radio ni GPS, sur les deux
  commits.
