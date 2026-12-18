# agent_slam : plan de la nuit du 2026-12-10

> **Archive (2026-12-18).** Plan de codage de la nuit du 10/12, réalisé ou remplacé (cerveau `enchere`, `handling.py`, trafic `avoid.py`).
> Les messages muraux (§ 2) sont codés mais éteints en production (`Body.read_walls = False`). Point d'entrée : `docs/README.md`.

But : coder dans la base tous les mécanismes d'exécution, pour qu'un cerveau (à terme le « modèle réel »,
`perf/modele/`) se branche dessus. Pas de logique de mission ici : des manœuvres et des faits, appelables.

## Ce qui manque au cerveau (lu dans le code le 2026-12-10)

Le modèle réel V9mf2 décide : explorer une frontière (taille de l'inconnu derrière, profondeur depuis la base),
prendre un blessé, le porter à la base ou le poser à un croisement (avec message), revenir au départ, tenir un poste.
Pour chaque décision, la base doit offrir :

| Il faut | Aujourd'hui | Où ça ira |
|---|---|---|
| blessés connus (fixe / mobile / perdu / tenu) | `brain.py` a sa propre liste, sans les pistes | `tracks.py` -> `nav.wounded()` |
| saisir un blessé, même mobile | approche directe, pince à 70 px | `handling.py` (nouveau) |
| porter : devant ou derrière, quand tourner | blessé devant, demi-tour près du centre (`_turn_load`) | `handling.py` |
| déposer au centre de secours | bloque parfois | `handling.py` |
| poser à un point, collé à un mur (message) | rien | `handling.py`, `wallmsg.py` (repris de `perf/signaux`) |
| lire un blessé collé | rien | `wallmsg.py`, appelé sur les pistes de blessés |
| portage à deux | rien (banc `perf/portage2` seulement) | `handling.py` : aide qui pousse ; porteur qui sent l'aide |
| coût depuis la base (« profondeur ») | coût depuis le drone seulement | `route.py` : second champ, refait rarement |
| zones : sans radio, sans GPS, mortelles | rien (sémantique sait recevoir des bords de zone, pas branchée) | `zones.py` (nouveau), sémantique branchée |
| drones entre eux | rien (drones = impacts lidar) | `motion.py` : évitement à vue, sans radio |
| porte qui s'ouvre (événement) | détecteur faux | `slam.py` |
| radio | rien n'est envoyé | crochets prêts (`heard`, état publié) ; pas le protocole |

## Ordre (chaque point : relire l'agent, planifier en détail, coder, banc, partie, commit)

0. **En cours** : drones vus pas effacés (fait, pas commité) ; blocage du passage 2 sur MapGrillage01 à comprendre ;
   détecteur de porte ouverte à refaire au niveau du scan (un rayon sûr traverse un mur établi).
1. **Manœuvres de blessé** (`handling.py`) : saisir, porter (devant / derrière, tourner à l'arrivée ou en route),
   déposer au centre, poser à un point. Cerveau minimal sur les pistes (`brain.py`). Banc puis parties.
2. **Blessé collé à un mur** : pose rapide et lecture (`wallmsg.py`). Banc avec un cerveau fait pour l'essai.
3. **Zones** (`zones.py`) : coupure de ma radio / GPS -> bords de zone dans la sémantique ; épave vue -> zone
   mortelle dans la route ; crochets radio pour « un voisin s'est tu ». Relecture complète du code ensuite.
4. **Drones entre eux** dans le contrôleur : croisement, sens opposés, sans bouchon, sans radio.
5. **Portage à deux** : déclenché par un appel (le cerveau décidera), sans arrêt pendant la manœuvre.
6. **Calcul** : sans changer le comportement ; tableau de ce qui coûte, et de ce qui grandit avec la carte.

## Détail de chaque étape

Règle de la nuit : ne pas rester bloqué. Si un problème résiste plus d'un essai ou deux, le noter ici et passer au
suivant. Les outils de débogage évoluent avec le code : chaque mécanisme neuf a sa ligne de journal (pas, état, décision)
et, s'il le faut, son dessin dans `perf/slam/video.py`.

### 0. Restes (court)
- Blocage du passage 2 (MapGrillage01) : lanceur sans vidéo, journal de la commande et du but. Si la cause n'est pas
  l'étape 3, commit de l'étape 3 ; sinon correction ou retrait.
- Porte ouverte : à chaque scan, un rayon libre (pas sur un corps) qui traverse franchement une case de mur établie
  (vieille, sûre) compte pour cette case ; un groupe de cases traversées de plus de 30 px -> événement (pas, milieu,
  longueur). Mesure : MapGrillage01, 2 portes, 0 faux.

### 1. Manœuvres de blessé (`handling.py`)
Un objet `Hand` dans la base, appelé par le cerveau : `take(track)`, `deliver(point | "secours")`,
`drop_at(point, normale=None)`. Il rend une commande (vitesse voulue, rotation, pince) et un état
(`approche`, `saisie`, `porte`, `depose`, `fini`, `echec`).
- Saisie : point d'attente à ~60 px sur la droite blessé -> drone, puis glissement lent (≤ 1,6 px/pas) face au
  blessé, pince fermée à 30 px ; blessé mobile : on vise sa position prévue (vitesse de la piste). Échec après
  N pas -> `echec` (le cerveau choisit).
- Le blessé se prend devant (le drone le regarde en le saisissant : levier de 27,7 px dans l'axe).
- Portage, option `carry_side` : « devant » (aucun demi-tour) ou « derriere » (demi-tour). Option `turn` : « arrivee »
  (près du centre) ou « route » (dès que la route est droite sur 80 px, en continuant d'avancer). Le banc compare les
  4 réglages ; le meilleur devient le défaut.
- Dépose au centre : le blessé doit toucher la zone ; finir face au centre, avancer jusqu'au relâchement par le
  simulateur, puis s'écarter. Fin de partie : rentrer dans la zone de retour.
- Pose à un point : arriver, freiner, ouvrir, reculer.
- `brain.py` passe sur les pistes (`tracks.py`) et sur `Hand`. Banc : `perf/slam/hand_bench.py` (cartes de test,
  départ blessé en main ou non, vrais capteurs), puis parties MapBlesse01, MapDepose01.

### 2. Blessé collé (`wallmsg.py`, repris de `perf/signaux/selecteur.py` et `lecteur_local.py`)
- Pose : `Hand.drop_at(..., mur=True)` : regarder 12 pas (`candidats`), choisir le poste stable le plus proche,
  pousser le long de la normale jusqu'au calage, lâcher, reculer ; relire (vérification). Plus rapide que le banc
  (210-310 pas) : pas d'arrêt pour regarder si le poste a déjà été vu en approchant.
- Lecture : sur chaque piste de blessé fixe vue à moins de 120 px, `lire_scan` ; nom retenu à 3 lectures concordantes.
  Rangé dans la piste (`track.msg`).
- Banc : cerveau d'essai (prendre, poser au poste le plus proche, un second drone passe et lit).

### 3. Zones (`zones.py`)
- Entrée / sortie de zone sans radio : ma radio coupée ou revenue (`communicator`) -> bord orienté (dernière position
  avec radio, sens de marche), envoyé à la sémantique (`zone_cross`, `zone_inside`, déjà écrits) ; lien entrée ->
  sortie. Même chose pour le GPS.
- Sémantique branchée dans `Navigator` (tous les 40 pas, blocs changés seulement) : la porte proche du bord devient
  l'entrée ; régions marquées sans radio.
- Épave : drone suivi immobile longtemps (`tracks.py`, catégorie fixe) + crochet `missing(t)` que la couche radio
  remplira (« il manque quelqu'un ») ; sans radio : épave possible seulement. Zone mortelle confirmée -> disque
  interdit dans la route (coût TIGHT), zone provisoire -> prudence (vitesse réduite).
- Coupure vue de l'extérieur : crochet `heard(origine, t, position, vitesse)` ; un voisin entendu qui se tait en
  marche -> soupçon (comme `swarm/brain_zones._watch_silences`). Sans radio, inactif ; testé avec une radio simulée.
- Banc : MapMedium02 avec zones, MapTestSpecialZones. Relecture complète du code ensuite.

### 4. Drones entre eux (contrôleur « ancien »)
- Les pistes de drones donnent position et vitesse. Rencontre prévue (distance minimale sur 30 pas < 40 px) :
  chacun s'écarte vers SA droite (règle commune, sans radio), vitesse réduite si l'écart manque.
- Passage étroit (largeur < 2 corps) : le premier entré passe, l'autre attend à l'entrée, sur le côté.
- Filtre de sécurité : marge plus grande sur un drone qui vient vers moi (vitesse relative).
- Banc : deux drones face à face dans un couloir et dans une pièce, sens opposés et même sens (MapTraffic).

### 5. Portage à deux
- `Hand.assist(track_porteur)` : l'aide suit à 90 px derrière le blessé, reprend par l'arrière sur une ligne droite,
  pousse le long de son levier ; lâche si blocage, choc, demi-tour ; lâche à 75 px du centre.
- Le porteur sent l'aide (vitesse au-dessus de 3,6 px/pas) et vise plus vite. Sans radio.
- Banc : cartes de `perf/portage2/lab.py` avec deux SlamDrone.

### 6. Calcul
Tableau par poste (ms/pas, moyenne et p99) sur 3 cartes, et mémoire selon la taille de la carte ; optimiser sans
changer le comportement (vérifié : mêmes routes, mêmes commandes sur un rejeu).

Règle : aucun fichier de plus de 500 lignes (découper en mixins ou modules).

## Journal

- 22h : blocage du passage 2 : pas avec le contrôleur ancien (p1 4,9 / p2 4,8 px/pas), il venait du mpc de la vidéo.
  Arrêt de 40 pas vers (-133, 236) au pas 1300 sur MapGrillage01 : noté, pas cherché. Étape 3 commitée (8be43ea).
- 22h : porte ouverte au scan : MapGrillage01 porte 2 vue 85 pas après l'ouverture (10 à 26 px), 0 faux ; porte 1
  ouverte avant d'avoir été vue fermée (rien à voir) ; F02 0 faux. Coût 1,4 ms/pas : à alléger (étape 6).
- 22h : `slam.py` coupé en `slam.py` + `map_events.py` + `slam_comm.py`, `semantic.py` en `semantic.py` +
  `semantic_comm.py` + `semantic_cuts.py` ; banc sémantique identique avant / après.
- Étape 1 (`handling.py`, `brain.py`, banc `perf/slam/hand_bench.py`). Dépose : on vise 35 px au-delà de la
  surface vue du centre, vitesse mini 1,2 (sinon toupie au bord). Angle du blessé mesuré à la saisie (le
  sémantique ne le voit plus ensuite) : le cap le met lui, pas le nez, sur la route.
  MapBlesse01 devant : 4/4, dernier dépôt pas 1942 (2002 sans l'angle mesuré), 0 vie perdue ; derrière 1951 ;
  ancien agent 3/4 en 2500. MapDepose01 devant : 9/9, pas 2584, 0 vie perdue. Devant par défaut (choix utilisateur).
  Saisie du côté qui met le blessé dans l'axe de la route (`hand.pick`, tour autour du blessé à vue, détour
  borné) : plus lent (MapBlesse01 2119, MapDepose01 2805) car le drone tourne en avançant ; option, coupée.
  Vidéos : `debug_export/video_nuit_2026-12-10/blesse01_devant.mp4`, `blesse01_derriere.mp4`.
- Pistes à la prise / dépose : la piste du blessé tenu restait au point de saisie (écart médian 419 px au vrai
  blessé porté). Maintenant `Hand` la tient à la place de la charge (`held`, hors obstacles de route), la retire
  quand il est sauvé, la laisse au point de pose ou de chute sinon. Écart 9 à 12 px, 0 obstacle fantôme (banc).
- Étape 2, blessé collé. Règles de `perf/signaux` reprises (`wallmsg.py`), mais lues dans NOTRE CARTE
  (`wallmap.py`, demande utilisateur : « vu la précision de notre carte, en cas réel ») : scan virtuel dans la carte,
  point de vue fixe devant le blessé, normale votée depuis un anneau autour de lui (ne dépend plus d'où passe le
  lecteur), le donneur ne garde qu'un poste qui se relit pareil, pas de « bout » (deux faces trop proches), marge de
  25 px le long du mur. Banc de vérité (`perf/slam/wallmsg_bench.py`, mêmes noms lus dans la vraie carte) :
  MapMedium02 carte 100 % justes (89 postes) contre scan brut 77 % / 22 % illisibles ; MapGrillage01 avant les
  portes 95 % / 0 faux contre scan 73 % / 20 % faux (après les portes la vérité figée ne vaut plus).
  Pose (`handling_wall.py`, `hand.drop_at(point, mur=True)`) : postes cherchés en portant (pas d'arrêt), mise dans
  l'axe en avançant, poussée 1,8 px/pas jusqu'au calage. Banc `perf/slam/wall_bench.py` : 4 poses sur 4 au bon
  nom (vraie carte), blessé à 11-12 px du mur, relu juste par le lecteur (`track.msg`), 85 à 112 pas de la saisie au
  départ, 0 vie perdue. Aucun poste : la main rend la décision au cerveau (sinon blessé posé en plein couloir, vu).
  Coût : `postes_carte` 30-70 ms par appel (tous les 8 pas pendant la recherche), lecture ~10 ms : étape 6.
  Vidéo : `debug_export/video_nuit_2026-12-10/depose01_mur.mp4`.
- Étape 3, zones (`zones.py`, branché dans `brain.py` avec la sémantique tous les 40 pas ; `Frame.comm_ok`).
  Banc `perf/slam/zone_bench.py` (vraies zones) : MapMedium02 radio + GPS, 2 passages de chaque, à 0-17 px du vrai
  bord, sens juste, entrées liées aux sorties, repassages fusionnés, envoyés à la sémantique ; 0 vie perdue.
  Zone mortelle (`--victim` : un 2e drone y meurt) : épave vue, confirmée par le crochet `missing` (radio simulée),
  disque interdit dans la route (`RoutePlanner.set_zones`), témoin vivant. Sans radio : épave POSSIBLE seulement,
  pas d'interdit (un drone garé vivant lui ressemble : vu sur la victime bloquée derrière un mur). Soupçon
  (crochet `heard`) : vérifié sur cas construit (créé au silence, levé quand il reparle) ; pas vu en partie (témoin
  à plus de 200 px à la mort). Coût sémantique : 39 ms par mise à jour (max 89), ~1 ms/pas : étape 6. Avertissement
  numpy « overflow » dans semantic.py:352 (distanceTransform * r) : noté, pas cherché.
  Vidéo : `debug_export/video_nuit_2026-12-10/medium02_zones.mp4`.
- Relecture après l'étape 3 : blessé lâché en route était compté sauvé (piste effacée) -> échec, piste gardée ;
  lecteur de mur borné (nom acquis, blessé hors mur). Commit 5c1592d.
- Étape 4, drones entre eux : `avoid.py` (à droite face à face, derrière = à sa vitesse, côte à côte = s'écarter,
  passage étroit = celui qui n'y est pas attend), `nav.avoid` (DÉSACTIVÉ par défaut). Banc
  `perf/slam/traffic_bench.py` (10 drones, MapBouchon01, sans radio). 750 pas : mieux (contacts 8 contre 14,
  bouchon 131 contre 422). 1500 pas : pire (contacts 415 contre 81, vie perdue 26 contre 7), contacts presque tous
  entre DEUX PORTEURS « rescue » à la sortie du couloir haut (100-250, 50-150). Porteurs exclus de la règle : encore
  pire (1160, collés 679 pas en (100, 50)) : ce blocage porteur-porteur ne vient pas de la règle, il dépend du
  déroulé ; une seule partie ne suffit pas. BLOQUÉ (> 30 min), noté : à reprendre avec plusieurs graines et la
  vidéo de la paire de porteurs (même sens ? demi-tours ? filtre de sécurité ?). Passé à l'étape 5.
- Bug signalé : centre de secours dessiné comme des murs (objet solide vu au lidar). Rayons sur le centre
  (sémantique type 2) retirés de la carte des murs et du recalage, mis à part dans `slam.rescue_pts` ; postes de mur
  à plus de 60 px. MapBlesse01 4/4, dernier dépôt 1908 (1977 avant), 0 vie perdue. Essai « surface du centre =
  obstacle de route » (`RESCUE_SOLID=1`) : le drone ne sort plus de la zone de départ (plus de frontières) : coupé,
  à revoir.
- Idée utilisateur, à faire remonter dans l'agent de base : le sémantique dit si un blessé est DÉJÀ PORTÉ. Un
  blessé porté vu au milieu d'une salle = quelqu'un est là (un autre drone, même sans radio).
