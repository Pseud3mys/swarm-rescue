# agent_slam : résultats par étape

Banc de rejeu d'un drone seul (`perf/slam/`). Le plan est dans `src/swarm_rescue/solutions/agent_slam/README.md`.

## Étape 0 : banc de rejeu (2026-12-10)

**Fait**
- `record.py` : une partie d'un drone seul. L'ancien agent pilote, les 9 autres drones sont retirés. On garde, à chaque
  pas : lidar, odomètre, GPS, boussole, sémantique, radio, commande, vraie pose, santé, portage, pose de l'ancien
  agent ; plus la vraie carte des murs. Option de chocs provoqués (vitesse ajoutée et cap tourné de 15°).
- `replay.py` : rejoue une partie avec plusieurs estimateurs et mesure pose, carte et temps. `--nogps` coupe le GPS et
  la boussole après 20 pas (pire cas).
- `table.py` : tableau des résultats.

**Parties enregistrées** (`debug_export/slam/`, hors git)

| Nom | Carte | Zones | Pas | Sans GPS | En portant | Chocs |
|---|---|---|---|---|---|---|
| i01 | MapIntermediate01 | sans GPS | 1500 | 30 % | 30 % | 0 |
| m02 | MapMedium02 | sans GPS, sans radio | 2000 | 15 % | 38 % | 0 |
| m02k | MapMedium02 | sans GPS | 2000 | 15 % | 53 % | 16 provoqués |
| f01 | MapFinal_2025_26_01 | sans radio | 2000 | 0 % | 40 % | 0 |
| f02 | MapFinal_2025_26_02 (murs ronds) | aucune | 2000 | 0 % | 47 % | 0 |
| f03 | MapFinal_2025_26_03 | sans GPS | 2000 | 31 % | 48 % | 0 |
| g01 | MapGrande01 | sans GPS, sans radio | 2500 | 0 % | 47 % | 0 |
| m02k2 | MapMedium02 | sans GPS | 2000 | 16 % | 54 % | 19 forts (8 px/pas, 30°) |
| d01 | MapDoors01 (portes qui s'ouvrent) | aucune | 1500 | 0 % | 45 % | 0 |
| i02 | MapIntermediate02 (grande salle sans mur intérieur) | sans radio | 1500 | 0 % | 58 % | 0 |

Aucune zone mortelle : avec un seul drone, sa mort arrête la partie. Le drone n'a perdu aucun point de vie dans ces
parties ; les chocs n'existent que dans `m02k`.

**Points vérifiés en passant**
- Le lidar est bien pris à la pose du même pas (pas de décalage d'un pas) : avec la vraie pose, la médiane des impacts
  tombe dans les vrais murs.
- Avec un seul drone, l'ancien agent n'utilise que son filtre quand le GPS marche (son recalage sur la carte ne sert
  que sans GPS) : « ancien en vrai » et « ancien filtre » sont identiques sur f01 et f02.

## Étape 1 : prévision + recalage scan -> sous-carte (2026-12-10)

**Fait**
- Grille 3 px en log-odds, insertion d'un scan par remplissage du polygone libre (cv2.fillPoly).
- Deux sous-cartes actives (insertion dans les deux, recalage sur la plus ancienne).
- Recalage : Gauss-Newton sur un champ lissé à deux échelles ; recherche par grille après un choc ou trois échecs.
- Le filtre de prévision est repris de l'ancien agent, avec GPS et boussole ; le recalage lui donne une mesure (x, y,
  cap).

**Deux erreurs trouvées et corrigées en route**
1. Un champ de recalage tiré des log-odds saturés est **plat** : les murs saturent sur 3 cases à cause du bruit lidar.
   Décaler la pose de 4 px ne changeait le score que de 0,06, et le recalage restait faux de 1 à 4 px même sur une carte
   construite avec la vraie pose. Remplacé par le **nombre d'impacts par case, lissé et rapporté au maximum local** :
   le sommet tombe exactement sur la vraie pose.
2. Le remplissage du libre était décalé d'une demi-case.

**Résultats**, erreur de position en px (médiane / p95 / max), cap en degrés (médiane / p95), carte reconstruite avec
la trajectoire de chaque estimateur. Zones réelles de chaque partie :

| Partie | Estimateur | Position | Sans GPS p95 | Portant p95 | Cap | Murs justes / faux | ms/pas |
|---|---|---|---|---|---|---|---|
| i01 | ancien (en vrai) | 3,6 / 14,3 / 18,1 | 17,0 | 17,0 | 1,49 / 3,98 | 83 % / 10,7 % | |
| i01 | nouveau étape 1 | 10,1 / 13,2 / 15,2 | 9,8 | 13,5 | 0,62 / 3,04 | 73 % / 12,8 % | 20 |
| m02 | ancien | 4,9 / 12,1 / 15,2 | 14,6 | 14,1 | 0,91 / 4,03 | 85 % / 5,2 % | |
| m02 | nouveau étape 1 | 8,2 / 36,0 / 37,7 | 10,6 | 36,0 | 1,17 / 2,99 | 75 % / 12,3 % | 35 |
| m02k (chocs) | ancien | 6,3 / 16,5 / 20,8 | 19,9 | 18,1 | 1,01 / 4,68 | 86 % / 5,4 % | |
| m02k (chocs) | nouveau étape 1 | 5,1 / 9,6 / 11,3 | 10,4 | 9,7 | 0,62 / 1,61 | 77 % / 6,4 % | 30 |
| f01 | ancien | 5,6 / 14,3 / 21,8 | - | 10,7 | 1,65 / 5,40 | 87 % / 3,4 % | |
| f01 | nouveau étape 1 | 10,5 / 22,4 / 24,8 | - | 22,3 | 0,92 / 3,14 | 54 % / 32,0 % | 34 |
| f02 | ancien | 3,6 / 8,8 / 11,1 | - | 9,3 | 1,04 / 4,63 | 96 % / 1,8 % | |
| f02 | nouveau étape 1 | 4,6 / 23,4 / 26,4 | - | 23,4 | 0,54 / 1,96 | 84 % / 9,6 % | 29 |
| f03 | ancien | 4,6 / 10,5 / 20,2 | 16,0 | 9,9 | 1,20 / 4,62 | 90 % / 3,5 % | |
| f03 | nouveau étape 1 | 3,6 / 16,2 / 21,0 | 16,5 | 7,7 | 0,74 / 2,39 | 82 % / 11,3 % | 18 |

GPS et boussole coupés après 20 pas (pire cas) ; l'ancien filtre seul, car l'ancien agent n'a pas été rejoué :

| Partie | Ancien filtre : position / cap | Nouveau étape 1 : position / cap |
|---|---|---|
| i01 | 90 / 106 / 108 ; 10,4° / 16,2° | 6,0 / 19,7 / 20,7 ; 1,52° / 3,11° |
| m02 | 48 / 258 / 286 ; 9,6° / 19,7° | 21,7 / 51,8 / 56,4 ; 3,71° / 6,49° |
| m02k | 50 / 111 / 213 ; 6,1° / 18,5° | 13,6 / 44,8 / 47,5 ; 2,29° / 5,39° |
| f01 | 89 / 240 / 267 ; 15,0° / 23,6° | 19,7 / 36,5 / 38,0 ; 1,12° / 3,37° |
| f02 | 58 / 121 / 146 ; 4,9° / 12,6° | 5,2 / 48,3 / 55,2 ; 1,20° / 3,47° |
| f03 | 195 / 397 / 445 ; 13,8° / 27,1° | 5,3 / 14,5 / 19,1 ; 0,82° / 2,01° |

**Ce qu'on en retient**
- **Le cap est meilleur partout** : médiane 0,5 à 1,2° contre 0,9 à 1,7°, et p95 divisé par deux environ.
- **Sans GPS, le gain est très grand** : de 2 à 40 fois moins d'erreur que l'ancien filtre quand tout est coupé (selon la partie et la mesure).
- **Avec chocs** (m02k), le nouveau est meilleur sur tout : p95 9,6 px contre 16,5.
- **Avec GPS, la position est moins bonne** (p95 jusqu'à 36 px contre 12). Cause : la sous-carte garde l'erreur de pose
  de sa création, le recalage y verrouille la pose, et le filtre prend l'écart entre la carte (qui dérive) et le GPS pour
  un biais du GPS. Gonfler l'incertitude du recalage n'y suffit pas. C'est le rôle du graphe (étape 2) : la carte suit
  la correction au lieu de la figer.
- La carte suit la position : plus de murs faux tant que la position est décalée.
- **Temps** : 18 à 35 ms/pas (mesuré avec deux bancs en parallèle), trop. Les postes chers sont le recalage (trop
  d'itérations, trop de lectures) et, à l'étape 2, l'assemblage du graphe. Premières optimisations faites à l'étape 2.
- La mesure d'épaisseur des murs de cette étape était mal définie (rapportée à tous les murs vus, pas aux murs
  retrouvés) : corrigée pour l'étape 2, chiffres de l'étape 1 non repris.

## Étape 2 : graphe de poses et fermetures de boucle (2026-12-10)

**Fait** (`posegraph.py`, `slam.py`)
- Deux repères, comme Cartographer. **Local** : filtre de prévision et sous-cartes, sans GPS ni boussole (sauf à
  l'initialisation). **Global** : graphe de poses ; pose globale = correction du graphe ∘ pose locale.
- Un nœud tous les 10 pas (et à chaque nouvelle sous-carte). Lien entre nœuds successifs = mouvement mesuré en local ;
  son incertitude grandit avec les pas sans recalage.
- **GPS et boussole dans le graphe avec leur biais AR(1) en variables** : biais du nœud suivant = φⁿ x biais du
  précédent + bruit, n = pas où le capteur marchait (biais gelé quand il est coupé). C'est le modèle exact du
  simulateur ; le graphe moyenne le biais au lieu de le subir.
- **Fermeture de boucle** tous les 20 pas : recherche par grille (±30 px, ±6°) sur la plus proche des anciennes
  sous-cartes (sauf les 2 dernières). Acceptée si le score est net et que la direction la moins bien fixée a moins de
  3 px d'incertitude (sinon : ambiguë, couloir ou arc) ; pondération robuste (Cauchy) dans le graphe.
- Optimisation (Gauss-Newton creux, assemblage vectorisé) tous les 20 pas et après chaque fermeture.
- Carte globale = assemblage des sous-cartes, chacune déplacée par la correction de son nœud (`render_map`) : vérifié
  aussi juste que la carte reconstruite depuis la trajectoire finale (75 % contre 70 % de murs justes sur i01, 600 pas).
- Graphe vérifié sur un cas synthétique : depuis un départ décalé de 22 px et tourné de 11°, il retrouve la vérité à
  0,03 px et 0,004° près.

**Résultats**, trajectoire finale (lissée par le graphe, c'est celle de la carte finale). Position en px (médiane / p95 /
max), cap en degrés (médiane / p95). Zones réelles de chaque partie :

| Partie | Ancien agent : position | Nouveau : position | Ancien : cap | Nouveau : cap | Murs justes / faux, ancien | Murs justes / faux, nouveau |
|---|---|---|---|---|---|---|
| i01 | 3,6 / 14,3 / 18,1 | **1,3 / 9,7 / 11,4** | 1,49 / 3,98 | **0,75 / 1,25** | 83 % / 10,7 % | 79 % / 10,4 % |
| m02 | 4,9 / 12,1 / 15,2 | **1,9 / 11,2 / 14,4** | 0,91 / 4,03 | **0,71 / 2,60** | 85 % / 5,2 % | 85 % / 7,1 % |
| m02k (chocs) | 6,3 / 16,5 / 20,8 | **2,2 / 5,8 / 7,3** | 1,01 / 4,68 | **0,48 / 1,36** | 86 % / 5,4 % | **92 % / 0,5 %** |
| f01 | 5,6 / 14,3 / 21,8 | **2,6 / 5,9 / 8,0** | 1,65 / 5,40 | **0,61 / 1,45** | 87 % / 3,4 % | **93 % / 1,6 %** |
| f02 (murs ronds) | 3,6 / 8,8 / 11,1 | **2,5 / 5,8 / 8,2** | 1,04 / 4,63 | **0,44 / 1,22** | 96 % / 1,8 % | 93 % / 1,9 % |
| f03 | 4,6 / 10,5 / 20,2 | **2,0 / 4,5 / 6,8** | 1,20 / 4,62 | **0,56 / 1,46** | 90 % / 3,5 % | **99 % / 0,1 %** |

**Pose « en ligne »** (celle que l'agent a au moment même, avant les corrections suivantes du graphe), zones réelles :
p95 de 6,7 à 13,2 px, cap p95 de 1,6 à 2,4° ; ancien agent : p95 de 8,8 à 16,5 px, cap p95 de 4,0 à 5,4°.

GPS et boussole coupés après 20 pas (pire cas), trajectoire finale :

| Partie | Ancien filtre | Nouveau |
|---|---|---|
| i01 | 90 / 106 / 108 ; cap 10,4° / 16,2° | 1,6 / 7,5 / 9,2 ; cap 0,58° / 1,09° |
| m02 | 48 / 258 / 286 ; 9,6° / 19,7° | 4,1 / 17,1 / 18,6 ; 0,76° / 3,28° |
| m02k | 50 / 111 / 213 ; 6,1° / 18,5° | 6,1 / 13,9 / 16,3 ; 0,84° / 1,90° |
| f01 | 89 / 240 / 267 ; 15,0° / 23,6° | 5,7 / 19,9 / 23,7 ; 1,17° / 2,49° |
| f02 | 58 / 121 / 146 ; 4,9° / 12,6° | 2,3 / 11,2 / 14,3 ; 0,55° / 1,53° |
| f03 | 195 / 397 / 445 ; 13,8° / 27,1° | 5,2 / 20,7 / 23,3 ; 1,30° / 2,97° |

Fermetures de boucle : 52 à 68 acceptées par partie de 2000 pas (sur 82 à 88 essais), 0 à 17 écartées comme ambiguës.

**Ce qu'on en retient**
- **Le défaut de l'étape 1 est réglé** : avec GPS, la position est maintenant meilleure que l'ancien agent sur toutes
  les parties (p95 de 4,5 à 11,2 px contre 8,8 à 16,5), et le cap p95 est divisé par 2 à 4.
- **Chocs** (m02k) : p95 5,8 px contre 16,5, murs faux 0,5 % contre 5,4 %.
- **Sans GPS du tout**, l'erreur reste bornée par les fermetures de boucle : p95 de 7,5 à 21 px sur 2000 pas, contre
  100 à 400 px pour l'ancien filtre.
- **La carte** est meilleure ou égale sur 5 parties sur 6 ; i01 et m02 restent à 7-10 % de murs faux : à regarder
  (petites pièces, zone sans GPS, portage).
- **Pose en ligne moins bonne que la finale** (p95 jusqu'à 13 px) : entre deux optimisations, la pose suit le repère
  local et la correction n'arrive que tous les 20 pas. Pistes : optimiser plus souvent sur une fenêtre de nœuds
  récents, ou propager la correction en continu.
- **Temps** : 11 à 29 ms/pas mesurés avec deux bancs en parallèle, hors budget (environ 5 ms visés). Postes : recalage
  (environ la moitié), insertion des scans (3 grilles par scan), champs de recalage, graphe. L'optimisation est la
  prochaine tâche, avant l'étape 3 (README, « d'abord marcher, ensuite optimiser »).

## Étape 2b : temps de calcul (2026-12-10)

**Mesure** : minutage par poste dans `Slam.step` (prévision, recalage, insertion, graphe, boucle), affiché par
`replay.py`. Avant : 15 ms/pas sur 800 pas de f02, dont 8,6 pour le recalage.

**Fait** (aucun changement de méthode)
- Recalage : Gauss-Newton au seul niveau fin quand le suivi est sûr (le grossier sert si σ > 3 px ou 1,5°, ou après un
  échec) ; 4 itérations ; au plus 100 impacts ; lecture du champ par index plat ; champs calculés à la demande, niveau
  par niveau, gradients par différences centrées.
- Recalage **un pas sur deux** quand le suivi est sûr. À chaque pas en portant, après un choc ou un échec : le modèle
  de rotation ne tient plus le cap.
- Insertion : plus de `np.unique` (un index répété n'est ajouté qu'une fois) ; un scan inséré tous les 8 px ou 3°
  (contre 4 px ou 2°) ; plus de troisième insertion dans une carte globale, assemblée à la demande depuis les
  sous-cartes.
- Graphe : 2 itérations en routine, 4 après une fermeture.
- **Graphe à fenêtre** : en routine, seuls les 40 derniers nœuds bougent ; les anciens sont fixés, mais leurs liens
  avec la fenêtre comptent (une fermeture sur un vieux nœud recale le présent sur la vieille carte). Optimisation
  complète tous les 400 pas, ou quand une fermeture contredit nettement le graphe. Le coût ne grandit plus avec la
  durée de la partie : sur f02 (2000 pas), graphe 2,05 -> 1,13 ms/pas, total 6,9 -> 5,4 ms/pas, précision inchangée.

**Résultats** (parties complètes, avant le graphe à fenêtre ; zones réelles ; trajectoire finale)

| Partie | ms/pas | Position p50 / p95 / max | Cap p50 / p95 | Ancien agent p95 / cap p95 | Murs justes / faux | Écart des murs au vrai mur, moyen / p95 |
|---|---|---|---|---|---|---|
| i01 | 4,0 | 1,4 / 10,7 / 12,3 | 0,54 / 1,26 | 14,3 / 3,98 | 73 % / 11,1 % | 1,8 / 8,0 px (ancien 1,4 / 10,0) |
| m02 | 5,8 | 2,4 / 6,0 / 7,9 | 0,44 / 1,31 | 12,1 / 4,03 | 94 % / 0,9 % | 0,7 / 4,0 (ancien 1,1 / 6,0) |
| m02k | 6,6 | 3,1 / 9,9 / 11,6 | 0,50 / 1,59 | 16,5 / 4,68 | 85 % / 7,5 % | 1,2 / 7,0 (ancien 1,2 / 7,0) |
| f01 | 6,1 | 2,6 / 4,5 / 5,9 | 0,39 / 1,20 | 14,3 / 5,40 | 95 % / 0,0 % | 0,5 / 3,6 (ancien 0,9 / 4,0) |
| f02 | 6,9 | 2,2 / 5,7 / 7,3 | 0,36 / 1,07 | 8,8 / 4,63 | 94 % / 0,6 % | 0,6 / 4,0 (ancien 0,5 / 3,0) |
| f03 | 7,7 | 1,9 / 6,5 / 9,3 | 0,48 / 1,39 | 10,5 / 4,62 | 96 % / 1,3 % | 0,6 / 3,0 (ancien 1,1 / 6,0) |
| g01 (grande carte) | 6,7 | 3,5 / 6,5 / 9,1 | 0,56 / 1,63 | 10,9 / 4,92 | 93 % / 1,3 % | 0,9 / 5,0 (ancien 1,0 / 5,0) |

Répartition typique (f02) : prévision 0,8, recalage 2,4, insertion 1,0, graphe 2,0 (1,1 avec fenêtre), boucle
0,6 ms/pas. Pics : 40 à 190 ms lors d'une optimisation complète ou d'une recherche ; à étaler entre drones quand ils
seront dix.

GPS et boussole coupés après 20 pas : p95 de 9 à 18 px sur toutes les parties, 3 à 4,7 ms/pas.

**Ce qu'on en retient**
- Dans le budget (environ 5 ms/pas en moyenne pour un drone) et indépendant de la taille de la carte (grande carte :
  6,7 ms, comme les autres).
- La précision s'est encore améliorée en passant (insertion plus espacée, moins de bruit dans les sous-cartes).
- Reste i01 : 11 % de murs faux, pour le nouveau comme pour l'ancien (petite carte, zone sans GPS sur 30 % du temps).
- **Pose en ligne** : p95 de 6,6 à 17,3 px (i01 le pire, en zone sans GPS) : à traiter à l'étape 3.

## Étape 3 : robustesse

Nouvelle mesure : **dérive sur 100 pas** (erreur sur le déplacement de t à t + 100, vue depuis la pose de t ; p50 /
p95, px). Elle ne compte pas le décalage d'ensemble, et c'est elle qui fait la cohérence entre la pose et la carte
récente.

| Partie | Ce qu'elle teste | En ligne p50 / p95 | Final p50 / p95 | Ancien p50 / p95 | Dérive / 100 pas, en ligne (ancien) |
|---|---|---|---|---|---|
| i01 | zone sans GPS 30 % du temps | 2,9 / 17,3 | 1,4 / 10,6 | 3,6 / 14,3 | 2,0 / 10,5 (4,8 / 13,3) |
| m02k2 | 19 chocs forts (8 px/pas, 30°), portage 54 % | 4,3 / 10,1 | 2,7 / 7,9 | 5,4 / 15,8 | 3,6 / 9,6 (7,9 / 24,2) |
| d01 | MapDoors01, 5 portes qui s'ouvrent | 3,7 / 7,3 | 2,3 / 5,3 | 4,5 / 7,3 | 3,7 / 9,7 (7,0 / 17,5) |

**Chocs** (m02k2) : 11 recherches larges déclenchées, aucun échec, aucune mise à jour forcée, aucun faux recalage
gardé. L'erreur maximale en ligne reste à 12,8 px. Les murs trouvés passent de 41 % (ancien) à 70 %.

**Portes** (d01) : à la fin, les 5 portes ouvertes et la porte toujours ouverte sont libres sur la carte globale
(log-odds au minimum). Les sous-cartes récentes voient l'ouverture, les anciennes ne gardent pas la porte en mur.
0,5 % de murs faux.

**Portage** : en ligne p95 de 8,8 px sur m02k2 et 6,8 px sur d01, contre 16,9 et 7,6 pour l'ancien.

**Pose en ligne sans GPS** (i01) : l'écart avec la trajectoire finale vient du cap. Au moment où le GPS se coupe, le
biais de boussole n'est connu qu'à 0,7 à 1,2° près (il change en 50 pas environ, peu de mesures indépendantes en
début de partie). Le drone se déplace ensuite avec ce petit cap faux, d'où 10 à 15 px de décalage en y. La
trajectoire finale corrige avec le GPS qui revient : information du futur, pas disponible en ligne. La dérive sur
100 pas, elle, est deux fois plus faible que l'ancien. Rien de plus à gagner sans autre source de cap absolu
(fermeture sur la carte d'un autre drone, plus tard).

**Pics de calcul** : jusqu'à 115 ms sur un pas (optimisation complète ou recherche large). Avec 10 drones il faudra
les étaler (pas différents par drone) pour rester sous 0,2 s.

**Budget** : le nouvel agent doit faire moins que l'ancien sur le total de ce qu'il remplace (README § 11), environ
110 ms par pas pour 10 drones hors estimation. Le SLAM coûte 40 à 70 ms pour 10 drones (mesure un drone seul,
PC peu chargé). Il reste donc 40 à 70 ms pour la sémantique, le plan et le contrôle.

## Étape 4 : carte sémantique (première version)

`agent_slam/semantic.py`, banc `perf/slam/semantic_bench.py`, vues `perf/slam/snapshots.py` (PNG à 3 instants et à
la fin, plus la vraie carte, dans `debug_export/slam/vues/<partie>/`).

**Méthode** (README § 6.2) :
- distance au mur et squelette en cases de 6 px, limité aux abords du libre déjà vu ;
- **porte** : minimum de largeur avec remontée des deux côtés ; **entrée de couloir** : remontée d'un côté, l'autre
  restant étroit sur 60 px ;
- **bout de mur** (fin de pièce) : un mur droit s'arrête et son prolongement touche un mur perpendiculaire (jusqu'à
  300 px) ; la coupe prolonge le mur ;
- coupe = segment le plus court entre les deux bords, mesuré en 3 px, prolongé d'une case dans les murs ;
- régions = composantes du libre déjà vu, coupé ; petites régions recollées ;
- bords de zone : sur le passage le plus proche (moins de 25 px), sinon coupe virtuelle perpendiculaire au passage
  du drone ; région marquée sans radio / sans GPS si le signal y a été coupé plus souvent qu'allumé.

**Référence** : la même méthode sur la vraie carte. On compte les vrais passages dont le milieu est vu libre par le
SLAM, retrouvés à moins de 20 px.

| Partie | Passages vus retrouvés | En trop | Largeur, erreur médiane / max (px) | Identifiants gardés, passages / régions | ms par calcul (médiane) | ms/pas (tous les 40 pas) |
|---|---|---|---|---|---|---|
| i01 | 2 / 2 (les deux bouts de mur) | 3 | 2,9 / 4,3 | 93 % / 95 % | 20 | 0,6 |
| m02 | 6 / 12 | 4 | 4,5 / 6,2 | 79 % / 89 % | 38 | 1,1 |
| f01 | 9 / 12 | 8 | 7,8 / 18 | 90 % / 93 % | 67 | 2,0 |
| f03 | 8 / 9 | 7 | 5,3 / 54 | 69 % / 86 % | 65 | 1,7 |
| g01 (grande carte) | 5 / 11 | 4 | 6,0 / 21 | 71 % / 87 % | 145 | 3,8 |

Bords de zone : i01, la sortie de la zone sans GPS tombe sur un bout de mur ; m02, entrées sans GPS sur une porte et
une entrée de couloir, entrée sans radio sur une entrée de couloir, deux coupes virtuelles ; f03, trois entrées sans
GPS sur des portes et une coupe virtuelle.

**Corrigé en route**
- Les régions débordaient par l'inconnu (une seule région en début de partie) : régions sur le libre déjà vu.
- Petites taches prises pour des portes de 18 px : largeur minimale = celle du drone (28 px).
- Portes de plus de 100 px manquées : demi-largeur maximale 60 px.
- Passages perdus quand une petite région voisine était recollée, ou quand la coupe passait loin du point du
  squelette (bout de mur) : côtés lus au milieu de la coupe, sur la région d'accueil.
- Coupe en biais au bout d'un mur : coupe la plus courte, perpendiculaire au mur d'en face.
- Bouts de mur ajoutés (demande de l'utilisateur, cas de i01 et de m02 entre les régions 4 et 7 de la vraie carte).

**Ce qu'on en retient**
- Les portes nettes et les bouts de mur sont retrouvés ; largeur à 3-6 px près en général.
- Manqués : surtout des entrées de couloir (position floue, plus de 20 px d'écart), et des passages dont le mur d'en
  face n'a jamais été vu (m02, régions 4 / 7 : le drone n'est pas allé dans ce coin ; la coupe ne peut pas se fermer).
- En trop : surtout des passages vers l'inconnu (trous entre murs pas encore vus) ; ils disparaissent quand la zone
  est vue.
- Coût : 0,6 à 2 ms/pas par drone, 3,8 sur la grande carte, parce que toute la carte est recalculée. Étape 4b :
  calcul par blocs, rien à refaire dans une zone finie, sémantique échangée avec les sous-cartes (README § 6.5).
- Limite : la vraie carte enregistrée de MapDoors01 remplit les pièces fermées, pas de référence de portes sur cette
  carte. MapIntermediate02 n'a pas de mur intérieur : une seule région, attendu.

## Étape 4b : sémantique par blocs et échange

**Méthode** (README § 6.5) :
- blocs de 16 x 16 cases de 6 px (96 px) ;
- un bloc est refait s'il a au moins 4 cases nouvellement connues ou 8 cases qui changent (libre / mur / inconnu)
  depuis son dernier calcul ; il est refait avec une marge de 210 px autour pour voir les passages qui le
  traversent ;
- les cases à relire viennent des sous-cartes replaquées par la carte globale (`Slam.take_dirty`), lues une fois par
  groupe de blocs ;
- carte globale 3 px incrémentale : une sous-carte n'est replaquée que sur sa zone utile, et seulement si son contenu
  ou sa correction a changé (avant : toute la carte, 150 ms) ;
- passages rangés par bloc, même vide (« rien ici » se transmet aussi) ;
- échange : `export_block` / `import_block`, identifiants tirés de la position (clé de 15 px), le plus petit gagne en
  cas de conflit ; un bloc reçu n'est pas redécrit, seule sa grille (libre, distance, squelette) est refaite.

| Partie | Avant (ms/pas) | Après (ms/pas) | Blocs refaits par calcul | Carte globale (médiane par appel) |
|---|---|---|---|---|
| i01 | 0,6 | 0,5-0,6 | 9 % | 5-8 ms |
| m02 | 1,1 | 0,8-0,9 | 7 % | 6-11 ms |
| g01 (grande carte) | 3,8 | 1,3-2,6 | 1 % | 12-23 ms |

Les écarts viennent de la charge de la machine (la carte globale, code inchangé entre deux passages, varie du simple
au double). Passages trouvés et largeurs inchangés par rapport à l'étape 4.

**Échange** (m02, fin de partie) : un second drone reçoit les 117 blocs du premier et calcule sur la même carte :
aucun bloc redécrit, 9 passages sur 9 identiques (position et identifiant), 30 ms au lieu d'environ 100 ms. Il
trouve 6 régions sur 8 : les 2 autres sont fermées par des coupes de bord de zone, qui viennent des passages de zone
vus par le premier drone. Ces passages devront s'échanger aussi (§ 10 du README).

**Reste**
- Le recollage des régions est global : 3 à 27 ms par calcul sur g01 selon la charge. À rendre local si la grande
  carte le demande.
- Passages en trop et entrées de couloir manquées : inchangé, à revoir si la planification en souffre.

## Étape 4c : com de l'étage carte (en cours)

**Banc** (`perf/slam/multi_bench.py`) : parties à 10 drones enregistrées (`record.py --drones 10`, l'ancien agent
pilote), rejouées hors simulateur avec la radio réelle de la partie (qui a reçu qui, à chaque pas), délai 1 pas.
`--ids` pour 2 ou 3 drones choisis, `--watch` pour suivre ce qu'un drone sait des autres.

**Codé** (`comm_map.py`, `slam.py`) : données à propriétaire et révision, résumés par vecteurs de versions, relais par
tous, deux flux (petit d'abord, puis sous-cartes), plafond de 4 ko par paquet. Chaque sous-carte finie est publiée
une fois (compressée, 1 cran = 0,4 log-odds), ses corrections ensuite quand elles bougent. Le receveur la garde
compressée et la plaque dans sa carte, avec le même poids que les siennes. Pas encore : décalage par drone, poids
selon la qualité, sémantique, zones.

**10 drones, fin de partie** (murs faux = cases murs à plus de 6 px d'un vrai mur) :

| Partie | Murs faux, chaque drone seul | Murs faux avec la com | Connu par drone, seul -> avec la com | Paquet moyen / max | Com, ms/pas par drone | Délai d'une sous-carte, médiane / p95 |
|---|---|---|---|---|---|---|
| m02 (toutes zones) | 0 à 7,2 % | 0,0 % chez tous | 14 000-67 000 -> 73 600 cases | 0,4-0,7 / 5,3 ko | 0,3 | 71 / 664 pas |
| f01 (sans radio) | 0 à 7,7 % | 0,2 à 6,0 % (4,7 % pour la plupart) | 52 000-124 000 -> 199 000 | 0,2-1,4 / 6,9 ko | 0,1-0,3 | 408 / 1338 pas |
| f03 (sans GPS 16 %) | 0 à 13 % | 1,4 à 5,0 % | 68 000-107 000 -> 170 000 | 0,6-1,5 / 7,3 ko | 0,3-0,5 | 152 / 626 pas |

**Prison** (m02, 2 drones, le drone 0 immobile à la base, `record.py --freeze 0`) : quand l'explorateur repasse à
portée (pas 600 et 1200), le prisonnier connaît 100 % de sa carte et 97-99 % de ses murs au même endroit ;
entre deux passages, il reste sur ce qu'il avait (53 %) ; à la fin, l'explorateur est loin : 89 % de ses murs,
2,5 % de murs faux (dernières sous-cartes et corrections pas reçues). Reçu : 34 sous-cartes (106 ko), 32 corrections
(1 ko).

**Ce qu'on en retient**
- Le protocole et le plaquage sont justes (prison) ; la com coûte 0,1 à 0,5 ms/pas par drone ; 10 SLAM et leur com
  rejoués en 50 ms/pas sur m02.
- Quand tous les drones ont une bonne pose (m02), tous ont la même carte, sans murs plus épais.
- Sinon (f01, f03), les sous-cartes d'un drone mal recalé entrent au même poids chez tous et salissent la carte des
  bons : il faut le décalage par drone et un poids selon la qualité (4c.3).
- Délais longs : surtout les rencontres (zones sans radio, drones dispersés). Une sous-carte n'est publiée qu'une
  fois finie (30 à 60 pas après son ouverture) : les sous-cartes en cours pourraient partir à une rencontre.

**Sous-cartes en cours envoyées dès qu'un voisin est à portée** (tous les 5 pas si elles ont changé ; demande :
pas d'écart de carte entre deux drones qui ont pu se parler). Prison : à chaque rencontre, le prisonnier connaît
99-100 % de la carte de l'explorateur et 98-99 % de ses murs, sous-cartes en cours comprises (avant : 92 % des murs).
m02 à 10 drones : qualité inchangée (0 % de murs faux chez tous), com 0,5-0,7 ms/pas par drone, carte globale 30-40
ms par appel (tous les 40 pas).

**Murs faux du prisonnier en fin de partie** : ce sont ceux de l'explorateur. Sa propre carte du moment a 2 à 6 %
de murs faux entre les pas 200 et 1200 ; vers le pas 1300, une optimisation complète déplace 34 de ses sous-cartes de
19 px et les efface, mais il est alors hors de portée. Avec les corrections à jour, le prisonnier tombe à 0,0 %.

## Carte du moment d'un drone seul (trouvé pendant l'étape 4c)

Jusqu'ici, les murs étaient mesurés sur la carte de fin de partie. La planification se fera sur la carte du moment.
Murs faux de la carte du moment, tous les 100 pas :

| Partie | Médiane | Pire | Où |
|---|---|---|---|
| m02 | 0,4 % | 7,1 % | pas 200 |
| f01 | 0,1 % | 17,6 % | pas 200 à 800, puis 0 % |
| i01 | 7,0 % | 21,3 % | pas 300 à 600 ; 7 % jusqu'à la fin |

- Optimisation complète plus souvent (tous les 100 pas, ou dès qu'une fermeture contredit un peu le graphe) : **aucun
  changement** entre les pas 200 et 500. Ce n'est pas la fréquence d'optimisation.
- f01, pas 300 : les murs faux sont à 8-12 px des vrais, posés aux pas 185-230, quand la pose en ligne était fausse
  de 11 à 15 px, **avec le GPS** et sans portage. Le graphe ne sait pas encore mieux à ce moment-là : piste du biais
  de boussole (4° x 200 px = 14 px) et du biais GPS, encore mal moyennés en début de partie. À examiner avant 4c.3
  (le décalage par drone se mesure mal si chaque carte a ce défaut).

**Diagnostic du défaut de début de partie** (f01, pas 180-320)
- Ce ne sont pas les fermetures de boucle (sans elles, mêmes chiffres), ni la fréquence d'optimisation.
- Le GPS a fait une longue excursion (12 à 18 px pendant 150 pas), rare mais conforme à son modèle (mesuré sur 4
  parties : σ 4-6 px, corrélation 0,25-0,43 à 50 pas, comme l'AR(1) à 0,98). À ce moment le graphe n'a rien pour la
  voir : la pose et la carte récente la suivent ensemble. Le retour vers la base (fermeture) la corrige plus tard.
- Liens entre nœuds successifs : cap réel σ 0,16-0,23° par lien sans blessé, 0,6-0,8° en portant, pour 0,15°
  annoncé. Corriger l'incertitude annoncée n'aide pas (i01 : 7 % -> 18 % de murs faux) : annulé.

**Ce que voit le drone** : murs faux à moins de 150 px de lui, une fois retirée sa propre erreur de pose (sa carte
récente et sa pose ont le même biais ; c'est l'écart entre les deux qui fait les chocs) :

| Partie | Absolu, médiane / max | Vu par le drone, médiane / p90 / max |
|---|---|---|
| f01 | 0 % / 94 % | 0 % / 0 % / 7,1 % |
| i01 | 0 % / 46 % | 0 % / 0 % / 13,2 % (pas 650) |
| m02 | 0 % / 5,9 % | 0 % / 0,4 % / 4,4 % |

Conclusion : pour piloter, la carte du moment est juste autour du drone ; le défaut est un décalage d'ensemble
(carte et pose ensemble). Il compte pour la com : deux drones n'ont pas le même décalage. C'est le rôle du décalage
par drone (4c.3), estimé en recalant leurs sous-cartes l'une sur l'autre.

## Étape 4c.3 : décalage par drone (essayé, coupé)

**Essayé** : chaque sous-carte reçue est recalée sur celle des miennes qui la recouvre le plus (recherche par grille ±30
px, ±4°, puis Gauss-Newton, sur ses murs qui tombent sur du connu chez moi). Recalée, elle est posée sur ma
sous-carte et suit mes corrections. Sinon elle prend le décalage de ses voisines recalées du même drone (interpolé).
Garde-fous : saut de plus de 15 px refusé (motif répété), direction mal fixée refusée.

**Mesuré contre la vérité** (déplacement du centre de la sous-carte reçue) :

| Banc | Recalages | Erreur avant, p50 / p90 / max | Après |
|---|---|---|---|
| f01, 3 drones, 800 pas | 23 | 3,5 / 5,6 / 7,1 px | 2,4 / 4,4 / 5,6 px |
| m02, 10 drones, 2000 pas | 1083 | 2,9 / 6,1 / 13,5 px | 2,8 / 5,6 / 12,7 px |

À 10 drones sur m02 : murs faux avec la com jusqu'à 8,9 % (0 % sans recalage), 7 à 19 ms/pas par drone.

**Coupé** (`xreg_per_step = 0`, code gardé). Avec GPS, les drones ne sont décalés que de 3 px en médiane : il n'y a
presque rien à corriger, et les rares faux recalages coûtent plus que le gain. À reprendre pour une carte sans GPS.

Trouvé en route : lire le champ de recalage d'une de mes sous-cartes en cours rafraîchissait son cache et changeait
mon propre recalage de scan (cartes « seul » différentes d'un essai à l'autre). Lecture seule du cache maintenant.

## Étape 4c.4 : sémantique et zones partagées

**Codé** (`SemanticMap.comm_out` / `comm_in`, flux « petit ») :
- chaque bloc que je décris part avec son nombre de cases connues ; une description reçue remplace la mienne si elle
  repose sur plus de cases (à égalité, le plus petit identifiant de drone) ;
- mes bords de zone, une fois chacun ; mes points « dans la zone / hors zone », par lots de 8 ;
- positions reçues corrigées par le décalage du drone qui les envoie (`Slam.offset_at`, nul tant que 4c.3 est coupé).

Essayé puis retiré : ne jamais redécrire un bloc reçu tant que je n'en sais pas plus que son auteur. La description
reçue a été faite sur une carte plus ancienne que la mienne : passages communs 62 % -> 30 %.

**10 drones, fin de partie** (passages d'un drone retrouvés chez un autre là où celui-ci connaît la carte) :

| Partie | Passages retrouvés à 6 px | Même identifiant | Entrées de zone par drone | Murs faux avec la com | Com, ms/pas | Sémantique, ms/pas |
|---|---|---|---|---|---|---|
| m02 | 98 % | 90 % | 7 chez tous | 0,0 % chez tous | 1,6-2,1 | 1,9-2,6 |
| f01 | 53 % | 40 % | 3 à 4 | 0,2 à 6,1 % (4,6-5,2 % pour la plupart) | 0,7-2,8 | 2,4-3,3 |

À 3 drones sur m02 (800 pas), l'échange fait passer les identifiants communs de 36 % à 50 %.

**Ce qu'on en retient**
- Quand les cartes sont les mêmes (m02), la sémantique l'est aussi : mêmes passages, mêmes identifiants, mêmes
  entrées de zone chez les 10.
- f01 reste le point faible, pour la carte comme pour la sémantique : quelques drones ont une carte fausse
  (excursions du GPS, 4 à 8 % de murs faux seuls) et la partagent au même poids. Le recalage croisé ne l'a pas réglé.
- **Coût** par drone, à 10 drones : SLAM environ 5 ms, com 2, sémantique 2 à 3, carte globale environ 1 (45 ms tous
  les 40 pas), soit environ 10 ms, 100 ms pour 10 drones. C'est serré face au budget (§ 11 : environ 110 ms pour
  carte, estimation, plan et contrôle de l'ancien) : 4c.5 doit le réduire.
- La mesure « désaccord avec ma carte » n'est pas fiable : elle est haute même sur m02, où toutes les cartes sont
  justes (ma carte seule a son propre biais). Pas utilisée pour conclure.

**f01 à 10 drones : la carte avec la com est moins bonne en absolu que les poses de l'ancien agent**

Même mesure des deux côtés : grille 3 px, mêmes murs vrais. L'ancien est rejoué ici avec ses poses dans notre grille,
pas avec sa carte en 8 px.

| Carte | Écart moyen au vrai mur | Murs justes / faux |
|---|---|---|
| Poses de l'ancien, 10 drones ensemble | 0,6 px (p95 4,0) | 94 % / 0,8 % |
| Notre carte avec la com, par drone | 1,1-1,2 px | 87-89 % / 4,6-5,2 % |

Erreur de pose, px (médiane / p95), sur la même partie :

| Drone | Notre SLAM en ligne | Notre SLAM final | Ancien agent |
|---|---|---|---|
| 0 | 6,4 / 12,4 | 6,3 / 11,3 | 5,3 / 9,2 |
| 1 | 2,8 / 5,7 | 2,8 / 5,3 | 3,7 / 6,9 |
| 5 | 5,7 / 13,4 | 3,9 / 12,0 | 5,0 / 8,8 |
| 6 | 4,8 / 16,0 | 3,7 / 13,8 | 4,3 / 8,0 |

- Ce n'est pas la com : c'est le SLAM de chaque drone (p95 11 à 14 px contre 8 à 9 px pour l'ancien, sur 3 drones sur 4).
  Avec GPS, à 10 drones, les longues dérives du GPS de chacun passent dans sa pose et dans sa carte.
- Piste, à vérifier : l'ancien agent fusionne à 10 drones des amers vus par plusieurs drones, ce qui moyenne les
  biais GPS de chacun. Notre drone n'utilise que son GPS. Le même effet viendrait de contraintes entre les
  sous-cartes de deux drones dans le graphe (§ 10.3, bonus).
- Pour piloter, la carte reste juste autour du drone (diagnostic plus haut). La carte partagée, elle, hérite de ces
  décalages.
- Décision (utilisateur) : laisser en l'état pour finir l'étape 4, point ouvert.

## Essais après 4c.4 (2026-12-10) : ce qui n'a pas marché, ce qui n'est pas compris

**4c.5, première idée, rejetée** : chaque drone ne décrit la sémantique que là où ses propres sous-cartes ont changé
(ailleurs, il attend la description de celui qui y est passé). m02 à 10 drones : passages communs 98 % -> 79 %,
même identifiant 90 % -> 77 %, aucun gain de temps. Retiré. Les ms mesurées avec deux rejeux en parallèle varient
avec la charge : ne comparer les temps qu'avec des rejeux lancés un par un.

**Pourquoi l'ancien agent est meilleur à 10 drones (f01)**

| Erreur de pose p95, f01 | Seul (partie à un drone) | Partie à 10 drones |
|---|---|---|
| GPS brut | | 11 à 14 px |
| Ancien agent | 14,3 px | 6 à 9 px |
| Notre SLAM | 5,9 px | 5 à 16 px selon le drone |

- **Hypothèse rejetée, la gêne des autres drones** (impacts lidar sur des drones mal masqués). Drone 6 : ses grosses
  erreurs tombent quand aucun drone n'est proche (p95 17,8 px), pas quand il y en a (8,4 px). Impacts sur d'autres
  drones non masqués : 5 à 8 %.
- **Hypothèse essayée, pas confirmée : moyenner les biais GPS entre drones** (comme les amers partagés de l'ancien).
  Code : `Slam.cross_link`, `PoseGraph.priors`, paramètres `xd_*`. Une sous-carte reçue est recalée sur ma sous-carte
  récente, et le graphe de l'autre drone, ancré à son GPS, donne une position absolue de mon nœud (facteur robuste,
  σ 6 px, 1,5°), un recalage tous les 10 pas au plus. Résultats sur f01, 10 drones :

| Drone | p95 sans lien | p95 avec lien | Ancien | Liens réussis | Murs faux avec la com, sans -> avec |
|---|---|---|---|---|---|
| 0 | 12,4 | 12,5 | 9,2 | 3 / 35 | 2,5 -> 2,2 % |
| 1 | 5,7 | 5,3 | 6,9 | 37 / 99 | 4,7 -> 3,0 % |
| 4 | 7,8 | 8,6 | 8,5 | 47 / 105 | 4,7 -> 3,0 % |
| 5 | 13,4 | 13,6 | 8,8 | 16 / 42 | 5,1 -> 3,0 % |
| 6 | 16,0 | 16,3 | 8,0 | 20 / 70 | 5,8 -> 6,1 % |
| 8 | 7,4 | 6,3 | 6,2 | 20 / 67 | 0,2 -> 0,2 % |
| 9 | 10,7 | 11,8 | 9,0 | 26 / 81 | 0,8 -> 0,6 % |

  Les murs faux de la carte partagée baissent un peu ; les drones en défaut (0, 5, 6) ne gagnent rien, car leurs
  grosses erreurs tombent quand ils sont seuls et loin, sans personne à lier. Coût : +1 à 2 ms/pas par drone. Pas
  gardé : le banc ne l'appelle plus par défaut (`--xd 1` pour le rejouer).

**Pas compris** : l'ancien agent, seul et loin des autres, tient mieux sa position que notre graphe sur ces drones
(p95 8-9 px contre 13-16), alors qu'à un drone seul sur f01 c'était l'inverse. Ni la gêne des autres drones, ni le
manque d'information des autres ne l'expliquent. À trouver par un diagnostic sur un seul drone (le 6 de f01x10),
avant tout nouveau code.

## Étapes 5 et 6 : route et conduite (2026-12-10)

Vols à un drone sur les trois finales 2025-26, boucle fixe de 7 points (`video.py`). Attention : les points de la
boucle ont été choisis d'après les murs de la finale 02, y compris pour les cartes 01 et 03.

- Filtre de sécurité : ne plus freiner pour un mur longé, et glisser le long d'un obstacle. Pas quasi arrêtés
  332 -> 32, boucle (F02) 2360 -> 1975 pas, aucun point de vie perdu.
- Route fine lissée par raccourcis : elle coupait les murs. Retiré.
- Passages trop étroits : coût d'un mur passé de « très cher » à presque infini. Avant, drone coincé 870 pas.
- Contrôleur « courbe » : 5,2 px/pas contre 6,2 pour l'ancien suivi en zone connue. L'ancien reste par défaut.

## Étape 6b : suivi des blessés et petits groupes en doute (2026-12-10)

**Rejeu F02, même trajectoire**

| | sans les groupes en doute | avec |
|---|---|---|
| points de blessés mobiles laissés sur la carte | 18,5 % | 1,6 % |
| points de blessés fixes laissés sur la carte | 6,7 % | 1,0 % |
| points de vrais murs écartés du recalage | 0,24 % | 3,0 % |
| pose, médiane / p95 | 5,2 / 10,7 px | 4,6 / 9,7 px |

**En vol** : pistes justes 90 à 100 % des images selon la carte, aucun doublon ; aucune erreur entre « fixe » et
« mobile » (des mobiles restent parfois en « ? »).

**Défauts trouvés en route**
- La première version du filtre effaçait aussi les petits obstacles fixes : remplacée par le doute (caché, pas perdu).
- Le masque des corps retirait les obstacles **devant** un blessé : des barreaux de grille disparaissaient (F01).
- Test artificiel : des poteaux de 8 et 16 px n'apparaissent pas sur la carte, même sans filtre.

## Temps de calcul de l'agent, un drone (2026-12-10)

ms par pas, 2000 pas. « Après » : cases des groupes gardées en mémoire, blocs de route plus refaits en urgence au
moindre mouvement d'un blessé.

| | F01 | F02 | F03 |
|---|---|---|---|
| agent total, avant -> après | 20,9 -> 17,2 | 23,0 -> 15,7 | 16,7 -> 15,0 |
| pire 5 % des pas, avant -> après | 83 -> 65 | 90 -> 59 | 64 -> 52 |
| route : distances (après) | 4,3 | 3,6 | 3,2 |
| route : large | 3,6 -> 1,8 | 5,4 -> 1,9 | 3,1 -> 1,5 |
| amas dessinés sur la carte | 1,8 -> 0,2 | 1,3 -> 0,2 | 1,6 -> 0,3 |

## Essais de carte : murs absents et décalés (2026-12-10, rien dans le code)

Rejeu à trajectoire identique. « Murs absents » : bords de vrais murs à côté de vide vu, sans case noire.

- **poids entier** : chaque sous-carte compte pour 1 dans la carte globale (0,5 aujourd'hui) ;
- **côté vu** : au recalage, ignorer les impacts qui viennent du côté opposé à celui déjà vu ;
- **doux** : même recalage, annoncé moins précis au filtre ;
- **sans** : aucun recalage.

F03 :

| Variante | Pose, médiane / p95 (px) | Murs absents (tous / fins) | Cases noires à plus de 4 px | Recalage, ms/pas |
|---|---|---|---|---|
| actuel | 3,6 / 9,6 | 15,0 / 21,5 % | 3,6 % | 1,0 |
| poids entier | 3,3 / 9,3 | 11,5 / 18,5 % | 3,7 % | 1,0 |
| côté vu | 3,8 / 9,5 | 14,7 / 20,7 % | 2,9 % | 2,1 |
| poids entier + côté vu | 3,8 / 9,5 | 10,3 / 15,4 % | 2,9 % | 1,7 |
| doux | 4,0 / 9,3 | 16,3 / 22,0 % | 2,2 % | 1,4 |
| poids entier + doux | 4,0 / 9,3 | 11,4 / 17,4 % | 2,1 % | 0,9 |
| sans | 5,8 / 22,4 | 22,0 / 30,3 % | 5,7 % | 0 |

F02 :

| Variante | Pose, médiane / p95 (px) | Murs absents (tous / fins) | Cases noires à plus de 4 px | Recalage, ms/pas |
|---|---|---|---|---|
| actuel | 3,7 / 9,1 | 14,8 / 12,4 % | 0,6 % | 0,8 |
| poids entier | 3,7 / 9,1 | 11,1 / 12,4 % | 0,7 % | 0,9 |
| côté vu | 3,7 / 8,7 | 14,5 / 14,3 % | 0,7 % | 2,0 |
| poids entier + côté vu | 3,7 / 8,7 | 10,7 / 14,3 % | 0,8 % | 1,7 |
| doux | 4,2 / 11,6 | 16,2 / 26,7 % | 0,3 % | 1,5 |
| poids entier + doux | 4,2 / 11,6 | 12,7 / 26,7 % | 0,4 % | 0,8 |
| sans | 4,6 / 13,5 | 23,5 / 29,5 % | 2,5 % | 0 |

Les murs fins de F02 sont peu nombreux (105 points) : leur colonne est bruitée.

**Choix** (utilisateur) : poids entier + doux, appliqué au code.

## Recalage entre drones sans GPS (2026-12-25)

`cross_link` (4d, écarté plus haut car jugé avec GPS) a été repris pour les zones sans GPS. Localisation des 10 drones
rejouée hors ligne avec leur radio, trajectoires enregistrées. Erreur de pose sans GPS, 95e centile, px :

| Cas | Avant | Boucles et odomètre réparés | Avec le recalage entre drones |
|---|---|---|---|
| F03, graine 7, 2 parties | 35 | 21 | 12 |
| F02, GPS coupé à l'est de x = -350, 2 parties | 32 | 22 | 13 |

- **Ce qui bloquait la version 4d sans GPS** : l'incertitude était prise à l'origine du repère de l'autre drone (à 700 px de
  là, 10 px annoncés au lieu de 4, refus au-delà de 6), et les murs devaient déjà se recouvrir avant le recalage.
- **Glissement le long des couloirs** : la courbure locale du recalage y voit une position nette. `_slide_cov` essaie les
  décalages dans toute la fenêtre et en tire la covariance. Sur F02, moins de 1 % des liens sortent de deux fois
  l'incertitude annoncée. Aucune règle propre aux couloirs.
- **Coût hors ligne** : 0,3 à 0,5 ms par pas et par drone en moyenne, pointe de 30 à 40 ms au pas d'un recalage (4 rejeux à la fois).
- **Limite** : sur une grande zone sans GPS ni radio, personne n'a de carte sûre à offrir et le gain est faible.

**Le même défaut avec GPS** (F01 graine 3, porteur lent dans le couloir du haut). Le recalage du scan sur ma propre sous-carte
se croyait précis dans l'axe du couloir : il retenait le filtre local, qui comptait 64 px quand le drone en faisait 142. Le GPS
n'entre pas dans ce filtre, seulement dans le graphe, où le lien entre deux nœuds (10 pas) est donné à 0,5 px + 1 % : il
rattrape donc lentement. Avec `_slide_cov` dans ce recalage aussi, rejeu de ce porteur, pas 1500 à 3200, deux tirages : 95e
centile 27 -> 12 px, maximum 33 -> 16 px. Sur F03 et F02 hors ligne, rien ne change (11 et 12 px sans GPS).

**Parties complètes**, version finale contre main (0e111da), toutes zones, une partie par ligne. Erreur de pose de tous les
drones, 95e centile puis maximum, px ; calcul en ms par pas et par drone, 4 parties à la fois :

| Partie | Score main -> branche | Sans GPS | Avec GPS | Calcul |
|---|---|---|---|---|
| F01 graine 3 | 94,12 -> 95,11 | - | 13,1 / 68 -> 8,4 / 19 | 22,8 -> 24,4 |
| F02 graine 1 | 85,40 -> 85,44 | - | 10,2 / 20 -> 8,3 / 18 | 19,7 -> 22,0 |
| F03 graine 7 | 94,59 -> 95,87 | 29,6 / 46 -> 8,9 / 19 | 11,9 / 47 -> 7,3 / 18 | 19,0 -> 21,1 |

Le score varie d'une partie à l'autre à réglages égaux (main, F01 graine 3 : 95,85 puis 94,12 ; F03 graine 7 : 93,44 puis 94,59, avec
des versions de main un peu différentes) : le gain de score reste à confirmer, celui de position est net.
