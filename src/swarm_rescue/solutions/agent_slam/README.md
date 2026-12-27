# agent_slam : nouvel agent (localisation, carte, carte sémantique, planification, conduite)

> **État au 2026-12-24 (à lire avant le reste).** Ce document est la **conception** écrite le 2026-12-10 ; ses §§ 5 à 8
> (SLAM, sémantique, route, conduite) décrivent encore bien le code. Ce qui a changé depuis : `agent_slam` joue des parties
> complètes à 10 drones (cerveau `enchere`, `brains/`), avec trafic entre drones (`forces.py`, § 9), zones diffusées
> (`diffuse.py`), régions partagées, routes annoncées (`routes.py`), fusion des blessés v2 (`wfusion.py`), portage à deux
> (`pair.py`, `carry_side.py`), fiche par drone (`fleet.py`), parking (`parking.py`) et retour de fin de partie. Les §§ 9.2,
> 10.4 et 12 sont périmés et portent un bandeau. Où trouver quoi : [`docs/README.md`](../../../../docs/README.md) (point
> d'entrée), [`docs/REGLAGES_SLAM.md`](../../../../docs/REGLAGES_SLAM.md) (variables `SLAM_*`),
> [`docs/OUTILS.md`](../../../../docs/OUTILS.md) (lancer, vidéo de debug, boîte noire), [`docs/BUGS_OUVERTS.md`](../../../../docs/BUGS_OUVERTS.md),
> [`docs/carte_agent/LISEZMOI.md`](../../../../docs/carte_agent/LISEZMOI.md) (graphe de l'agent, une fonction = un nœud).

Plan écrit le 2026-12-10, mis à jour avec ce qui a été codé. État étape par étape : § 12 (périmé, voir le bandeau). Mesures et essais ratés :
`perf/slam/RESULTATS.md`. **Depuis le 2026-12-24, c'est l'agent soumis** (`my_drone_eval.py`). L'ancien agent
(`solutions/swarm/` et `solutions/drone.py`) reste dans le dépôt : **il faut le garder** (repli et comparaison).

En bref (10/12) : un drone seul se localise, cartographie, trace sa route, vole sans contact et suit les blessés. La com de la
carte marche à 10 drones.

---

## 1. Les buts

1. **Une pose précise** avec GPS, sans GPS, en portant, et qui ne se perd pas après un choc.
2. **Une carte en 3 px**, aux murs fins et qui ne se décalent pas d'un passage à l'autre.
3. **Une carte sémantique** (pièces, couloirs, portes, passages étroits), base commune pour les règles de
   circulation, la dépose, l'exploration et les postes.
4. **Une planification en deux passes** dont le coût dépend peu de la taille de la carte.
5. **Aller vite** : pas de plafond fixe à 4 px/pas. La vitesse est limitée par la physique, par ce que le drone voit
   et par les autres drones, pas par prudence générale.
6. **Coût de calcul** : pas plus que l'ancien agent, environ 5 ms par drone et par pas pour la carte.

---

## 2. Ce que le simulateur impose

Chiffres lus dans le code du simulateur (`simulation/`) et mesurés par l'ancien agent.

### Capteurs

| Capteur | Ce qu'il donne | Bruit |
|---|---|---|
| Lidar | 181 rayons sur 360° (tous les 2°), portée 300 px | blanc, σ 2,5 px, sur tous les rayons |
| Odomètre | distance, direction, rotation du dernier pas | distance σ 0,2 px ; direction σ 8° ; rotation σ 1°/pas |
| Commande de rotation | vitesse angulaire = commande x 0,176 rad/pas | écart au modèle 0,07°/pas (hors choc et portage) |
| GPS | position | erreur lente AR(1), σ 5 px, corrélée sur environ 50 pas |
| Boussole | cap | erreur lente AR(1), σ 4°, corrélée sur environ 50 pas |
| Sémantique | blessés, drones, centre de secours ; 35 rayons, portée 200 px | distance à la surface + 2,5 px |

- Une **zone sans GPS coupe aussi la boussole**. Il ne reste que l'odomètre, la commande et le lidar.
- Le **blessé porté est invisible au lidar**. Les autres drones sont visibles. Une épave ne l'est plus.
- À 300 px, deux impacts lidar voisins sont à 10 px l'un de l'autre.

### Physique

- Le drone se déplace dans toutes les directions, sans avoir à tourner. Vitesse : `v = 0,95 v + 0,55 u`, avec u
  (avant, latéral) dans le disque unité.
- Vitesse max : **11 px/pas** sans blessé, **3,6 px/pas** en portant (masse x3, poussée 0,18).
- Distance d'arrêt à pleine poussée : **environ 60 px depuis 11 px/pas** (13 pas), environ 22 px depuis 3,6 px/pas en
  portant.
- Le blessé est accroché par un pivot, il se balance. Ce couple fausse la rotation en portant.
- **Murs** : 6 px d'épaisseur partout. Droits sur certaines cartes ; obliques et ronds sur d'autres (suites de
  segments de 29 px et plus, jusqu'à 17 angles sur une carte). Quelques boîtes. Murs qui disparaissent en cours de
  partie. Blessés qui bougent.
- **Contact** (mur, boîte ou drone) : 1 point de vie, au plus 1 tous les 30 pas, 40 points au départ. La vitesse du
  choc ne compte pas.
- Corps du drone : 12 à 17 px du centre selon la direction (forme du dessin).

### Calcul

0,2 s par pas pour 10 drones, soit 20 ms par drone pour tout. Ce que coûte l'ancien agent, poste par poste, et la
règle de budget : § 11.

---

## 3. Ce qu'on reprend de l'ancien agent, ce qu'on laisse

| Ancien | Décision | Pourquoi |
|---|---|---|
| Modèle de mouvement mesuré (`estimator.py`) | **repris** dans le filtre de prévision | il est bon (cap à 0,07°/pas hors choc) |
| Détection de choc (désaccord odomètre / commande) | **reprise** | elle déclenchera la recherche large du recalage |
| Masquage des drones et blessés dans les scans (`perception.py`) | **repris** | sinon ils deviennent des murs |
| Carte en couches additionnées, 8 px, jamais corrigée | **laissée** | murs épais et décalés |
| Recalage Hector local (`scanmatch.py`) | **laissé** | se fait piéger après un choc, pas de fermeture de boucle |
| Coins de mur (`landmarks.py`) | **laissés pour l'instant** | rares ou faux sur les murs ronds |
| Carte topologique (`topo.py`) et passages (`keypoints.py`) | **idées reprises, calcul refait** (§ 6) | recalculée sur toute la carte tous les 40 pas, liée à la grille 8 px |
| Dijkstra sur toute la grille (`pathing.py`) | **remplacé** par les deux passes (§ 7) | coût qui grandit avec la carte |
| Plafond `v_cruise = 4 px/pas` | **retiré** (§ 8) | |

### Pourquoi l'ancienne carte a des murs épais et décalés

1. Un scan est écrit avec la pose du moment. Si la pose est corrigée plus tard, les anciens scans restent mal placés.
2. Une couche par drone, additionnées : chaque drone a son propre biais, donc sa propre version des murs.
3. Des cases de 8 px pour des murs de 6 px : un mur à cheval sur deux cases fait 16 px.
4. Le recalage ne cherche qu'autour de la pose prévue, sans fermeture de boucle.
5. En portant, le cap ne vient plus que de l'odomètre (1°/pas).

---

## 4. Vue d'ensemble

```
capteurs
   │
   ├─► prévision (filtre de Kalman : odomètre, commande, GPS, boussole)
   │        │
   │        ▼
   ├─► recalage scan -> sous-carte (lidar)  ──►  graphe de poses  ◄── fermetures de boucle
   │                                                  │
   │                                                  ▼
   │                                   carte globale 3 px (assemblage des sous-cartes)
   │                                                  │
   │                         ┌────────────────────────┼─────────────────────────┐
   │                         ▼                        ▼                         ▼
   │               carte sémantique          passe 1 : graphe de portes   couches d'objets
   │          (pièces, couloirs, portes)      (coût vers toutes les cibles) (blessés, zones)
   │                         │                        │
   │                         └──────────►  passe 2 : route fine 3 px  ◄────────┘
   │                                                  │
   │                                                  ▼
   │                                  profil de vitesse + suivi (LQR)
   │                                                  │
   └──────────────────────────────►  filtre de sécurité (lidar brut)  ──►  commande
```

Fichiers (un rôle par fichier) :

| Fichier | Rôle |
|---|---|
| `drone.py` | seul fichier qui touche au simulateur |
| `config.py`, `schema.py` | paramètres, formats de données |
| `predict.py` | filtre de prévision |
| `scanmatch.py` | recalage d'un scan sur une sous-carte |
| `submap.py`, `posegraph.py`, `gridmap.py` | sous-cartes, graphe de poses, grille 3 px |
| `slam.py` | un pas de localisation et de carte, carte globale |
| `tracks.py`, `isolated.py` | blessés et drones suivis, petits groupes en doute |
| `semantic.py` | carte sémantique |
| `route.py` | route en deux passes |
| `motion.py`, `curve.py`, `control.py` | trois contrôleurs et le filtre de sécurité |
| `base.py` | réunit SLAM, route et conduite |
| `explore.py`, `brain.py` | mission d'essai (explorer, revoir) ; `brain.py` = base + cerveau solo (compatibilité) |
| `body.py`, `handling.py`, `brains/` | base de l'agent (exécute), main (seule maîtresse de la saisie et de la dépose, événements) et cerveaux interchangeables : `brains/auction.py` met toute mission aux enchères (explorer, chercher, livrer, poser), `enchere` est le cerveau de base (`PLAN_CERVEAU.md`, `docs/AUDIT_UNIFICATION_AGENT_SLAM.md` étape 7) |
| `carry_side.py` | côté du blessé porté (devant / derrière) et bascule derrière -> devant en route : décisions pures (option `SLAM_CARRY_SIDE`, `auto` par défaut depuis le 20/12 ; plan `conception/portage_deux_drones_plan_2026-12-18.md`, § 7) |
| `world.py` | mémoire partagée : blessés, drones, centre de secours, épaves de tous |
| `frontiers.py` | frontières en morceaux de 60 px, jugées sur l'inconnu derrière ; jamais hors du terrain (`size_area`) ni dans le centre de secours (contour partagé par `world.py`) |
| `net.py` | com de bas niveau : données à propriétaire et révision, résumés, relais (remplace `comm_map.py`) |

---

## 5. Localisation et carte : SLAM à graphe avec sous-cartes

Principe de Cartographer (Google) et de slam_toolbox, références actuelles en SLAM lidar 2D, réécrit en numpy,
scipy et cv2.

### 5.1 Prévision

Petit filtre de Kalman : odomètre, modèle de commande (repris de l'ancien), GPS et boussole quand ils marchent.
Il donne la pose de départ du recalage et son incertitude.

### 5.2 Recalage de chaque scan sur la sous-carte en cours (3 px)

- **En temps normal** : Gauss-Newton sur un champ de vraisemblance (sous-carte lissée), depuis la pose prévue.
  Moins de 1 ms.
- **Après un choc, ou si le recalage devient mauvais** : recherche par grille sur une fenêtre de positions et
  d'angles (méthode d'Olson, de grossier à fin), puis Gauss-Newton. Elle ne se fait pas piéger par un mauvais
  minimum.
- **Test d'ambiguïté** : si une direction est mal fixée (couloir droit, mur en arc de cercle), elle reçoit une
  grande incertitude et le filtre n'y corrige presque rien.
- **En portant** : le recalage donne le cap à chaque pas, donc la dérive de l'odomètre ne s'accumule plus. Pas de
  modèle du balancement du blessé.

### 5.3 Sous-cartes

Une grille 3 px de 900 x 900 px centrée sur la pose de sa création, attachée à un nœud du graphe. Une nouvelle
sous-carte s'ouvre quand le drone est à plus de 75 px de la dernière ou après 60 scans ; une sous-carte est finie à
150 px ou 120 scans. Un scan est inséré tous les 8 px ou 3° (ou 10 pas). La carte globale est l'assemblage des
sous-cartes. Quand une pose est corrigée, sa sous-carte bouge d'un bloc : les vieux scans suivent la correction.

### 5.4 Graphe de poses

- Un nœud tous les 10 pas et à chaque nouvelle sous-carte : 200 nœuds sur 2000 pas.
- Liens : mouvement mesuré en local entre nœuds successifs (incertitude qui grandit avec les pas sans recalage),
  fermetures de boucle.
- GPS et boussole sur chaque nœud, avec leur **biais AR(1) en variables** (modèle exact du simulateur, biais gelé
  quand le capteur est coupé) : le graphe moyenne le biais au lieu de le subir.
- Optimisation par Gauss-Newton creux (scipy) tous les 20 pas et après chaque fermeture, sur une **fenêtre** des 40
  derniers nœuds ; complète tous les 400 pas ou quand une fermeture contredit nettement le graphe. Pondération robuste
  (Cauchy) contre une fausse fermeture.
- Coût indépendant de la taille de la carte et de la durée de la partie.

### 5.5 Fermeture de boucle

Tous les 20 pas, recherche par grille (±30 px, ±6°) du scan sur la plus proche des anciennes sous-cartes finies (à
moins de 250 px). Acceptée seulement si le score est net et la géométrie non ambiguë (direction la moins bien fixée à
moins de 3 px).

### 5.6 Cas difficiles

- **Pas de relocalisation globale** : le drone part toujours de la base avec le GPS et sa pose est suivie en continu, il
  n'est jamais « perdu » n'importe où. Le vrai risque est un **faux recalage après un choc** (tourné et poussé par un
  autre drone, en zone sans GPS) : le recalage local se cale sur le mauvais mur. Parade : recherche par grille bornée
  par l'incertitude connue, et contrôle de cohérence (un recalage qui contredit l'odomètre et les recalages suivants
  est retiré).
- **Corps qui bougent** : drones et blessés masqués dans les scans (repris de l'ancien).
- **Murs qui disparaissent** (portes) : une case vue libre récemment l'emporte sur une sous-carte ancienne.
- **Libre** : éventail plein jusqu'à 80 px, puis le long des rayons seulement ; un scan ne libère jamais les cases
  voisines de ses propres impacts.
- **Option directions de murs** : si la carte a deux directions de murs nettes, comparer celles du scan donne un cap
  qui ne dérive pas. Coupée sinon (cartes à murs ronds). Bonus, pas une pièce du système.

### 5.7 Carte globale 3 px

Log-odds en 3 px. Mur de 6 px = 2 cases. Environ 200 000 cases sur une carte de 1700x1100 (400 Ko par drone).
Assemblage **incrémental** (étape 4b) : une sous-carte n'est replaquée que sur sa zone utile, et seulement si son
contenu ou sa correction a changé ; son ancienne contribution est retirée d'abord. Les zones replaquées sont notées
pour que la carte sémantique (et plus tard la passe 1) ne recalcule que là. Une sous-carte reçue d'un autre drone
entre de la même façon (§ 10.3).
Une grille 6 px se tire par regroupement 2x2 si un calcul veut moins de cases.

### Alternatives écartées

| Méthode | Pourquoi non |
|---|---|
| ORB-SLAM | fait pour des images de caméra ; on n'a pas de caméra |
| Filtre particulaire (GMapping) | coût multiplié par le nombre de particules |
| KISS-ICP | pas de fermeture de boucle ; point à point marche mal avec 180 points bruités |
| Hector en 3 px | les erreurs de pose deviennent plus visibles, rien ne les corrige après coup |
| Coins et segments comme base | rares ou faux sur les murs ronds |

---

## 6. Carte sémantique

### 6.1 Ce que fait l'ancien agent

- **`topo.py`** : sur la carte fusionnée en 8 px, distance au mur (l'inconnu compte comme libre) ; noyaux de pièce =
  cases à plus de 48 px d'un mur (`topo_room_core`) ; noyaux étendus sans traverser les murs ; le reste = couloirs ;
  interfaces entre régions = passages, avec leur largeur ; arbre depuis la base.
- **Recalcul** sur toute la carte tous les 40 pas (`topo_period`, environ 8 ms), au même pas pour tous les drones.
- **Mode plan** (`teamplan.py`) : un drone par pièce ouverte, dépose derrière la porte côté pièce parente, frontières
  rangées par région.
- **Mode tasks** : la carte topologique sert à travers **`keypoints.py`**. Passages classés par largeur : « un »
  (moins de 50 px, un seul drone à la fois), « deux » (moins de 70 px, pas de croisement avec un porteur), « large ».
  Utilisés par l'évitement (`brain_avoid.py` : croisement impossible, places pour céder), le sens de circulation, les
  points d'attente (`brain_tasks.py`).
- **Limites** : un seul seuil (48 px) décide pièce ou couloir ; recalcul de toute la carte ; dépend de la grille
  8 px ; les identifiants changent quand la carte grandit (en partie corrigé par `_inherit_ids`).

### 6.2 Ce que je propose : segmentation par squelette

C'est la méthode qui sort en tête de la comparaison de Bormann et al. (2016) sur la segmentation de pièces.

1. **Squelette de l'espace libre** (l'inconnu compte comme libre), avec la **distance au mur** en chaque point. En
   cases de 6 px (regroupement 2 x 2 de la carte 3 px), limité aux abords du libre déjà vu.
2. **Points critiques** : sur le squelette, là où la distance au mur passe par un minimum local nettement plus bas
   que de chaque côté. Ce sont les **portes** et les **étranglements**. D'un seul côté, l'autre restant étroit sur
   60 px : **entrée de couloir**.
3. **Bouts de mur** (fin de pièce) : un mur droit s'arrête et, dans son prolongement, un mur perpendiculaire le
   ferme. La coupe prolonge le mur jusqu'à l'autre, quelle que soit la distance (jusqu'à 300 px). Ces passages sont
   trop larges ou trop peu marqués pour la règle des points critiques. Ils comptent pour la fin de pièce et de zone
   et pour la pose des victimes.
4. **Lignes de coupe** : la plus courte entre les deux bords, mesurée en 3 px (largeur exacte à 3 px près). Elles
   découpent le **libre déjà vu** en **régions** (par l'inconnu, une région déborderait derrière un mur pas vu).
5. **Classement des régions** par leur forme, sans seuil unique : couloir = long et étroit, à largeur presque
   constante (le long du squelette) ; pièce = le reste ; petites régions recollées à leur voisine.
6. **Passages** classés par largeur, comme l'ancien (« un », « deux », « large »). Les seuils sont recalculés à
   partir de la taille du drone et de son enveloppe en portant.
7. **Régions ouvertes** : celles qui touchent l'inconnu (à explorer).

Identifiants stables : une région garde celui de l'ancienne région qu'elle recouvre le plus, un passage celui de
l'ancien passage le plus proche (moins de 15 px).

**Si la nouvelle méthode ne marche pas mieux** sur le banc (§ 11), on reprend celle de `topo.py` en 3 px et par blocs.

### 6.3 Couches d'objets et de zones

Sur la même carte : blessés (avec classe normal / mobile), centre de secours, zone de retour, zones sans GPS, sans
radio, mortelles. Une région peut porter ces informations (« pièce sans radio »).

### 6.4 Entrées et sorties de zone, dans la carte topologique

Les zones sans radio (et sans GPS) sont **détectées par le drone lui-même** : la radio (ou le GPS) se coupe ou revient
entre deux pas. Le bord de la zone est entre ces deux poses.
- Si une **ligne de coupe** de la carte sémantique (porte, étranglement) croise le trajet près de ce point, c'est
  elle l'entrée : la porte reçoit l'étiquette « entrée de zone sans radio », et les régions de l'autre côté sont
  marquées « sans radio ».
- Sinon (bord de zone au milieu d'une pièce), on ajoute une **ligne de coupe virtuelle** le long du bord, qui coupe
  la région en deux. Le bord se précise à chaque nouveau passage (chaque passage donne un point du bord).
- Les entrées sont des arêtes du graphe des régions comme les portes : la planification et les règles de circulation
  les voient de la même façon (attendre à l'entrée, se compter dedans, cf. `docs/com_sans_radio.md`).
- Même mécanisme pour les zones sans GPS ; les zones mortelles sont repérées par les épaves, comme dans l'ancien
  agent.


### 6.5 Régions partagées, fusionnées, et graphe depuis la base (`semantic_regions.py`)

- **Partage** : chaque drone publie dans le flux « petit » une seule donnée `("reg",)` qui contient toutes ses régions
  (type, aire, centre, largeur, ouverte ou non, cases connues, étiquettes, passages voisins, cases de 48 px occupées).
  Elle est remplacée quand elle change (au plus tous les 20 pas).
- **Fusion** : deux régions de deux drones sont la même si leurs cases se recouvrent (une région ouverte peut n'être
  qu'un morceau de l'autre). Jamais deux régions du même drone dans un groupe. Identifiant commun `gid` = le plus petit
  (drone, id local) ; description = celle du drone qui a vu le plus de libre ; étiquettes = union ; les régions que seuls
  les autres ont vues deviennent des nœuds de plus. Les coupes, elles, s'améliorent par les blocs (§ 6.3, inchangé).
- **Graphe** (`sem.graph`, `sem.graph_local`) : nœuds = régions fusionnées, une arête par passage, poids = distance à
  vol d'oiseau centre -> passage -> centre. Depuis la base : plus court chemin, nombre de passages, chemin
  (`dist`, `hops`, `path`). Une pièce à plusieurs entrées donne des cycles (`cycles`).
- **Mesure** : `python perf/slam/swarm_bench.py --map MapMedium02 --n 10 --steps 1500 --regions` (`perf/slam/regions_bench.py`).
  M02, 10 drones : identifiant fusionné identique chez les drones reliés 99-100 % (identifiant local : 50 %), même
  partition 99-100 %, mêmes nœuds et arêtes 100 % ; précision sur mes points identique au local (98 % des paires, 86 % des
  coupes de référence retrouvées), couverture de la référence 91 % -> 97 %.

### 6.5 Calcul par blocs et partage (étape 4b)

Le coût ne doit pas grandir avec la taille de la carte.
- **Blocs** de 96 px (16 x 16 cases de 6 px). Un bloc est refait seulement si sa carte a changé : au moins 4 cases
  nouvellement connues, ou 8 cases qui passent de libre à mur ou l'inverse, depuis son dernier calcul. Il est refait
  avec une marge de 210 px pour voir les passages qui le traversent. Une zone finie (autour de la base, pièces
  fouillées) n'est plus recalculée.
- **Où chercher** : la carte globale 3 px est replaquée sous-carte par sous-carte, seulement là où une sous-carte a
  changé ; ces zones sont les seules relues par la sémantique.
- **Résultat rangé par bloc**, même vide : passages (sorte, extrémités de la coupe, identifiant). Identifiant tiré de
  la position (clé de 15 px), donc le même chez deux drones qui voient la même porte ; en cas de conflit, le plus
  petit gagne.
- **Partage** (§ 10) : un bloc reçu est posé tel quel. Le receveur refait seulement sa grille (libre, distance,
  squelette), pas la recherche de passages, la partie chère.
- **Reste global** : le recollage des régions (composantes connexes sur toute la carte), quelques ms ; à rendre
  local si la grande carte le demande.

Mesures : `perf/slam/RESULTATS.md`, étape 4b.

### 6.6 Ce qui s'en servira

Passe 2 (sens de circulation, garder le milieu, ralentir aux portes), points de dépose, exploration par pièce,
places d'attente aux portes (§ 9.2), postes de la com sans radio (`docs/com_sans_radio.md`), répartition des tâches plus tard.

---

## 7. Planification en deux passes (`route.py`)

**Intention** : le coût dépend peu de la taille de la carte, et un passage étroit n'est jamais raté.

**Comment c'est fait** (la passe 1 n'utilise pas les portes de la carte sémantique, contrairement au plan) :

- **Passe 1** : grille 6 px découpée en blocs de 96 px (méthode HPA\*). Entre blocs voisins, des points de passage ;
  dans chaque bloc, les distances sont gardées. Un Dijkstra donne le coût vers **toutes** les cibles.
- Un bloc n'est refait que si sa carte a changé. La refonte est paresseuse (tous les 20 calculs), sauf si un obstacle
  neuf arrive sur la route.
- **Passe 2** : Dijkstra en 3 px dans une bande autour des 250 premiers px. La route est gardée telle quelle (pas de
  lissage : il coupait les murs).
- **Coûts** : proximité des murs, inconnu plus cher, blessés suivis contournés. Puis trois prix bien séparés, du moins
  au plus cher : passage où le corps ne tient pas (`TIGHT`), case de zone interdite (`ZONE`), mur (`WALL`).
- **Portant un blessé, le chemin connu d'abord** (`UNKNOWN_CARRY`) : 1 px d'inconnu vaut 60 px de détour connu. À vide, le
  facteur reste 4 : un explorateur peut tenter un raccourci. Avant le 26/12, un porteur payait aussi 4, et partait dans un
  couloir jamais vu et sans issue plutôt que par le chemin déjà vu (F01, blessé du coin en bas à droite).
- **Une route ne traverse jamais un mur** : une cible qui l'exige est refusée. Avant le 25/12, mur et zone avaient le même
  prix, et un drone pris dans une zone étirée le long d'un couloir partait à travers le mur, plus mince (F01 graine 3).
- **Pris dans une zone interdite** (le corps la touche, `in_zone`) : la route en sort par le côté libre le plus proche,
  cherché dans une fenêtre d'au moins 192 px, puis va au but. Une place libre minuscule fermée par la zone n'est pas une
  sortie. Hors d'une zone, on n'y entre jamais, même coincé contre un mur.
- **Aucune route** : `set_goal` rend `False`. La route d'avant est abandonnée si un mur ou une zone la ferme. Sans but, un
  drone pris dans une zone en sort quand même (`Navigator.leave_zone`), puis attend dehors.
- **Position tombée dans un mur** (erreur de position) : la route part du côté d'où venait le drone.
- Calcul tous les 5 pas.

- **Rouler à droite** (`_keep_right`, après la route) : dans un passage (largeur en travers de la marche ≤ 120 px),
  la route passe sur la ligne du milieu, arrondie, puis est décalée à droite de la marche d'un demi-drone + 2 px. Mur
  trop près (moins de 15 px du centre) : on revient vers le milieu d'autant. Couloir d'un drone : une seule route.
  Pièces : route inchangée. Image hors ligne : `perf/slam/lanes_png.py`.

Pas fait : enveloppe du blessé porté, portes fermées remontées à la passe 1.

Les triangles ont été écartés : il faudrait extraire des polygones propres d'une grille bruitée.

---

## 8. Vitesse et contrôleur

**Intention** : pas de plafond fixe à 4 px/pas. La vitesse est limitée par la physique (11 px/pas, 3,6 en portant),
par ce que le drone voit (pouvoir s'arrêter avant) et par les virages.

**Comment c'est fait** : contrôleurs au choix (`Navigator(controller=...)`, variable `SLAM_CTL` pour l'agent).

| Option | Principe | État |
|---|---|---|
| `pilotes` (par défaut) | le contrôleur par défaut (forces entre drones et murs vus `forces.py`, poussée ; dernier frein `guard.py`, § 9.1 ; les mêmes pour tous) ; seul le suivi de la ligne et le cap changent selon le pilote (`pilots.py`) : `porteur` si un blessé est tenu devant, `remorque` s'il est tenu derrière (`nav.carry_side`, posé par la main, `carry_side.py`), `sprint` si `nav.fast`, `rapide` sinon ; `SLAM_PILOT` impose le pilote sans blessé | -14 % de pas sur MapBouchon01 (un drone), cap vers la ligne devant |
| `ancien` | les mêmes couches avec le pilote `ancien` partout, porté compris : suivi de route et filtre de sécurité (`motion.py`), comme avant | le moins cher (0,3 ms/pas) |
| `courbe` | route lissée, vitesse selon la courbure | essai : plus lent en zone connue |
| `mpc` | conduites candidates simulées avec la physique exacte (`control.py`) | 6 à 10 ms/pas |

Le drone tourne son avant vers le sens de la marche (la carte n'en souffre pas) ; avec `pilotes`, vers la ligne un peu devant.

Pas fait : tables selon le portage, profil de vitesse calculé sur toute la route, suivi LQR.

**Côté du blessé porté** (`SLAM_CARRY_SIDE`, `config.CARRY_SIDE`, décisions dans `carry_side.py`, appel dans
`handling.Hand._carry_side`) :

| Valeur | Principe |
|---|---|
| `devant` (défaut) | comme avant : blessé devant, demi-tour sur place après la saisie s'il n'est pas du côté de la route (~30 pas) |
| `derriere` | remorque (pilote `remorque`) jusqu'à la fin, demi-tour à l'arrivée : bancs seulement |
| `auto` | à la saisie, le côté qui ne demande pas de rotation ; en remorque, **bascule en marche** vers devant au premier tronçon droit (`FLIP_LEN` 100 px) assez large (`FLIP_WIDTH` 70 px mur à mur) sans drone à moins de `FLIP_CROWD_R` 80 px ; forcée à 150 px de la fin ; un décoincement change de côté ; la place de dépose ne saute pas de face dans les 80 premiers pas (`DROP_HYST`) |

Mesures `auto` contre `devant` (18/12) : `hand_bench` 4 cartes x 5 graines, -10,5 pas par portage (médiane -5), 81 sauvés
contre 77, mêmes pv ; parties complètes M02 (graines 3, 7, 11, toutes zones), dernier sauvetage 1728 -> 1243, 1771 ->
1499, 1240 -> 1190 ; F02 (graines 7, 11), dernier dépôt 5548 -> 5024, 5291 -> 4678, somme des portages -20 % et -8 %,
19/20 des deux côtés. Une partie par graine : la partie entière diverge dès la première saisie. Outils : `perf/portage2/outils/` (lots, comparaison, `portages.py` sur les boîtes noires).

**Saisie sur la face avant** (19/12). La liaison de la pince se fige dans le repère du drone au moment de la saisie
(simulateur, `grasper.py` : pivot à 0,7 du chemin drone -> blessé) : un blessé pris de biais reste sur un coin du drone
tout le portage, la charge est de travers et la chaîne à deux fait un V. `Hand._grasp` ne ferme donc la pince que nez
face au blessé (`GRASP_ALIGN` 0,2 rad), et tourne à distance (`HOLD_OFF` 40 px) tant que ce n'est pas le cas. Le
relèvement est lu sur les rayons sémantiques du pas (`sem_bearing`) : la piste du blessé lisse et traîne de 10 à 20° au
contact. `hand_bench` 4 cartes x 5 graines : angle de prise médian 13° -> 4°, p90 22° -> 10°, pire 61° -> 19° ; approche
+0,4 pas en moyenne.

**Portage à deux** (`SLAM_PAIR`, **actif par défaut depuis le 20/12**, `SLAM_PAIR=0` le coupe ; `pair.py`, plan `conception/portage_deux_drones_plan_2026-12-18.md`) : un drone au
repos (idle ou retour) près d'un porteur se propose ; le porteur prend le mieux placé (derrière lui dans la file d'abord) ;
l'aide saisit le blessé par l'arrière, dans l'axe de la route, nez face à lui (mêmes règles que ci-dessus), et pousse ;
le porteur passe au profil à deux (`ACC_PAIR`, `V_MAX_PAIR`). Le porteur garde le blessé en remorque pour laisser son
côté libre à l'aide ; à 110 px de la fin il lâche et s'écarte, l'aide finit **en poussant**, sans tourner devant le
centre. Une aide qui n'a pas accroché à 260 px de la fin est rendue : le porteur seul bascule avant le centre. Banc :
`perf/portage2/pair_bench.py --real --side auto` (les deux drones = l'agent).

Loi de l'aide en main (`Pair.help_step`, état `tient`). Elle ne voit plus le blessé (la pince le rend invisible aux
capteurs) et W, estimé par le porteur, est à ~10 px près (30° au contact) : la chaîne est jugée par sa face de prise
(cap + angle de prise lu aux rayons sémantiques juste avant) et la direction du porteur. Pousser une charge accrochée
par le nez est instable (caddie poussé par une corde) : cap tourné vers le porteur, poussée dans l'axe et **moins que
le porteur ne tire** (nulle à 42 px du porteur, pleine à 52 : chaîne tendue, sinon elle se tasse en V et les deux
drones se touchent), écart doux des murs (pas de filtre de sécurité, il freinerait), lâcher si la chaîne plie (35° ou
porteur à moins de 38 px, 4 pas de suite). Mesures (19/12) : banc, portage saisie -> sauvé seul / à deux, droit 322 ->
267, coude 370 -> 342, pièce 239 -> 230, créneaux pas d'accroche ; MapPortage01 graines 1, 3, 7, 11, 13 : dernier
sauvetage 905 -> 893, 889 -> 855, 915 -> 884, 959 -> 918, 955 -> 844, score meilleur sur les 5, mêmes pv.

Virages accrochée (20/12). La distance et la direction du porteur sont lues aux rayons sémantiques (le blessé tenu ne
les arrête pas : face du porteur + 13 px) ; les positions des deux SLAM différaient de 5 à 12 px et la poussée
s'éteignait après chaque virage. Quand la trace du porteur (ses positions tous les 4 px) tourne à ma place de plus de
0,15 rad, loi « virage » : face de prise le long de la trace, retour doux vers ma place sur elle, pliée seulement au-delà
de 0,9 rad. L'aide ne lâche plus que pour un demi-tour (2 rad sur 120 px). Prise permise à 80 px d'un virage (200
avant : jamais sur les créneaux), dans l'axe de la trace du blessé. Le porteur retire son annonce en fin de portage :
l'aide finit « porteur arrivé » (sur F02, presque toutes les fins « radio » étaient ça). Banc, saisie -> sauvé seul /
à deux : droit 322 -> 259, coude 370 -> 340, pièce 239 -> 208, créneaux 472 -> 441, 0 décrochage. MapPortage01 :
9 aides sur 10 accrochées jusqu'au relais ; dernier sauvetage 858 / 817 / 902 / 834 / 806 (seul 905 / 889 / 915 / 959 /
955). F02 g7 / g11 / g3 : 4355 / 4671 / 4952 (seul 4547 / 5413 / 4131). Relais : le porteur lâche aussi si l'aide qui
tenait vient de se retirer (sinon les deux tenaient le même blessé devant le centre). Aide hors de la route d'un porteur
qui pousse encore : elle le suit sur sa trace (90 px) au lieu d'attendre. Chaîne tassée : l'aide recule.

Un seul propriétaire (24/12). M02 graine 11 : le porteur jugeait l'aide « trop tard » à 260 px et l'oubliait, elle
accrochait un pas après, et les deux tiraient le même blessé jusqu'à la fin (5/6 sauvés, 75,7). Maintenant le blessé est
au **porteur** jusqu'à ce qu'il retire son annonce ; il ne lâche que si une aide vient de dire « je tiens » ; l'aide ne
livre qu'après ce retrait, et ouvre la pince si elle n'entend plus le porteur ou s'il ne la reconnaît pas. Plus de
« trop tard » : l'aide peut accrocher jusqu'au relais (110 px), et celle qui tient est l'aide, choisie ou pas. Tests :
`tests/agent_slam/test_pair.py`.

Déclencheur, arrêt et choix de l'aide (25/12). Analyse de F03 : quand un drone était entre l'aide choisie et le porteur, 0
aide sur 9 avait accroché en 150 pas, contre 18 sur 42 sinon ; et un porteur contre un mur ne se décoinçait jamais tant
que son aide restait à côté. Règles, sans cas particulier de carte :
  - **aider est une mission de l'enchère**, comme explorer ou prendre un blessé (Alexandre, 26/12) : tâche "a", clé = numéro du
    porteur (`brains/auction.py`, `Pair.tasks`). L'offre est un coût de chemin (`Pair._cost` : jusqu'à l'arrière du blessé, plus
    `ON_WAY` par drone dessus, plus `AHEAD` devant la chaîne) et le porteur garde la plus basse tant que personne n'a accroché. Un
    drone au repos qui arrive entre l'aide et le porteur prend donc la mission ;
  - **elle vient après toutes les autres**, et une nouvelle aide part si elle vaut le coup (`Pair.worth`, 26/12) : chance que
    ce porteur finisse la partie x pas gagnés à deux - pas que coûtent les PV risqués (`RISK`). Seul le dernier blessé compte
    pour la vitesse. La chance compare l'arrivée du porteur à celle des autres porteurs et des tâches annoncées à l'enchère
    (`arrivals` : un blessé à prendre compte 1, une zone en exploration `FIND_P`), à `LAST_T` pas près. Deux porteurs presque
    ex aequo se la partagent, donc les deux peuvent être aidés. Plus de « personne n'explore », ni de route minimale. Un
    porteur hors radio compte par sa dernière annonce. Partie, l'aide ne refait pas ce calcul ;
  - **pas d'accroche sur un blessé replié** (`Pair.folded`, 26/12) : la liaison est un point fixe du blessé, qui garde son
    orientation. Pris d'un côté puis tiré de l'autre, son centre est à 11 px du porteur au lieu de 27, et la chaîne fait 38 px
    au lieu de 54 : les deux drones se touchent (F02 g2 : 6 PV) et vont à 2,0 à 2,4 px/pas, moins vite qu'un porteur seul.
    L'aide attend derrière que la route remette le blessé à la traîne ; replié en cours de route, elle lâche . Pas
    d'accroche sous 15 px, elle lâche sous 12. La place du blessé tenu (`pilots.Load`) part de la distance de contact, connue
    (`GRASP_D`), et non de la piste : 4 px trop courte, elle faisait passer pour replié un blessé bien placé ;
  - **le cerveau continue de choisir pendant l'aide, même accrochée** : pour une tâche de coût inférieur à `HELP_LEAVE` (800 px),
    deux décisions de suite, l'aide ouvre et part ; le porteur tient et continue. Pas juste avant le relais. Jamais d'aide en
    zone sans communication ;
  - le **progrès** du porteur est la route restante qui raccourcit (`Hand._progress`), plus sa position. Bloqué `STALL_T`
    pas, il renvoie son aide et n'en reprend pas avant d'avoir avancé (`Pair._alone`) ; il se décoince ensuite même avec
    un drone tout près (`UNSTICK_JAM`) ;
  - **double saisie** : sans radio, deux drones qui voient le même blessé y vont tous les deux, et le simulateur les laisse
    le saisir ensemble. Celui qui voit un autre drone de l'autre côté de sa charge depuis la saisie (`TWIN_T` = 10 pas) le
    sait ; une règle de direction que chacun calcule seul en fait lâcher un des deux (`Hand._twin_step`).

**Point ouvert : l'aide accroche trop tard, ou jamais** (Alexandre, 24/12 ; pas corrigé, à traiter plus tard). Une aide à
vide va plus vite qu'un porteur : elle ne devrait avoir de mal ni à le rattraper, ni à saisir le blessé. Or :
  - sur 6 parties avec zones (M02 graines 11 à 15, F01 graine 11, code d'avant le 24/12), 28 aides sont parties et
    **6 seulement ont accroché**, une par partie. Les autres finissent par « radio » (13), « porteur arrivé » (6) ou
    « tâche » (3) ;
  - une accroche tardive ne fait rien gagner : banc droit, pince retenue exprès, accroche à 260 / 194 / 125 px de la fin
    -> sauvé au pas 467 / 466 / 473, contre 462 quand le porteur finit seul et 426 avec une accroche tôt (613 px).

À regarder d'abord (hypothèses, lues dans `Pair.help_step`, pas mesurées) : l'aide doit atteindre un point d'attente à
70 px (`WAIT`), à la vitesse du porteur et en ligne droite (`straight`), avant de glisser à 3 px/pas au plus ; elle
referme seulement dans l'axe (`AXIS_TOL`, `GRASP_ALIGN`), et recommence après `SLIDE_MAX` pas ; devant la chaîne, elle
s'écarte et attend. À mesurer : le temps passé dans chaque état, et la cause de chaque aide sans accroche.

**À faire : un pilote dédié au portage à deux** (demande d'Alexandre, 20/12). Aujourd'hui le porteur à deux garde le
pilote de remorque avec un profil de vitesse « à deux » (`ACC_PAIR` 0,275, `V_MAX_PAIR` 5,5 : seule la physique est
changée) et l'aide ne fait que pousser dans l'axe. Un pilote écrit pour la chaîne (porteur + blessé + aide : trajectoire
suivie par la chaîne entière, virages pris à la vitesse de la chaîne, freinage commun) pourrait aller théoriquement
jusqu'à 30 % plus vite. Mesuré aujourd'hui, saisie -> sauvé sur le banc : droit 322 -> 259, coude 370 -> 347, créneaux
472 -> 436 ; sur F02, dernier portage 1667 -> 1519 (g7) et 1566 -> 1386 (g11) pas.

---

## 9. Collisions et sécurité

### 9.1 Un drone face aux murs

Un contact coûte 1 point de vie quelle que soit la vitesse : le but est zéro contact.

**Fait** :
- la route garde ses distances aux murs (§ 7) ;
- un **dernier frein** (`guard.py`, 26/12, demande d'Alexandre : peu tolérant aux chocs lents et simples à éviter, sans
  immobiliser ni freiner quand il n'y a rien) : la commande (avant, latéral, rotation) est changée le moins possible pour que le
  corps ne touche rien. Il est à la sortie de l'agent (`Body.act`), donc tout y passe : pilote, main, parking, aide en approche.
  Seule l'aide accrochée n'y passe pas (elle pousse la chaîne, `pair.py`) ;
- il juge la **vraie forme** du drone (`guard.BODY`, le contour du simulateur : 12 à 13 px sur les côtés, 16,3 aux coins, tourné
  comme lui) contre les impacts lidar du pas : ni carte, ni position, ni radio. Un autre drone est vu avec sa vraie forme aussi,
  puisque ce sont les rayons posés sur lui ;
- il juge le **vrai mouvement** (`guard.motion_model`). Tourner fait avancer un coin. Et **avec un blessé tenu, tourner pousse le
  drone de côté**, presque autant que sa poussée latérale : il pivote autour de la prise. C'était la cause de la plupart des
  chocs lents des porteurs contre un mur après la PR 46 (F01, F02, G01 : le porteur tournait à 3 à 6 px d'un mur) ;
- il compte le **vrai freinage** (`guard.stop_push`) : un porteur qui pousse de côté se met à tourner, et cette rotation lui reprend
  un tiers de sa poussée. Compté trop fort, il touchait le bout de mur près du centre en déposant (F01) ;
- **il ne freine pas pour rien** : un solide que la marche laisse de côté ne limite que l'écart vers lui (longer un mur, passer une
  porte ou un bout de mur). Une porte de 40 px se passe en 26 pas au lieu de 41 avec l'ancien filtre (`motion.safety`, un rond de
  18 px) ;
- coincé entre deux murs, l'écart manquant est partagé entre eux ; entre un mur et un drone qui arrive, **le mur l'emporte**
  (`FIRM`) : le drone freine et s'écarte aussi, le mur jamais (F03 graine 1 : 2 PV perdus en reculant dans un mur) ;
- derrière un drone qui s'éloigne, le frein compte la distance d'arrêt des deux : un porteur freine trois fois moins bien que le
  drone à vide qu'il suit (M02 graine 3 : il lui rentrait dedans quand l'autre s'arrêtait contre un mur) ;
- un mur vu est une **droite** (`motion.wall_faces`, commun au frein et aux forces), pas une suite de rayons : un rayon se
  trompe de 2,5 px, la droite de moins de 1. Les scans des 5 derniers pas sont moyennés (`guard.Scans`), ramenés à la place du
  drone par sa vitesse et sa rotation : sans cela, un bout de mur était vu 2 px trop loin une fois sur trois. Ces impacts
  débruités doivent être vraiment sur la droite (`BAND`, `ROUGH`), sinon elle est à cheval sur les deux faces d'un coin et la
  pointe est vue 3 à 4 px trop loin (F01 et F02, 3 PV perdus). Rejoués avec 324 poussées : 52 chocs avant, 4 après, 0 avec le vrai freinage ;
- contre un bout de mur, la droite de ce mur ne compte que si elle me sépare vraiment de lui (`SURE`) ; tous mes coins sont
  surveillés, car tourner en amène un autre ;
- la commande n'est bornée qu'après ce frein : la poussée qu'un mur refuse sert à avancer ;
- le centre de secours et les blessés au sol n'y comptent pas (les toucher ne coûte rien, la route les contourne) ; un blessé porté
  est approché jusqu'au contact, pas plus : son porteur est juste derrière. L'aide qui ferme la pince (`Pair.touch`) peut toucher
  le blessé qu'elle prend, pas son porteur : freinée, elle restait à 36-39 px de lui et n'accrochait plus ;
- glisser le long d'un mur ou d'un drone est l'affaire des forces (9.2). Tests : `tests/agent_slam/test_guard.py`.

Aucun point de vie perdu sur les boucles d'essai des trois finales. (Écrit le 10/12 : les drones entre eux sont traités depuis, voir 9.2.)

### 9.2 Drones entre eux : des particules qui glissent (`forces.py`)

Demande d'Alexandre (25/12/2026) : pas de places d'attente ni de tour de rôle, un seul système, « des particules qui
glissent les unes sur les autres, poussées par une force sur leur chemin » ; la priorité est une différence de force ;
l'arrêt complet doit rester rare.

- **Contact** : tout ce qui est solide repousse, d'autant plus fort que l'écart est petit. Un porteur est deux disques, son
  corps et le blessé. La force est la même des deux côtés. L'écart jugé est celui qui restera après le freinage
  (`forces.stop_dist`, d'après la vitesse de rapprochement) : à l'écart seul, la force venait trop tard, et deux drones d'un
  convoi se touchaient encore à 2 ou 3 px/pas quand le premier ralentissait (M02, 27 points de vie perdus en 8 parties).
  Le freinage compté est celui des deux drones, trois fois plus faible pour un porteur, et mes coins comptent (`body_reach`).
- **Priorité** : chacun divise la force reçue par celle avec laquelle il tient sa route (`forces.DRIVE`) : repos 0,5 ;
  explorateur et retour 1 ; vers un blessé 1,5 ; porteur 3, un peu plus près du but ; portage à deux 4. L'écart se
  resserre jusqu'à ce que le plus faible recule. Personne n'a besoin de savoir qui est l'autre : ni radio, ni numéro.
- **Glissement** : la marche perdue de face est rendue de côté, dans le même sens de rotation pour les deux. Deux forces
  égales face à face ne s'annulent donc pas. Il commence avant le contact, d'après la rencontre prévue.
- **Murs vus** : ils repoussent aussi (à moins de 24 px du centre), chacun une fois, comme une droite : dans un passage à la
  largeur du drone (45 px, couloir du haut de F01), les deux murs s'annulent au milieu et la poussée va vers l'avant. La part de la route qui entre dans un
  mur suit le mur. De face (bout de mur), il glisse vers le côté dégagé. Ces murs écartent aussi la route elle-même, comme un élastique
  (`forces.bend`, 40 px au plus, vite oublié) : sans cela, une route fausse le ramenait contre le mur à chaque pas.
  L'écart est toujours de côté, jamais le long de la route : gardé après le tournant d'un bout de mur, il croyait le drone déjà
  de l'autre côté et le tenait contre le mur (F01 graine 7, entrée du couloir du haut). Le drone se situe
  sur la route avec sa vraie position (`DriveIn.real`) et suit la voie, pas le raccord que le calcul refait vers elle (`pilots.lane`).
- **Freiner et compter les coins devant un mur** (26/12) : comme entre drones, l'écart jugé est celui qui restera après le
  freinage (12 px au plus : au-delà, c'est un virage déjà prévu par le pilote). Le corps est un carré : un coin tourné vers
  le mur dépasse (`forces.body_reach`, 16,4 px au lieu de 14) et y pousse plus fort, sans le faire sentir de plus loin.
- **Pas de demi-tour sur place** (`pilots.turn_err`) : un drone seul pousse et voit autant dans tous les sens. Sans blessé à
  prendre ou à porter (`Navigator.nose`), le côté le plus proche de la route mène : il tourne d'au plus 45° et reste droit
  dans un couloir étroit. Avant, son nez suivait sa marche, et une route qui s'inversait le faisait tourner de 180° dans les
  39 px du couloir du haut de F01. Les trois ensemble : 12 points de vie perdus sur 8 parties de F01, au lieu de 21.
- **Aide d'un porteur** (`nav.mate`) : seule exception, elle vient au contact du blessé, donc ne repousse pas le porteur.
- **Repos** : un garé n'a pas de route, tout contact le déplace ; sa place le rappelle (`parking.magnet`).

Remplace : la file `Q`, « glisser à droite » (`give_way`), la poussée au repos (`idle_push`), la répulsion propre au parking
et le glissement du filtre de sécurité. Le dernier frein (`guard.py`, 9.1) reste derrière.

**Limite connue** : dans un passage à un seul drone, deux forces égales face à face restent bloquées ; `Body._stuck` finit par
changer de but. Tests : `tests/agent_slam/test_forces.py`. Réglages : en tête de `forces.py`.

**File** (`forces.follow`, 26/12, demande d'Alexandre : des drones espacés, qui n'essaient pas trop de se doubler, sans attendre
derrière un garé, et sans radio). Avant les forces, la vitesse du pilote est réduite derrière un drone qui va dans mon sens :
- **qui** : vu par mes capteurs, devant moi, à moins de 45 px de *ma route* (pas de ma marche : il compte encore après un virage)
  ou en passe de la rejoindre d'ici 15 pas (M02 graine 4 : deux drones se rejoignaient de biais devant la zone mortelle) ;
- **et qui roule** : pas du tout compté sous 1,8 px/pas, pleinement à partir de 3 (30 et 50 % de ma vitesse, comptée 6 px/pas au
  plus). Un garé, un drone bloqué ou qui saisit n'est donc jamais une tête de file. Comparé aux 11 px/pas que le pilote demande en
  ligne droite, un explorateur à 3 ou 4 passait pour lent et se faisait doubler. Un porteur ne compte que pour un autre
  porteur : à vide, je le double comme avant, les forces le contournent ;
- **à quelle distance** (`file_gap`) : 8 pas de réaction (4 pas de silence avant de comprendre qu'il est mort, la radio, la route)
  plus la distance de freinage, plus les deux corps : environ 95 px à 5 px/pas. S'il meurt dans une zone mortelle, j'ai la place
  de m'arrêter ;
- **jamais d'arrêt** : trop près, je garde au moins la moitié de sa vitesse, l'écart se creuse en roulant. L'ancienne file `Q`
  prenait la vitesse du premier, même nulle : c'est ce qui la bloquait ;
- **côte à côte** : l'avance le long de la route, plus 0,3 px par px à droite, est de signe opposé pour les deux drones. Un seul
  ralentit, sans se parler (M02 graine 4 : deux morts entrés à 5 pas d'écart) ;
- **pas** pendant une manœuvre sans route (saisie, dépose, place de parking), ni pour un porteur et son aide (`nav.alone`).

`SLAM_FILE=0` la coupe (essais). Mesures (27/12, banc rapide et une partie filmée, mêmes graines sans / avec : M02
graines 1 à 4, F01 graine 3, F02 graine 2, F03 graine 1) : suivis trop serrés pour s'arrêter, 45 % -> 14 % ; dépassements entre drones
pareils, 79 -> 39 ; pas-drone à l'arrêt près d'un autre en voulant rouler, 2899 -> 2267, presque tous au parking ; vitesse en
exploration, 4,73 -> 4,60 px/pas ; score moyen, 93,9 -> 94,3, tout l'écart vient de M02 graine 4 (2 morts -> 1) ; 0 PV perdu des
deux côtés. Rejouée sur la vraie trajectoire de cette double mort, la file arrête le second drone à 25 px de la zone.

**Limite** : deux drones qui arrivent par des côtés opposés ne sont pas une file, la règle n'y fait rien.

#### Avant : l'ancien agent et la proposition du 10/12 (historique, non retenue)

**Ce que fait l'ancien agent** (`brain_avoid.py`, 656 lignes, plus `pathing._lanes`, le stationnement et le
freinage du contrôleur) :
- à chaque pas, il prévoit les rencontres sur les routes annoncées ;
- il applique des priorités par rôle (porteur d'abord) et fait serrer à droite ;
- si le croisement est impossible, il cherche une place au vol (Dijkstra local) ;
- dans une file, il règle sa vitesse sur celui de devant.

Ça marche, mais tout se décide en aval, au dernier moment, et chaque règle en corrige une autre.

**Ton idée** :
- éviter les collisions surtout par le lidar et la sémantique ;
- et par des routes qui se séparent : la route aller un peu écartée de la route retour partout ;
- dans les passages étroits, au milieu, un seul drone à la fois ;
- la com ne fait que compléter.

| Point | Ce qui est bien | Ce qui serait mieux |
|---|---|---|
| Routes séparées partout | Deux drones qui se croisent sur leurs voies ne se gênent pas : rien à décider, aucun message. | Décalage selon la largeur : demi-largeur - rayon - marge, plafonné (22 px dans l'ancien `_lanes`). Dans une grande pièce, un petit décalage fixe suffit : pas de mur pour s'aligner. |
| Milieu et un seul drone dans les passages étroits | Évite le cas le plus cher de l'ancien agent : deux drones nez à nez dans un couloir. | Le seuil vient de la classe du passage (`un` : moins de 50 px). En classe `deux`, deux voies tiennent : pas d'attente. |
| Lidar et sémantique d'abord | Marche aussi sans radio. | « Qui passe en premier » demande quand même une règle commune (point 2 ci-dessous). |

**Proposé** (faire le travail en amont, dans la route) :
1. **Voies dans la passe 2** :
   - coût d'écart à une ligne à droite du milieu, partout ;
   - pas de voie dans un passage `un` : le coût de proximité des murs garde au milieu (une voie de décalage nul
     faisait zigzaguer l'ancienne route).
2. **Passage `un` réservé** :
   - chaque drone annonce la suite des passages de sa route, avec ses heures d'entrée et de sortie (§ 10.4) ;
   - règle commune : le premier arrivé passe ; un porteur passe d'abord si l'écart est petit ; à égalité, le plus
     petit identifiant ;
   - l'autre attend à la **place d'attente** de son côté.
3. **Places d'attente** tirées de la sémantique, une fois par porte :
   - de chaque côté, hors de l'axe du passage, à environ 40 px ;
   - rangées dans le bloc avec le passage, donc partagées comme lui ;
   - elles remplacent la place cherchée au vol.
4. **Sans radio** : le premier vu dans le passage (lidar, détecteur de drones) passe, l'autre attend à sa place.
5. **File** dans le même sens : vitesse réglée sur celui de devant (lidar, et sa vitesse annoncée).
6. **Filtre de sécurité** (couche 3) : les drones y sont des impacts lidar ; avec la vitesse annoncée, on anticipe.
7. **Stationnement et dépose** : places fixes en bord de pièce, hors des axes entre passages (sémantique).

Pas repris :
- la prévision des rencontres sur toutes les routes à chaque pas ;
- les places cherchées au vol ;
- les voies réservées aux porteurs.

---

## 10. Plusieurs drones : communication

**Intention** : tous les drones ont la même carte, aux mêmes endroits, avec les mêmes identifiants de portes. Les
positions, les tâches et les postes viendront au-dessus.

### 10.2 La radio du simulateur (détail : `docs/radio.md`)

- Portée 250 px, coupée en zone sans radio. Ni perte, ni limite de taille : ce n'est pas une radio physique.
- Délai d'un pas si le paquet est fabriqué dans `define_message_for_all`.
- **Ce qu'on optimise** : le nombre de pas avant qu'une donnée arrive, et le calcul. Pas la taille.
- **Pièges** : le receveur obtient le même objet que l'émetteur (tout envoyer figé) ; un message vide est jeté.
- **Interdit** : `sender.position` et `comms_in_range`.

### 10.3 Une seule carte

Chaque drone garde une seule carte, faite de ses sous-cartes et de celles des autres (compressées, environ 2 ko).
Quand un drone corrige une de ses poses, sa sous-carte est replaquée chez tous : pas de murs doublés. L'ancien agent
additionnait une couche par drone, d'où des murs épais.

### 10.4 Ce qui circule

> **Tableau périmé (2026-12-18).** Les blessés (`w_pres`, `w_abs`), les routes (`route`), les garés (`park`), les régions
> (`reg`), les portes, les épaves et les soupçons circulent. Liste des canaux : `net.py` et
> `docs/AUDIT_UNIFICATION_AGENT_SLAM.md`, § 3.2 (qui ne cite pas encore `route`, `park` et `reg`).

Chaque donnée a un propriétaire et une révision. Chacun annonce ce qu'il a, les voisins envoient ce qui manque, tout
drone relaie. Rien ne se perd hors de portée.

| Donnée | État |
|---|---|
| sous-cartes et corrections de poses | fait |
| sémantique, bords de zone | fait |
| blessés (fixe ou mobile, position, trajectoire) | à faire, la mémoire du drone est prête (§ 12) |
| état et suite des passages de la route | à faire (étape 7c) |

### 10.5 Cohérence

Seul le propriétaire modifie une donnée. Pour la sémantique, décrite par plusieurs drones, la description faite sur le
plus de cases connues gagne.

### 10.7 L'étage carte (`net.py`, `slam_comm.py`)

`comm_map.py` a été remplacé par `net.py` (PLAN_CERVEAU.md, étape 1) : compteur de révisions par flux, plus de limite
de 16 drones, relais désigné, balise (position, vitesse, porte, GPS) dans chaque paquet.


Codé et mesuré (`perf/slam/RESULTATS.md`, étapes 4c). Deux recalages différents entre drones :

- `cross_register` place la carte de l'autre sur la mienne, sans toucher à ma pose. **Coupé** (`xreg_per_step = 0`) : avec
  GPS il n'y avait presque rien à corriger.
- `cross_link` corrige **ma pose**, **seulement sans GPS** (`xd_on`). Chaque sous-carte part avec la variance de position
  de son auteur (16 px² avec GPS, puis +0,25 px² par px parcouru). Tous les 10 pas au plus, un drone sans GPS prend la
  sous-carte proche d'un drone mieux placé que lui, la recale sur la sienne, et en tire une position absolue dans son graphe.
  L'incertitude du lien vient de tous les décalages qui collent presque aussi bien (`_slide_cov`) : petite quand les murs
  fixent la position, grande dans la direction qu'ils ne fixent pas. Sans cela, le lien glissait le long des couloirs en
  se croyant précis. Mesures : `perf/slam/RESULTATS.md`, § Recalage entre drones sans GPS.

### 10.8 À décider ensemble

La règle de passage des passages étroits (§ 9.2), la priorité des porteurs, le plafond de calcul par paquet.

---

## 11. Mesures

**Banc de rejeu, un drone seul** (`perf/slam/`) : l'ancien agent pilote, on enregistre capteurs, commandes et vraie
pose ; on rejoue hors simulateur. Parties sans fenêtre.

| Carte | Pour quoi |
|---|---|
| MapIntermediate01 (800x500, zone sans GPS) | essais simples et comparaisons rapides |
| MapMedium02 (1113x750, zones sans GPS et sans radio) | plus grand, zone sans GPS ; une version avec chocs provoqués |
| Finales 2025-26 n°1, 2, 3 (1700x1100) | essais larges ; n°2 a des murs ronds, n°3 une zone sans GPS |
| MapGrande01 | coût de calcul sur grande carte |

Le GPS peut aussi être coupé au rejeu, sur toute la partie, pour tester le pire cas.

**Ordre de travail** : d'abord une approche qui marche, ensuite l'optimiser. Une bonne idée n'est pas abandonnée
parce que sa première version est lente.

| Mesure | Comment |
|---|---|
| Erreur de position | médiane et 95e centile, avec GPS / sans GPS / en portant |
| Erreur de cap | médiane et 95e centile |
| Murs | part des cases mur à moins de 3 px d'un vrai mur ; épaisseur moyenne |
| Décalage entre passages | écart du même mur vu à deux passages |
| Choc | pas avant de retrouver une pose juste |
| Carte sémantique | portes trouvées contre portes vraies (carte tirée des vrais murs) ; changements d'identifiants dans le temps |
| Planification | temps par appel, selon la taille de la carte ; longueur de route contre l'optimum |
| Conduite | temps de trajet, vitesse moyenne, contacts |
| Calcul | ms par pas, moyenne et pire cas |

Référence : l'ancien estimateur rejoué sur les mêmes enregistrements.

**Budget de calcul** (référence : ancien agent, parties avec radio et toutes les zones, 6 parties par carte, ms par
pas pour les 10 drones, médiane) :

| Carte | Carte, total (dont sémantique) | Plan et chemins | Estimation et radio | Contrôle | Pas complet |
|---|---|---|---|---|---|
| Finale 02 | 22 (7) | 46 | 64 | 44 | 276 |
| Finale 03 | 26 (5) | 48 | 55 | 39 | 212 |
| Medium 02 | 28 (11) | 25 | 55 | 54 | 218 |

Règle : le **total** de ce que fait le nouvel agent doit rester sous le total de ce qu'il remplace dans l'ancien, pas
poste par poste. Ce qu'il remplace : carte (lidar, recalage, sémantique), estimation (EKF, amers), plan et chemins,
contrôle, soit environ 110 ms par pas pour 10 drones plus la part estimation. Ces chiffres varient du simple au
double avec la charge du PC : comparer sur la même machine quand c'est possible.

---

## 12. Étapes

> **Tableau d'état périmé (2026-12-18).** Fait depuis : étapes 6b (suivi des blessés, fusion v2), 7 et 8 (agent complet à
> 1 puis 10 drones, cerveau `enchere`), unification (`docs/AUDIT_UNIFICATION_AGENT_SLAM.md`,
> § 11). Le tableau ci-dessous est l'état du 10/12, gardé pour l'histoire ; l'état actuel : `docs/BUGS_OUVERTS.md`.

Chaque étape a un critère de passage mesuré sur le banc (`perf/slam/`). Bilan de chaque étape faite :
`perf/slam/RESULTATS.md`. Ordre de travail : d'abord une version qui marche, ensuite l'optimiser.

**La com suit chaque mécanisme.** Quand un mécanisme est fini pour un drone, une étape « c » le rend partageable
entre drones, avant de passer au suivant. Ainsi la com est écrite pour des données qui ne bougent plus, et chaque
mécanisme est testé à plusieurs avant qu'on empile le suivant dessus.

**Un drone pour développer, plusieurs pour la com.** Les mécanismes (étapes 5, 6, 7) se développent et se mesurent
sur un drone seul. Les étapes « c » se testent d'abord à 2 ou 3 drones choisis (conditions contrôlées, `--ids` du
banc), puis à 10.

| # | Étape | État |
|---|---|---|
| 0 | Banc de rejeu | **fait** |
| 1 | Prévision et recalage sur sous-carte | **fait** |
| 2, 2b | Graphe de poses, fermeture de boucle, temps | **fait** (4 à 7 ms/pas) |
| 3 | Robustesse (choc, portage, murs qui disparaissent) | **fait** ; défauts de carte à reprendre (voir plus bas) |
| 4, 4b | Carte sémantique, par blocs | **fait** |
| 4c | Com de la carte | **presque fait** : reste le coût à 10 drones (4c.5) |
| 5 | Passe 1 et coût vers les cibles | **fait autrement** : par blocs, pas par portes (§ 7) |
| 6 | Passe 2, contrôle, sécurité | **en partie** : aucun contact ; pas de profil de vitesse ; vitesse non comparée à l'ancien |
| 6b | Suivi des blessés | **codé, en essai** ; pas d'états pris / sauvé |
| 7 | Agent complet, un drone, contre l'ancien | à faire |
| 5c, 7c | Com des passages bouchés, des positions et trajets | à faire |
| 8 | Agent complet à 10 drones | à faire |

### Étape 4c en détail

| # | Quoi | Mesure |
|---|---|---|
| 4c.0 | **Banc à 10 drones** : partie où l'ancien agent pilote les 10 drones ; on garde les capteurs de chacun, les vraies poses, et qui entend qui à chaque pas. Rejeu hors simulateur avec une radio simulée (portée 250 px, délai 2 pas, zones sans radio). | enregistrements m02 et f01 (zone sans radio), f03 (sans GPS) |
| 4c.1 | **Protocole** : paquet par pas ; données à propriétaire et révision ; résumé par vecteurs de versions ; relais par tous ; flux par priorité ; budget par paquet ; données figées à l'envoi. Repris de `swarm/comms.py`, allégé. Puis nouveauté des sous-cartes (neuve d'abord, § 10.7). | octets par paquet, délai de propagation |
| 4c.2 | **Sous-cartes** : compression 4 bits, envoi des finies, corrections de poses d'ancre ; chez le receveur, plaquées dans la carte unique, gardées compressées. | murs justes / faux et épaisseur, 10 drones contre 1 |
| 4c.3 | **Décalage par drone** : recalage croisé entre sous-cartes qui se recouvrent ; poids de la sous-carte reçue selon l'incertitude. **Essayé, coupé** (presque rien à corriger avec GPS, faux recalages, 7-19 ms/pas). | écart des mêmes murs vus par deux drones, sans GPS |
| 4c.4 | **Sémantique et zones** : blocs avec leur nombre de cases connues (le plus renseigné gagne) ; entrées de zone en données à propriétaire. **Fait** : m02 98 % des passages et 90 % des identifiants communs ; f01 53 % / 40 %. | mêmes passages, identifiants et régions chez tous |
| 4c.5 | **Coût et fluidité** : temps de com et de carte par pas pour 10 drones ; pics étalés. | dans le budget (§ 11) |

Ensuite, en bonus si le temps le permet : se recaler sur les sous-cartes des autres quand le GPS manque (§ 10.3).

### Suivi des blessés (6b) : comment c'est fait

- **Pistes** (`tracks.py`) : le capteur sémantique reconnaît, le lidar donne la position. Au-delà de 200 px, un petit
  groupe de points à la place prévue recale la piste.
- **Fixe ou mobile** : un mobile avance à environ 1 px par pas, en allers-retours. Un fixe ne glisse pas.
- **Mémoire** : un blessé confirmé n'est jamais oublié. Perdu de vue, il garde sa dernière position et sa
  trajectoire, pour le signaler aux autres.
- **Relâché**, un blessé repart en ligne droite vers le point de trajet qu'il visait (sa place pour un fixe), sans
  contourner les murs. Il pousse aussi pendant qu'on le porte.
- **Petits groupes en doute** (`isolated.py`) : cachés de la carte tant qu'on ne les a pas vus à moins de 140 px.
  Sans rien reconnaître : c'est un mur (certaines cartes ont de petits obstacles pièges).

### Carte : ce qui a été corrigé, ce qui reste

- **Corrigé** : au-delà de 80 px, un scan ne libère que le long de ses rayons. L'éventail plein effaçait les murs
  fins tombés entre deux rayons (7 px d'écart à 200 px, 10 à 300). Murs absents divisés par 1,6 à 2.
- **Reste** : plus de noir mal placé (le libre nettoie moins) ; murs de 10 à 13 px pour 6 px (9 à 10 px même avec
  les positions vraies : bruit du lidar) ; un mur glisse d'une case quand une correction de pose déplace sa
  sous-carte (le levier est la pose, pas la carte).
- **Essayé sans gain** : replacer les sous-cartes sans interpolation ; verrou des murs déjà posés ; ignorer au
  recalage les murs vus de l'autre côté ; filtre d'amas par la forme sur la carte assemblée.

### Pour un agent de base, avant l'essaim

1. **Mission** : `brain.py` a encore sa propre liste de blessés, sans les pistes.
2. **Sauvetage, une routine à part** (comme dans `swarm/`) : saisir (même un mobile), porter, déposer, finir en zone
   de retour. La version actuelle bloque parfois à la dépose. Cartes de test : départ avec un blessé en main, et sans.
3. **Carte** : le noir mal placé et la précision de la pose (ci-dessus).
4. **Mesure** contre l'ancien agent sur des parties complètes (étape 7).

Calcul d'un drone seul : 15 à 17 ms par pas. À 10 drones, serré pour la limite de 200 ms.

---

## 13. Risques

- **Temps de calcul en Python de la recherche par grille** : elle ne tourne qu'en cas de besoin ; les optimisations
  du graphe seront étalées entre drones pour ne pas tomber toutes au même pas.
- **Fausse fermeture de boucle** dans un couloir ou le long d'un arc : test d'ambiguïté et pondération robuste.
- **Squelette bruité** (petites branches parasites) : élagage par longueur et par distance au mur ; repli sur la
  méthode de `topo.py` si besoin.
- **Vitesse élevée et pose fausse** : la marge suit σ de la pose, et le filtre de sécurité travaille sur le lidar
  brut, qui ne dépend pas de la pose.
