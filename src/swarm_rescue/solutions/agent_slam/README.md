# agent_slam : nouvel agent (localisation, carte, carte sémantique, planification, conduite)

Plan de départ, écrit le 2026-12-10. **Fait : étapes 0 à 3** (banc de rejeu, SLAM à sous-cartes, graphe de poses et
fermetures de boucle, temps de calcul, robustesse), **étapes 4 et 4b** (carte sémantique, calcul par blocs, échange de blocs) ; résultats et
bilans dans `perf/slam/RESULTATS.md`, vues PNG par `perf/slam/snapshots.py`. L'ancien agent (`solutions/swarm/`) reste intact et
reste celui du concours tant que celui-ci ne le bat pas.

Pour l'instant : **un drone seul**. Prochaine étape (4c) : la com de bas niveau pour la carte, la sémantique et les
zones (§ 10, § 12). Position, trajet et circulation viendront après la conduite (étape 7c).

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

Découpage en fichiers prévu (un rôle par fichier, comme `swarm/`) :

| Fichier | Rôle |
|---|---|
| `drone.py` | seul fichier qui touche au simulateur |
| `config.py` | tous les paramètres, commentés |
| `predict.py` | filtre de prévision |
| `scanmatch.py` | recalage scan -> sous-carte (recherche par grille + Gauss-Newton) |
| `submap.py` | sous-cartes 3 px |
| `posegraph.py` | graphe de poses, optimisation, fermeture de boucle |
| `gridmap.py` | carte globale 3 px, assemblage, cases modifiées par bloc |
| `semantic.py` | carte sémantique |
| `coarse.py` | passe 1 |
| `fine.py` | passe 2 |
| `motion.py` | profil de vitesse, tables selon le portage, suivi |
| `safety.py` | filtre de sécurité, gestion des contacts |
| `brain.py` | ordre des étapes d'un pas, missions |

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
- **Murs qui disparaissent** : une case vue libre récemment l'emporte sur une sous-carte ancienne.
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

## 7. Planification en deux passes

### Passe 1 : graphe de portes par blocs (méthode HPA\*)

- La carte est découpée en blocs d'environ 48 px (16 x 16 cases).
- Les **points de passage** entre blocs voisins sont calculés sur la grille 3 px : un passage étroit n'est jamais
  raté.
- Dans chaque bloc, les distances entre ses points de passage sont gardées en mémoire. Un changement de carte ne fait
  recalculer que le bloc touché.
- Un Dijkstra sur ce graphe (quelques milliers de nœuds) donne le coût vers **toutes** les cibles en une fois :
  blessés, frontières, base. La répartition des tâches en a besoin.
- Les coûts tiennent compte de la carte sémantique (porte étroite plus chère en portant, par exemple).
- L'inconnu est traversable à coût élevé, comme dans l'ancien agent.

Les triangles ont été écartés : il faudrait extraire des polygones propres d'une grille bruitée. Le squelette de la
carte sémantique est une autre base possible pour cette passe, à garder en réserve.

### Passe 2 : route fine en 3 px

- A\* dans une bande de ±30 à 45 px autour de la route de la passe 1.
- Coûts : distance aux murs, voie à droite partout sauf dans les passages « un » (§ 9.2), blessés à contourner.
- En portant : obstacles gonflés de la place du blessé qui se balance.
- Bande bouchée : on l'élargit ; si ça ne suffit pas, la porte est marquée fermée dans la passe 1 et on replanifie.
- Résultat lissé (segments droits tant que la ligne de vue est libre) pour le profil de vitesse.

---

## 8. Vitesse, trajectoire et contrôleur

### 8.1 Pas de plafond fixe

Le drone n'est plus bridé à 4 px/pas. La vitesse en chaque point de la route est **le minimum** de :

1. la **physique** : 11 px/pas, 3,6 en portant ;
2. le **freinage avant ce qu'on ne voit pas** : pouvoir s'arrêter avant le premier point inconnu ou occupé le long de
   la route (avec la marge de pose) ;
3. les **virages** : changer de direction demande de la poussée ; le profil la répartit avant et après ;
4. les **autres drones** (plus tard) : pas de vitesse max sur un tronçon qu'un autre drone peut occuper.

Conséquences :
- **Route connue où je suis seul** (revenir à la base, réexplorer une porte qui s'est ouverte) : seules les
  contraintes 1 et 3, donc **pleine vitesse** dans les lignes droites.
- **Inconnu** : la contrainte 2 limite près des angles. En pièce dégagée, le lidar voit à 300 px, bien plus que les
  60 px d'arrêt : pleine vitesse aussi.
- **En portant** : le drone connaît forcément sa route de retour (il est venu par là) ; seul plafond, la physique
  (3,6 px/pas), sauf croisement d'un autre drone.

La précision de pose et de carte gagnée (§ 5) sert ici : la marge autour des murs dépend de σ de la pose. Meilleure
pose, marge plus petite, virages plus serrés à la même vitesse.

### 8.2 Tables selon le poids et la force

Calculées une fois depuis `v = 0,95 v + a u` (a = 0,55 ou 0,18) : distance d'arrêt selon la vitesse, vitesse max
selon l'angle du virage et la place disponible, temps pour parcourir un tronçon. Avec et sans blessé.
Elles servent au profil de vitesse, à la passe 2 (un virage serré est-il faisable à cette vitesse ?), et plus tard à
l'évitement (où un autre drone peut-il être dans 10 pas ?).

### 8.3 Profil de vitesse au plus vite

Sur la route lissée : vitesse max dans chaque virage, puis un aller et un retour le long du chemin pour respecter
l'accélération et le freinage (méthode classique, quelques ms au plus, seulement quand la route change).

### 8.4 Suivi

Commande prévue par le profil, plus une correction LQR sur l'écart de position et de vitesse. Le modèle est linéaire,
le calcul est minime. Cap tenu fixe (le lidar et le sémantique voient à 360°, et ça aide l'estimation).

**Plus tard, si besoin** : commande prédictive (MPC), un petit problème quadratique à chaque pas, utile si
l'évitement entre drones demande d'anticiper des contraintes.

---

## 9. Collisions et sécurité

### 9.1 Un drone face aux murs

Un contact coûte 1 point de vie quelle que soit la vitesse. Le but est zéro contact, pas des contacts doux. Quatre
couches, de la plus lente à la plus rapide :

1. **Planification** : distance aux murs dans le coût de la passe 2 ; gonflage = corps du drone + marge selon σ de la
   pose et la vitesse ; enveloppe du blessé en portant.
2. **Profil de vitesse** : toujours pouvoir s'arrêter avant ce qu'on ne voit pas (§ 8.1).
3. **Filtre de sécurité à chaque pas, sur le lidar brut** (pas sur la carte) : la commande voulue est modifiée le
   moins possible pour garantir que le drone peut encore s'arrêter avant chaque impact lidar dans sa direction
   (méthode des fonctions barrières de contrôle, CBF). En 2D, c'est un calcul fermé, sans solveur. Murs et drones y
   sont traités pareil (les drones sont des impacts lidar). Plus tard, la vitesse des autres drones s'y ajoute
   (vélocités réciproques, type ORCA).
4. **Après un contact** (désaccord odomètre / commande) : le recalage passe en recherche large (§ 5.2), l'événement
   est noté pour les mesures, et la route est recalculée si le drone a été déporté.

Pour le moment, un drone seul : seuls les murs comptent. Les couches 1 à 3 sont écrites pour accepter des drones
ensuite, sans les changer de place.

### 9.2 Drones entre eux (proposition, à valider ensemble)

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

## 10. Plusieurs drones : communication de bas niveau

Cette couche fait partie de l'agent : **carte, positions, zones et sémantique** passent par elle. Les tâches, les
enchères et les postes restent au-dessus et s'en servent.

### 10.1 Ce que fait l'ancien agent

| Quoi | Comment (`swarm/comms.py`, `schema.py`, `fusion.py`) |
|---|---|
| Diffusion | Un paquet par pas : résumé, mon état, ce qui manque à mes voisins. Tout drone relaie tout. |
| Cohérence | Chaque donnée a un seul propriétaire et une révision ; la plus haute gagne. Résumé = vecteur de versions par propriétaire ; le voisin envoie ce qui manque, par plages complètes. Un relais est élu pour que tous ne répondent pas. |
| État | Position, vitesse, santé, mission, route à venir avec heures de passage, trace, tâche, zones (passages, liens, zones mortelles). |
| Objets | Blessés et amers : l'estimation fusionnée du propriétaire, avec covariance. Fusion chez le receveur par somme d'informations. |
| Carte | Tuiles 16 x 16 de la couche de chaque drone (8 px), 40 tuiles par pas au plus. Le receveur **additionne les couches** : une des causes des murs épais et décalés (§ 3). |

À garder :
- propriétaire unique et révision ;
- résumé par vecteur de versions ;
- relais par tous ;
- objets fusionnés avec covariance.

À changer : la carte.

### 10.2 La radio du simulateur

Diagnostic complet : `docs/radio.md`. **Il n'y a pas de simulation physique de la radio.**

- **Règles** : distance strictement sous 250 px ; ni l'émetteur ni le receveur dans une zone sans radio ; aucun des
  deux détruit. Diffusion à tous ceux à portée. Les murs ne bloquent rien.
- **Aucune limite de taille ni de débit**, aucune perte, aucun bruit (200 Mo passés en un pas).
- **Délai** : 1 pas si le paquet est fabriqué dans `define_message_for_all`, 2 pas s'il l'est dans `control` (ancien
  agent). **Nous le fabriquons dans `define_message_for_all` : 1 pas.** Un aller-retour (paquet, puis accusé par le
  résumé du voisin) prend alors 2 pas.
- **Conséquence sur l'ordre d'un pas** : les capteurs donnent les mêmes valeurs dans les deux fonctions pendant un
  même pas. Mais ce qui est calculé dans `control` (pose filtrée, carte, route) n'est pas encore à jour au moment de
  l'envoi. Pour gagner le pas, le calcul se fait dans `define_message_for_all` :
  1. `define_message_for_all` : lire les capteurs, pas du SLAM, lire les paquets reçus, publier, fabriquer le paquet ;
  2. `control` : sémantique, plan, commande, à partir de ce qui vient d'être calculé.

  À câbler ainsi dans `drone.py` (étape 7) ; le banc rejoue déjà cet ordre.

**Ce qu'on optimise donc** : pas la taille des paquets, mais
- le **nombre de pas** avant qu'une donnée arrive (fabriquer au bon moment, envoyer tout de suite ce qui est neuf) ;
- le **temps de calcul** : fabriquer le paquet, lire, décompresser, plaquer. Le « budget » du paquet (§ 10.4) est un
  plafond de calcul chez le receveur, pas une limite radio.

**Pièges** (`docs/radio.md`) :
- un message « vide » (0, [], False) est jeté sans erreur ; un tableau numpy envoyé seul fait planter la partie :
  toujours envoyer un objet `Packet` ;
- le receveur obtient **le même objet** que l'émetteur, pas une copie : tout ce qui part est figé (tuples, bytes),
  jamais modifié après l'envoi ;
- **interdit** (triche, ou exploitation d'un défaut) : `sender.position` (vraie position de l'autre drone) et
  `comms_in_range` (liste les voisins même en zone sans radio). On ne sait d'un voisin que ce qu'il envoie.

### 10.3 Garder ou non la carte des 9 autres

Ta question :
- chaque drone doit-il garder la carte des 9 autres ?
- ou seulement des données de recalage, plus des mises à jour de temps en temps, avec une carte partagée intégrée ?

| Option | Bien | Problème |
|---|---|---|
| A. Une couche par drone, additionnées (ancien agent) | simple | murs épais et décalés, 10 fois la mémoire |
| B. Intégrer chaque sous-carte reçue dans ma carte, puis l'oublier | peu de mémoire | si sa pose est corrigée plus tard (fermeture de boucle chez l'autre), impossible de la retirer : murs doublés |
| C. **Une seule carte**, faite de mes sous-cartes et des leurs ; les leurs gardées **compressées** | une seule version des murs ; correction possible | un peu de mémoire |

**Proposé : C.** Ton idée tient presque entièrement : une seule carte intégrée, des données de recalage, des mises à
jour de temps en temps. Seul ajout : garder chaque sous-carte reçue, compressée, pour pouvoir la replaquer.

- **Taille** (mesurée sur m02 et f03) :
  - une sous-carte finie fait **2,2 ko** compressée (4 bits par case) ;
  - chaque drone en finit une tous les 30 pas ;
  - 10 drones sur 2000 pas : environ 1,3 Mo en tout, rien en mémoire.
- **Pas de couche à part** :
  - la carte globale incrémentale (§ 5.7) sait déjà retirer puis replaquer une sous-carte quand sa pose change ;
  - elle plaque avec un poids (`_plaque(..., w)`) : une sous-carte d'un autre drone entre avec un poids plus faible
    si son décalage est incertain.
- **Graphe de poses** :
  - les sous-cartes des autres n'y entrent pas comme nœuds libres, sinon le coût grandirait avec l'essaim ;
  - leur pose vient de leur propriétaire, qui connaît le mieux sa trajectoire ;
  - j'estime seulement **un décalage (x, y, cap) par drone**, par recalage entre une de mes sous-cartes et une des
    siennes qui se recouvrent, de temps en temps, comme une fermeture de boucle ;
  - avec GPS, ce décalage reste petit (3 px en médiane entre deux drones, mesuré à 10 drones), avec des excursions
    du GPS jusqu'à 15 px ; il compte surtout sans GPS.
  - **Essayé (4c.3), coupé** : recalage de chaque sous-carte reçue sur une des miennes. Il ne corrige presque rien
    avec GPS (2,9 -> 2,8 px), coûte 7 à 19 ms/pas à 10 drones et ses rares faux recalages salissent la carte. Code
    gardé (`Slam.cross_register`, `xreg_per_step = 0`), à reprendre pour une carte sans GPS.
- **Bonus** : sans GPS, me recaler sur la sous-carte d'un autre drone (pièce qu'il a déjà vue) borne ma dérive.

### 10.4 Ce qui circule

| Flux | Contenu | Taille | Quand |
|---|---|---|---|
| Résumé | vecteurs de versions par propriétaire et par flux | 150 o | chaque pas |
| État | position, vitesse, σ, mission, santé, radio / GPS présents | 60 o | chaque pas |
| Intention | suite des passages de la route (identifiants) avec heures d'entrée et de sortie, et les 200 px de route fine à venir | 100 o | à chaque changement, au moins tous les 10 pas |
| Objets | blessés (estimation et covariance), zones mortelles | 30 o par objet | à chaque changement |
| Zones | passages d'entrée et de sortie des zones sans radio / sans GPS (position, sens), régions marquées | 20 o par passage | à chaque changement |
| Sous-cartes | sous-cartes finies, compressées | 2,2 ko | une fois (finie = figée) |
| Poses des sous-cartes | corrections de mes ancres qui ont bougé de plus de 1 px | 12 o par sous-carte | tous les 20 pas |
| Sémantique | blocs (§ 6.5) : passages avec identifiant, places d'attente | 30 o par passage | avec la sous-carte qui les a changés |

Priorité dans le paquet : résumé, état, intention, zones, objets, poses, sémantique, sous-cartes.

Par étape (§ 12) : résumé, zones, poses, sémantique et sous-cartes à l'étape 4c ; état, intention et objets à
l'étape 7c, quand la conduite et la détection des blessés existeront.

Les 10 drones produisent ensemble environ 0,7 ko de sous-cartes par pas. Les tailles ne comptent que comme mesure du
calcul : un plafond d'environ 4 ko par paquet (une sous-carte et demie à plaquer) étale le rattrapage d'un retard
sur plusieurs pas au lieu de tout plaquer au même pas.

Les **passages de zone** doivent circuler : ils ferment des régions. Mesuré à l'étape 4b : sans eux, un drone qui
reçoit tous les blocs trouve 6 régions sur 8.

### 10.5 Cohérence et temps de partage

- **Propriétaire** : toute donnée en a un (sous-carte, pose d'ancre, état, objet, passage de zone). Seul lui la
  modifie ; la révision la plus haute gagne. L'ordre d'arrivée, les doublons et les pertes ne changent pas le
  résultat.
- **Blocs de sémantique** : calculés par plusieurs drones.
  - Identifiant tiré de la position ; le plus petit gagne (fait).
  - Un bloc reçu remplace le mien s'il repose sur plus de cases connues.
  - Ensuite, mes propres changements le font recalculer si besoin.
- **Même carte ?** Pas exactement, mais les mêmes murs aux mêmes endroits et les mêmes identifiants. C'est ce qu'il
  faut pour se mettre d'accord sur une porte ou une place.
- **Délai** : 2 pas par saut radio. Une sous-carte traverse un essaim en chaîne de 3 sauts en 6 à 10 pas.
- **Zone sans radio** : rien ne part. À la sortie, les résumés font partir le retard dans l'ordre des priorités.

### 10.6 Coût chez le receveur

- Plaquer une sous-carte reçue : comme une des miennes (incrémental, quelques ms, une fois).
- Recalage croisé : une fois par nouvelle paire de sous-cartes qui se recouvrent, étalé dans le temps comme les
  fermetures de boucle.
- Bloc de sémantique reçu : pas de recherche de passages (mesuré : 30 ms pour 117 blocs, contre environ 100 ms à
  calculer).

### 10.7 La com de l'étage carte (`comm_map.py`, étape 4c)

La com est rangée par étages, un fichier par étage :
- **carte** (cet étage) : sous-cartes, leurs corrections, sémantique, zones ;
- **position et trajet** : étape 7c ;
- **tâches** : étape 8.

Les étages du dessus pourront reprendre le même protocole (classe `Comm`).

**À chaque pas, pour chaque drone :**
1. **Publier.** Le SLAM donne ses nouvelles données :
   - une sous-carte finie, une seule fois (compressée, avec sa correction) ;
   - les corrections de ses sous-cartes qui ont bougé de plus de 1 px, tous les 20 pas.

   Chaque donnée reçoit une révision.
2. **Recevoir.** Pour chaque donnée d'un paquet de voisin :
   - gardée si sa révision est plus haute que celle que j'ai ;
   - passée au SLAM, qui plaque la sous-carte ou met à jour sa correction.

   Le résumé du voisin est noté.
3. **Envoyer.** Je compare mon résumé à celui de chaque voisin entendu depuis moins de 5 pas. Je lui envoie ce qui
   lui manque, dans cet ordre :
   - par révisions croissantes ;
   - mes données d'abord, puis celles qui manquent au plus de voisins ;
   - le flux « petit » (corrections, zones, blocs) avant le flux « carte » (sous-cartes) ;
   - dans le plafond de 4 ko (plafond de calcul, § 10.2).

   Pendant le délai d'accusé (2 pas), je continue la plage au lieu de la renvoyer.

**Seul** (personne à portée, zone sans radio) : rien ne part. Tout reste en mémoire et part à la première rencontre,
grâce aux résumés. Rien ne se perd.

**Ton idée : « j'ai découvert cette partie, je dois l'envoyer »**
- **Déjà là en partie** :
  - par les résumés, le drone sait ce que ses voisins ont, et ne leur renvoie pas ;
  - ses propres données passent en premier.
- **Mieux, à faire (suite de 4c.1)** : juger la **nouveauté** d'une sous-carte quand je la publie, c'est-à-dire la
  part de ses cases que ma carte ne connaissait pas encore (ni par moi, ni par les autres).
  - **Neuve** : flux prioritaire.
  - **Redite** (pièce déjà vue par un autre) : envoyée s'il reste de la place. Elle sert quand même (murs plus sûrs),
    mais pas en urgence.
- **Le drone sait aussi s'il est seul à connaître une partie** : une sous-carte neuve qu'aucun voisin n'a encore dans
  son résumé. Ça intéresse l'étage du dessus (revenir vers les autres avant d'aller plus loin, comme pour les entrées
  de zone sans radio), pas celui-ci. L'étage carte donnera cette liste.

**Codé** :
- protocole, sous-cartes et corrections, plaquage chez le receveur ;
- sous-cartes en cours envoyées dès qu'un voisin est à portée ;
- sémantique (`SemanticMap.comm_out` / `comm_in`) : blocs que j'ai décrits, avec leurs cases connues (une
  description reçue remplace la mienne si elle repose sur plus de cases) ; mes bords de zone ; mes points « dans la
  zone / hors zone » par lots ; positions reçues corrigées par le décalage du drone qui les envoie (`Slam.offset_at`) ;
- banc `perf/slam/multi_bench.py`.

**Pas fait** : nouveauté des sous-cartes (peu utile tant que la radio n'a pas de limite) ; recalage croisé coupé
(§ 10.3).

### 10.8 À décider ensemble

Les règles de coordination sont des choix d'ensemble. À valider avant de les coder :
- la règle de passage des passages étroits (§ 9.2) ;
- la priorité des porteurs ;
- le plafond de calcul par paquet.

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

Chaque étape a un critère de passage mesuré sur le banc (`perf/slam/`). Bilan de chaque étape faite :
`perf/slam/RESULTATS.md`. Ordre de travail : d'abord une version qui marche, ensuite l'optimiser.

**La com suit chaque mécanisme.** Quand un mécanisme est fini pour un drone, une étape « c » le rend partageable
entre drones, avant de passer au suivant. Ainsi la com est écrite pour des données qui ne bougent plus, et chaque
mécanisme est testé à plusieurs avant qu'on empile le suivant dessus.

**Un drone pour développer, plusieurs pour la com.** Les mécanismes (étapes 5, 6, 7) se développent et se mesurent
sur un drone seul. Les étapes « c » se testent d'abord à 2 ou 3 drones choisis (conditions contrôlées, `--ids` du
banc), puis à 10.

| # | Étape | Passe si | État |
|---|---|---|---|
| 0 | Banc de rejeu et mesure de l'ancien estimateur | chiffres de référence obtenus | **fait** (2026-12-10) |
| 1 | Prévision + recalage scan -> sous-carte en 3 px, sans boucle | erreurs plus basses que l'ancien | **fait** : cap meilleur, position moins bonne avec GPS (réglé par l'étape 2) |
| 2 | Graphe de poses, fermeture de boucle, carte réassemblée | plus de décalage entre passages | **fait** : meilleur que l'ancien partout |
| 2b | Temps de calcul | environ 5 ms/pas pour un drone | **fait** : 4 à 7 ms/pas, graphe à fenêtre (coût indépendant de la durée) ; 40 à 70 ms pour 10 drones, dans le budget total (§ 11) si plan et contrôle restent sous 40 à 70 ms |
| 3 | Robustesse : faux recalage après un choc, portage, murs qui disparaissent, pose en ligne | pas de faux recalage gardé ; pose en ligne proche de la finale | **fait** : aucun faux recalage gardé sur 19 chocs forts, portes ouvertes bien reprises, portage tenu ; pose en ligne sans GPS limitée par le biais de boussole inconnu |
| 4 | Carte sémantique, entrées et sorties de zone | portes justes et identifiants stables | **fait** : portes, entrées de couloir, bouts de mur (fins de pièce), entrées de zone ; largeurs à 3-6 px |
| 4b | Sémantique par blocs, partage | coût peu dépendant de la taille de carte ; bloc reçu non recalculé | **fait** : grande carte 3,8 -> 1,3-2,6 ms/pas, 1 % des blocs refaits par calcul ; bloc reçu posé sans recalcul, mêmes identifiants. Passages en trop : pas traité |
| 4c | **Com de l'étage carte : carte, sémantique, zones** (§ 10, `comm_map.py`) | murs pas plus épais ni plus faux à 10 drones qu'à 1 ; mêmes passages et identifiants chez tous ; donnée reçue en peu de pas ; coût de calcul dans le budget | **en cours** |
| 5 | Passe 1 (graphe de portes) et coût vers toutes les cibles | coût peu dépendant de la taille de carte | à faire |
| 5c | Com de la passe 1 : passages fermés ou bouchés, vus par un drone, connus de tous | un passage bouché n'est essayé qu'une fois par l'essaim | à faire |
| 6 | Passe 2, profil de vitesse, suivi, filtre de sécurité (un drone) | zéro contact, trajets plus rapides que l'ancien | à faire |
| 6b | **Suivi des blessés** (un drone) : détection par le capteur sémantique avec la pose du SLAM ; association (un blessé n'est jamais compté deux fois, même s'il bouge) ; états vu, pris, posé, sauvé ; blessé mobile (piste avec vitesse) ; fantôme (attendu, pas revu à sa place : retiré). Regarder d'abord ce que fait l'ancien et d'où viennent ses doublons. | aucun doublon, aucun fantôme gardé, sur des parties enregistrées | à faire ; sa com à l'étape 7c (objets) |
| 7 | Agent complet en vrai, un drone, comparé à l'ancien | meilleur que l'ancien seul | à faire |
| 7c | **Com position et trajet, circulation** (§ 9.2, § 10.4) : état à chaque pas, intention (suite des passages avec heures), voies, passages « un » réservés, places d'attente, file | zéro contact entre drones dans les passages étroits ; pas d'attente inutile | à faire, règles à valider (§ 10.8) |
| 8 | Agent complet à 10 drones, répartition des tâches branchée sur les nouvelles données, comparé à l'ancien | meilleur que l'ancien à 10 | à faire |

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

### 6b : où on en est

**Codé, en essai** :

- `tracks.py` : suivi des blessés et des drones (position et vitesse). Le capteur sémantique reconnaît, le lidar donne la
  position. Au-delà de 200 px, un petit groupe de points à la place prévue recale la piste. La route contourne les
  blessés suivis, le filtre de sécurité les approche de plus près. Un blessé est « ? », « fixe » ou « mobile » (~1 px
  par pas). Perdu de vue, il reste en mémoire avec sa trajectoire, pour le signaler aux autres.
- Dans le simulateur, un blessé relâché repart en ligne droite vers le point de trajet qu'il visait (sa place pour un
  fixe), sans contourner les murs, et il pousse aussi pendant qu'on le porte.
- `isolated.py` : petits groupes de points isolés. Tant qu'on n'est pas fixé, ils sont cachés de la carte et du
  recalage, mais gardés dans les sous-cartes. Regardés à moins de 140 px sans rien reconnaître : mur (certaines cartes
  ont de petits obstacles pièges). Reconnus comme corps : ils restent cachés.

**Reste à faire** : états pris, posé, sauvé ; mesurer les pistes de drones (à plusieurs) ; partage par radio (7c) ;
blessés fixes qui laissent un peu de noir sur la carte.

### Noté, pas encore fait

- **Sauvetage d'un blessé : une routine à part** (comme dans `swarm/`). La version minimale de `brain.py` bloque parfois
  à la dépose, près du centre de secours (vu sur la vidéo de MapMedium02). À reprendre de l'ancien agent : approche,
  orientation du blessé porté, secours quand il n'est pas pris au contact.
- **Cartes de test pour cette routine** : départ avec un blessé déjà en main (dépose seule) et départ sans (prise puis
  dépose), à plusieurs positions autour du centre.

---

## 13. Risques

- **Temps de calcul en Python de la recherche par grille** : elle ne tourne qu'en cas de besoin ; les optimisations
  du graphe seront étalées entre drones pour ne pas tomber toutes au même pas.
- **Fausse fermeture de boucle** dans un couloir ou le long d'un arc : test d'ambiguïté et pondération robuste.
- **Squelette bruité** (petites branches parasites) : élagage par longueur et par distance au mur ; repli sur la
  méthode de `topo.py` si besoin.
- **Vitesse élevée et pose fausse** : la marge suit σ de la pose, et le filtre de sécurité travaille sur le lidar
  brut, qui ne dépend pas de la pose.
