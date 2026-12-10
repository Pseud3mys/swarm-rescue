# Versions utiles du modèle réel : suivi

Mécanismes, options et scores du modèle : `MECANISMES.md`.

Demande de l'utilisateur (2026-12-10) : un document qui suit chaque version utile, V1, V6, V8 et V9mf. Les autres
versions (V0, V2 à V5, V7, V9 à V9bg, V10) sont des essais ; leur détail est dans `ETAT.md`. Réglages :
`perf/modele/reglages.py` (`VERSIONS`). Rappel : seul l'agent réel compte ; le modèle sert à trouver ce qui pèche
et à tester des idées vite (`ETAT.md`, « Pour reprendre »).

## Les quatre versions

| Version | Ce qu'elle ajoute | Statut |
|---|---|---|
| **V1** | Chemin critique (`tb=1`) : avant de prendre un explorateur pour porter, on compare « fin des blessés connus » et « fin des blessés pas encore trouvés ». | base des suivantes |
| **V6** | V1 + loin d'abord (`loin=1`) : les frontières loin de la base d'abord. | remplacée par V8 |
| **V8** | V6 + petites frontières (`fmin=20`) : une frontière de 1 ou 2 cases compte si elle ouvre sur au moins 20 cases inconnues (comme l'agent). | stable jusqu'au 2026-12-10 |
| **V9mf** | V8 + exploration d'abord : les blessés remontent de croisement en croisement, portés par le drone qui quitte la branche finie, posés comme message ; rester groupés ; finir les pièces ; tout ramener à la base à la fin. | **meilleure** (2026-12-10) |

V9mf en détail (`relais.py`, options `rt`, `coh`, `rprox`, `rmsg`, `finir`) : `ETAT.md`, « Exploration d'abord ».

## Les cinq arbitrages (sans vraie solution)

Liste de l'utilisateur (2026-12-10). Aucune n'a de bonne réponse unique : chaque version choisit un point sur chacun.

1. **Explorer ou transporter** : un drone pris pour porter retarde la découverte des blessés restants.
2. **Se disperser ou rester connecté** : dispersés, on explore plus vite ; connectés, l'information circule.
3. **Transport direct ou relais par dépôt** (chaîne de seaux, « bucket brigade ») : un drone fait tout le trajet, ou
   le blessé avance par morceaux, posé puis repris.
4. **Spécialisation ou polyvalence** : des drones à rôle fixe (explorateur, porteur, relais radio), ou tous font tout.
5. **Signe physique ou radio locale** : un blessé posé contre un mur dit « branche finie » sans radio, mais il
   disparaît quand on le reprend ; la radio va plus loin, seulement à 250 px.

Où se place chaque version (lu dans le code) :

| | V1 / V6 / V8 | V9mf |
|---|---|---|
| 1. Explorer / transporter | arbitré en continu par le chemin critique : un explorateur n'est pris que si ça ne repousse pas la fin des inconnus (prévision `chemin_critique`, la même que V10, biaisée) | exploration d'abord. Pendant l'exploration, seuls partent à la base les blessés dont la branche est finie jusqu'à la base, plus les relais. Le gros du transport attend que le groupe n'ait plus rien à explorer |
| 2. Disperser / connecté | dispersés ; les drones libres se postent sur les chemins explorateurs -> base (postes, toutes versions) | + rester groupés (`coh`) : une frontière à plus de 0,8 x la portée radio de tout coéquipier coûte plus |
| 3. Direct / relais | direct : un drone va chercher le blessé et le porte jusqu'à la base | relais par les croisements de l'arbre des chemins : le drone qui quitte une branche finie pose ses blessés au croisement suivant pas fini ; à la fin, direct du croisement à la base |
| 4. Spécialisation / polyvalence | polyvalents : rôle revu à chaque décision | polyvalents ; le rôle vient de la situation (celui qui sort d'une branche porte) |
| 5. Signe / radio | radio seulement (tout en commun à 250 px, au même pas) | radio + signe : le blessé posé dit « branche finie » (`rmsg`) ; vidéo F02 : 16 posés, 4 lus |

L'agent réel : enchère par drone (1 : `opp_cost`, désactivé par défaut, penche vers explorer) ; dispersé ; direct
(la dépose à la porte du mode plan n'est plus utilisée) ; polyvalent ; radio seulement.

## Résultats (2026-12-10, 4 cartes x 3 graines, 10 drones, même code)

Dernier blessé ramené / modèle oracle (plus bas = mieux) :

| | Radio 250 (cible) | Radio infinie | Score officiel estimé (radio 250) |
|---|---|---|---|
| V1 | 1,297 | 1,213 | 93,3 |
| V6 | 1,269 | 1,183 | 93,3 |
| V8 | 1,252 | 1,183 | 93,4 |
| V9mf | **1,216** | **1,165** | 93,4 |

Radio 250, par carte : dernier ramené (tout trouvé), en pas.

| Carte | V1 | V6 | V8 | V9mf |
|---|---|---|---|---|
| M02 | 997 (493) | 972 (470) | 972 (470) | 1043 (508) |
| F01 | 3120 (2358) | 3210 (2353) | 3038 (1437) | **2727 (1093)** |
| F02 | 4563 (2793) | 4183 (2843) | 4183 (2843) | **3658 (1510)** |
| F03 | 2810 (1868) | 2833 (1897) | 2833 (1897) | 2990 (**955**) |

- V9mf trouve tout bien plus tôt sur les trois grandes cartes (F03 : 955 contre 1897).
- Il ne gagne pas partout sur le dernier ramené : sur M02 et F03, le retour est plus lent que V8. Ce qu'il reste
  à gagner est là (section suivante).

## Ce qui a changé V9mf en route (corrections, 2026-12-09 et 10)

1. **Coin oublié** : « moins de 30 cases inconnues = fini » laissait un coin de 15 cases avec un blessé ; fini = plus
   aucune frontière (`finir`).
2. **Ronds à confirmer** : fini = plus de frontière ET plus de blessé vu au lidar à confirmer ; sinon un drone en route
   pour le confirmer était pris pour porter (F02 radio infinie, graines 1 et 2 : fin 4760 -> 3775 et 4715 -> 3705).
3. **Blessé marqué « disparu » à tort** (`partie.py`, arrivée d'un va-chercher) : un drone qui trouvait vide l'ancienne
   place d'un blessé posé ailleurs le marquait disparu même s'il connaissait déjà sa nouvelle place ; l'information
   l'emportait dans tout le groupe et le blessé n'était plus jamais repris (2 parties bloquées jusqu'à la limite).
   Cette correction fait passer V9mf de 1,557 à **1,216** en radio 250.

## Ce que V9mf peut encore gagner (diagnostic du 2026-12-10)

- **La queue de fin** : les blessés aux plus longs retours (700 à 800 pas) partent en dernier. F03 graine 1 : tout
  trouvé à 870, le blessé n° 19 pris à 2365, ramené à 3085. Le transport de V8 ordonne les trajets d'un porteur « le
  plus de détour économisé, puis les plus courts » : bon quand les blessés arrivent au fil de la partie (V8), mauvais
  quand tout est connu d'un coup (V9mf). Piste : le plus long d'abord (`lpt`).
- **Le transport limité par le nombre de drones** (F02) : à la fin, tous portent et la fin tombe sur la borne (travail
  / drones). Piste sans prévision : les drones sans frontière ramènent des blessés pendant l'exploration (`rlib`).
- Essai des deux pistes (2026-12-10, 4 cartes x 3 graines), dernier ramené / oracle :

  | | Radio 250 | Radio infinie | Sauvetage moyen F01 / F02 (radio 250) |
  |---|---|---|---|
  | V9mf | 1,216 | 1,165 | 1707 / 2818 |
  | + `lpt` (plus long d'abord) | 1,207 | 1,160 | 1707 / 2815 |
  | + `rlib` (libres ramènent pendant l'exploration) | 1,203 | 1,184 | 1385 / 2471 |
  | + les deux | **1,190** | 1,182 | 1385 / 2471 |

  Petits gains sur le dernier (F03 surtout : 2990 -> 2803), gros gain sur le sauvetage moyen avec `rlib`. Trois
  graines : l'écart sur le dernier reste du même ordre que le bruit entre graines.

- **Relais sur les trajets qu'on fait déjà** (arbitrage 3, essayé : `rdiv`, voir plus bas) : aujourd'hui le drone qui quitte une
  branche pose ses blessés au croisement suivant pas fini. Il pourrait les porter jusqu'au point où SA route vers sa
  prochaine frontière quitte la route du blessé vers la base : même trajet pour lui, plus de chemin fait pour le blessé.
  Calcul : porter un blessé coûte 1 / 2,4 pas par px, aller à vide 1 / 3,4. Une chaîne de seaux ne réduit donc pas le
  travail total (chaque morceau est porté à 2,4) ; elle ne gagne que les allers à vide, et seulement si les drones sont
  déjà sur la route. C'est le cas d'un drone qui y passe de toute façon, et des drones libres en fin de partie (66 à
  90 % sans rien faire pendant la queue de F03).

- **Retenu : V9mf2 = V9mf + `lpt` + `rlib`** (meilleure version, 1,190 en radio 250). Essai de la dépose là où les
  routes se séparent (`rdiv`, V9mf3, `divergence` dans `relais.py`) :

  | Radio 250, dernier ramené | M02 | F01 | F02 | F03 | Moyenne / oracle | Radio infinie |
  |---|---|---|---|---|---|---|
  | V9mf | 1043 | 2727 | 3658 | 2990 | 1,216 | 1,165 |
  | V9mf2 | 1063 | 2575 | 3708 | 2803 | **1,190** | 1,182 |
  | V9mf3 (+ `rdiv`) | 1063 | 2575 | 3732 | 2805 | 1,193 | 1,183 |

  `rdiv` se déclenche (267 à 450 fois par partie en graine 0, compté à chaque décision), mais ne change rien au
  dernier. Hypothèse : ce qui gagne, c'est le nombre de blessés laissés en route, pas l'endroit. Avancer le point de
  dépôt le long de la route ne fait que déplacer le même travail de portage (2,4 px/pas, qui que ce soit). Le
  dernier dépend de la queue (F02 limité par le nombre de porteurs), pas de là où le relais pose. Gardé en option,
  désactivé dans V9mf2.

## Grande carte MapGrande01 : pourquoi on repasse dans des zones déjà vidées (2026-12-10)

Partie V9mf, radio 250, graine 0 (`debug_export/grande_2026-12-10/`). Dernier ramené 7370. L'exploration reste à
88,7 % de 3000 à 4500 pas. Remarques de l'utilisateur : « l'explorateur aurait dû finir ce petit bout avant de quitter
la zone » ; « 5 explorateurs vont explorer exactement la même frontière ». Diagnostic par traces, sans changer le
comportement sauf le bug 1.

1. **Bug, corrigé : blessés posés à la porte de la base.** Le croisement pas fini le plus proche était la case de
   sortie de la base, à 40 px, par où passent toutes les branches. Chaque drone qui sortait explorer voyait un blessé
   libre à 40 px, faisait demi-tour et le rentrait (de 3440 à 3700 pas). Correction dans `relais` : un croisement à
   moins de `rmin` de la base vaut la base. Grande carte : 7370 -> 6835. Les 4 cartes, radio 250 : V9mf2 1,190 ->
   1,193 (F02 3708 -> 3725, F03 2803 -> 2813, le reste égal) : neutre, dans le bruit.
2. **L'explorateur quitte la zone sans finir ses bouts de frontière.** Salle du haut, (632, 808) puis (672, 752) :
   32 puis 10 cases de frontière, ouvertes de 1575 pas à la fin. À 1575, l'explorateur seul dans la salle choisit
   (520, 344), 87 px plus loin de la base : avec `loin` = 1 son coût est -2214 contre -2034 pour l'ombre. Même cas à
   droite vers 920 pas : deux explorateurs passent devant l'entrée d'une grande zone (11 000 cases, vers (1576, 216)),
   partent plus loin vers le bas, et personne n'y revient avant 4645.
   Cause : le coût d'exploration (`explorer`) ne compte que le trajet et la profondeur. Rien n'y dit ce que coûte de
   laisser une frontière derrière soi : un autre trajet plus tard, depuis loin. Le but de l'utilisateur est de ne pas
   avoir à repasser dans une zone après en avoir sorti les blessés. Il faudrait donc que le coût d'une frontière
   compte le retour évité, au sens des branches topologiques. Non codé : un changement à discuter, pas une option de
   plus.
3. **Le porteur sort de la branche avec son blessé sans finir l'ombre.** À 2300, l'explorateur confirme un blessé à
   (648, 1048) et le prend. Deux seuils l'ont laissé partir. `finir` ne retient un explorateur qu'à moins de `rfin`
   (300 px) d'une frontière, et l'ombre était à 305 px de chemin. Et une branche n'est « pas finie » qu'à partir de
   `umin` (20) cases non vues. Même cause que le point 2 : « fini » est jugé par des seuils de distance et de taille,
   pas par « reste-t-il une frontière dans la branche que je quitte ».
4. **Plusieurs explorateurs sur la même frontière.** De 3900 à 4950 pas, 3 à 7 drones visent la même frontière,
   étalés sur 800 à 2000 px. Ils sortent de la base l'un après l'autre et chacun est hors de portée du précédent. La
   mission de celui qui est parti est pourtant connue de ceux restés à la base (`P.last`, échangé au contact). Mais
   l'exploration de V9mf ne s'en sert pas : `own` = 0 (`branches`) et la prédiction des absents n'est pas utilisée
   (`pred` = 0). Le relais, lui, s'en sert pour les blessés déjà pris. Non codé : changement à discuter.
   Vers 3820 pas, des drones alternent aussi EXPLORE et RELAY toutes les 5 pas, presque sans bouger : les groupes
   radio changent d'un pas à l'autre et chaque groupe refait l'affectation avec d'autres drones. Pas encore creusé.

**Essais des points 2 à 4 (grande carte, radio 250, 3 graines, dernier ramené)** : aucun ne bat V9mf2.

| | graine 0 | graine 1 | graine 2 | moyenne |
|---|---|---|---|---|
| V9mf2 | 6835 | 7190 | 7190 | **7072** |
| V11b = V9mf2 + `cdon` (cible donnée à un absent pas reprise) | 7475 | 7535 | 7150 | 7387 |
| V11 = V9mf2 + `fbr` + `cdon` | 7050 | 7675 | 7760 | 7495 |
| V11a = V9mf2 + `fbr` (branche = arbre de la base), graine 0 | 11460 | | | |
| V11c = V9mf2 + `fbr=2` (branche = salle), graine 0 | 7825 | | | |

- `fbr` ralentit l'exploration (dernier blessé trouvé vers 5000 contre 3400-4800 ; 97 % vu à 4300-4900 contre
  3200-4100) : la pénalité de sortie retient les drones dans leur salle et retarde l'ouverture des grandes zones.
  Avec la branche = arbre de la base (V11a), c'est un désastre en zone ouverte : chaque drone reste dans son rayon.
  Avec la salle (`fbr=2`) c'est moins grave, mais toujours pire. Le coût de sortie est peut-être trop fort (2 x la
  profondeur) ; non réglé, pas de seuil à calibrer sur une seule carte.
- `cdon` seul : bug trouvé et corrigé en route (la mission d'un absent bloquait sa frontière à jamais : valide
  `ohold` = 600 pas, comme `branches`). Corrigé, il reste légèrement moins bon (+315 en moyenne, dans le bruit entre
  graines : V9mf2 7190 en graines 1 et 2, 6835 en graine 0). Simplification gardée dans le code et à ne pas oublier :
  rien ne dit que l'absent arrivera le premier.
- Mesure de l'exploration inutile (V9mf2 graine 0), corrigée d'une triche de ma mesure (le drone qui voit lui-même
  sa cible attend la décision suivante : 35 % des pas) : 41 % des pas vont vers une frontière déjà vue par un autre,
  dont 23 % dans une branche entièrement vue (un signe « fini » à son entrée aurait servi) et 11 % avec un blessé
  dans cette branche pour signer ; 18 % vers une branche pas finie (un signe « quelqu'un y est » aurait servi).
- `rlib` ne se déclenche jamais sur cette carte : les blessés restent déjà posés jusqu'à la phase finale. « Garder
  les blessés pour signer » demande donc de changer la règle de pose (où ils s'arrêtent), pas de couper `rlib`.
  À faire, pas encore essayé.
- Essai sur 4 petites cartes non fait pour V11 (pas adoptée).

**À reprendre avec les idées de pose (mis de côté le 2026-12-10, à la demande de l'utilisateur)** : retester V9mf3
(`rdiv`, dépose là où les routes se séparent), sans gain seule mais peut-être utile combinée. Idées de pose :
points de rendez-vous pour communiquer, blessé posé comme signe codé (« branche finie », « un explorateur est déjà
là », avec date de lecture transmissible), garder les blessés et les rapprocher de la base jusqu'à la fin, surtout
aux fins de zone.

V9mf3 sur la grande carte (radio 250, dernier ramené) :

| | graine 1 | graine 2 | graine 3 | moyenne |
|---|---|---|---|---|
| V9mf2 | 7190 | 7190 | 7625 | 7335 |
| V9mf3 | 7060 | 6705 | 7745 | **7170** |

Un peu mieux en moyenne (-165), mais pas sur toutes les graines : du même ordre que le bruit.

### Départs d'une zone avec un blessé, et V11d / V11e (2026-12-10)

- Un drone part avec un blessé alors qu'il reste des frontières dans sa zone. La cause principale : `finir` ne retient
  un explorateur qu'à moins de `rfin` = 300 px d'une frontière, et les départs en relais se font juste au-delà (302 à
  350 px). Les autres départs (vers la base) viennent d'une branche de l'arbre finie alors que la salle ne l'est pas.
- Le dernier blessé arrive tard surtout parce qu'il est loin (porter prend 1400 à 1900 pas) et que l'information met
  1000 à 2600 pas à atteindre un porteur.
- V11d (`rfin` = -1 : un explorateur reste tant qu'une frontière est plus près de lui que le trajet du relais), V11e
  (V11d + `cdon`). Grande carte : tout est trouvé vers 1950-3200 pas au lieu de 3400-5000, mais le dernier revient à
  **7640-9795** contre 6835-7190. Les relais ne partent presque plus, 25 blessés attendent à 2000 pas, et des drones
  explorent encore jusqu'à 3500 alors que tout est vu (cartes pas à jour). **Rejetées** : l'exploration est meilleure,
  le transport bien pire. Le problème n'est pas résolu : il faut que quelqu'un d'autre que l'explorateur porte tôt.
- **Chaîne pour deux blessés voisins** (idée de l'utilisateur) : un seul drone qui rapproche les deux fait au moins
  autant de chemin qu'en les portant l'un après l'autre ; le gain n'existe que si un autre drone passe au point de
  dépose, ou si le blessé rapproché est connu plus tôt. Non codée, à essayer sur MapGrande02.

### 5 cartes (4 petites + MapIntermediate02), radio 250, 3 graines, dernier / oracle

| | M02 | F01 | F02 | F03 | I02 | moyenne | note (dernier + moyen) |
|---|---|---|---|---|---|---|---|
| V8 | 972 | 3038 | 4183 | 2833 | 1385 | 1,228 | **1,187** |
| V9mf | 1043 | 2782 | 3637 | 2902 | 1317 | 1,183 | 1,267 |
| V9mf2 | 1063 | 2575 | 3725 | 2813 | 1347 | 1,174 | 1,219 |
| V9mf3 | 1063 | 2575 | 3725 | 2802 | 1347 | **1,173** | 1,224 |
| V11b | 1083 | 2573 | 4398 | 2930 | 1355 | 1,236 | 1,236 |
| V11 | 972 | 2703 | 4415 | 3057 | 1372 | 1,235 | 1,240 |

Régressions à ne pas oublier : V9mf2 est moins bonne que V8 sur M02, et sur le sauvetage moyen (la note). V11 et
V11b régressent sur F02. MapIntermediate01 (1 drone, 1 blessé) n'est pas jouée. MapGrande02 : voir ci-dessous.

### MapGrande02 : blessés en tas (radio 250, dernier ramené)

`maps/map_grande_02.py` : MapGrande01 avec 10 blessés isolés regroupés en 4 tas de 3 ou 4 dans les pièces du fond.

| | graine 0 | graine 1 | graine 2 | moyenne |
|---|---|---|---|---|
| V9mf2 | 7105 | 6990 | 7395 | 7163 |
| V9mf3 | 7430 | 6990 | 7015 | **7145** |
| V11b | 7530 | 7345 | 7425 | 7433 |

V9mf2 et V9mf3 à égalité ; V11b derrière (tout trouvé plus tard : 3300-5300 contre 2900-4100). Les tas ne
changent pas le classement. Comment un tas est ramené (un seul pris, les autres oubliés ?) : pas encore analysé.

Essai écarté : `rpose` (le porteur pose son blessé pour aller finir un coin proche), 7230 sur la grande carte, et
c'est une règle isolée de plus. Retiré.

## Variante restreinte : ce que le vrai agent saura (2026-12-10)

`perf/modele_restreint.py`, à part : rien n'est modifié dans `perf/modele/`. Les mêmes règles, avec seulement la
carte vue (pas la vraie, pas de compte de l'inconnu, `tb=0`), un partage en retard (état 5 pas, carte 40) où chaque
drone décide pour soi, des blessés sans numéro, et pas de message posé.

Radio 250, 4 cartes x 3 graines (sortie : `debug_export/modele/restreint/complet.txt`, hors git) :

| | Dernier / oracle | Note | Score estimé |
|---|---|---|---|
| V8 | 1,252 | 1,198 | 93,4 |
| V9mf2 | 1,193 | 1,243 | 93,6 |
| V8 restreint | 1,312 | 1,241 | 93,4 |
| V9mf2 restreint | **1,232** | 1,298 | 93,4 |
| V9mf3 restreint | 1,233 | 1,277 | 93,4 |

Dernier ramené (pas), par carte. Les parties normales sont aussi dans les tableaux plus haut : inutile de les
relancer (`--seul`).

| | M02 | F01 | F02 | F03 |
|---|---|---|---|---|
| V8 | 972 | 3038 | 4183 | 2833 |
| V9mf2 | 1063 | 2575 | 3725 | 2813 |
| V9mf3 (tableau des 5 cartes) | 1063 | 2575 | 3725 | 2802 |
| V8 restreint | 1023 | 3108 | 4555 | 2895 |
| V9mf2 restreint | 1123 | 2772 | 3765 | 2798 |
| V9mf3 restreint | 1123 | 2828 | 3765 | 2758 |

- Le relais garde son avance sur le dernier ramené (0,06 -> 0,08). Règle fixée avant la mesure : le porter s'il en
  garde au moins la moitié.
- Il reste moins bon sur la note (sauvetage moyen), et le score estimé ne bouge pas.
- Bascules explorer / blessé (20 -> 22 par partie) et trajets vers un blessé déjà parti (3) : petits. Frontières en
  double : pas mesurées.
- Pas mesuré : collisions, zones. Idéalisé : déplacements sur les vrais chemins, route d'un blessé annoncé connue,
  quelques distances vraies (surtout les postes).

**V9mf3 restreint** (12 parties, `v9mf3.txt`) : à égalité avec V9mf2 sur le dernier ramené (1,233 contre 1,232), un
peu mieux sur la note (1,277 contre 1,298). Écart petit sur 12 parties : rien ne justifie de changer de version.
`python perf/modele_restreint.py --versions V9mf3 --seul`

## Archivée : V10 (2026-12-10)

Salles fermées (découpage de l'agent, `topo.py`), relais par celui qui sort, retour à la base tout le temps par un
coût global. 1,281 en radio 250. La prévision de fin d'exploration sur laquelle repose le coût global est biaisée
(400 pas trop tôt en début de partie, 500 trop tard à la fin) et utilise la taille de la vraie carte, que l'agent ne
connaît pas : une constante réglée sur nos cartes casserait sur une carte inconnue plus grande. Décision de
l'utilisateur : abandonner la prévision, garder V9mf. Code gardé : `salles.py` (le découpage en salles reste utilisable).

## Refaire ces chiffres

```
python perf/modele_ref.py compare --versions V8 V1 V6 V9mf --range 250 1e6 --seeds 3 --sans-ancien
```
