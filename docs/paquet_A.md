# Paquet A : exploration, postes et partage d'information

> **Statut au 2026-12-07 : rien n'est codé dans l'agent, et la priorité a baissé.** Les idées des § 4 et 5
> (partage d'information par messager, navette, relais, plan partagé, engagements, couverture supposée, prise de branche)
> ont été essayées dans le modèle hors simulateur, en radio 250 (`perf/modele/ETAT.md`) : aucune ne gagne plus de
> 0,1 point, et même un partage parfait des cartes n'a pas de gain démontré (contrôle refait le 2026-12-07). L'agent réel perd surtout en
> exécution (trafic, répartition) : `docs/serie_e9db78b_2026-12-04.md`, § 6. Les postes (§ 3) n'ont pas été mesurés
> seuls. Ne pas coder ce paquet sans nouvelle mesure qui le justifie. Point d'entrée du projet : `docs/README.md`.
>
> **Revu le 2026-12-09.** La pause a raison sur la cause du retard de l'agent sans `opp_cost` : ce n'est pas la radio.
> En radio infinie, l'agent trouve toujours tard l'est de F02 (dernier blessé connu vers 3800 à 4000, contre 2843 pour
> le modèle en radio 250) ; il garde peu d'explorateurs en milieu de partie. Deux nuances :
> 1. « La vitesse de l'information ne compte pas » est trop fort. Dans le modèle, la radio infinie fait trouver le
>    dernier blessé 300 à 400 pas plus tôt.
> 2. Avec `opp_cost`, la radio devient la limite, mais pour le retour, pas pour la découverte (§ 2, « radio 250 »).
>
> Le modèle a des postes dans toutes ses versions ; l'agent n'en a aucun.

Document unique. Il remplace les v1, v2 et v3 (`paquet_A_connexite*.md`, dans l'historique git).
Résultats des corrections : `git show b7b7828:docs/recap_2026-12-02.md` (supprimé). Options : `docs/OPTIONS.md`.

Statut au 2026-12-02 : **conception, rien n'est codé.** Les valeurs chiffrées proposées (px, pas) sont des points de départ à régler.

## 1. L'idée en bref

Deux besoins différents, qui se croisent :

1. **Où attendent les drones libres.** Aujourd'hui : à leur place de départ. Proposé : à un **poste**, au plus près du travail. L'entrée d'une zone sans radio en est un cas particulier.
2. **Comment l'information circule.** Un poste relaie ce qu'il entend. Mais après le début de partie il ne reste presque plus de drones libres : l'information doit alors voyager **avec les trajets qu'on fait déjà** (porteurs, va-chercher, retours à sa zone). Une navette dédiée ne vient qu'en dernier.

Le lien entre les deux : **un poste est un point de rendez-vous fixe.** Pour donner ou prendre des nouvelles, il suffit de passer à 250 px d'un poste, sans deviner où est un drone isolé.

## 2. Ce que disent les mesures

Une partie par ligne, donc des ordres de grandeur. Portée radio : 250 px. « Relié » : même groupe radio que la base, d'après les vraies positions. « Comblable » : pour un explorateur coupé, pris seul, les drones `IDLE` de la base suffiraient à faire la chaîne, à vol d'oiseau. C'est donc optimiste.

| Partie (radio normale) | Période | `IDLE` à la base | Explorateurs reliés à la base | Coupures comblables |
|---|---|---|---|---|
| M02 g7 | 0-500 | 3,9 | 74 % | 97 % |
| | 500-1500 | 3,7 | 36 % | 84 % |
| F01 g11 (sans radio) | 0-500 | 1,8 | 36 % | 23 % |
| | 500-1500 | 0,0 | 9 % | 0 % |
| F02 g7 | 0-500 | 4,6 | 71 % | 100 % |
| | 500-1500 | 2,0 | 38 % | 43 % |
| | 1500-3000 | 0,0 | 21 % | 0 % |
| | 3000-fin | 2,5 | 13 % | 0 % |
| F03 g7 | 0-500 | 3,1 | 63 % | 81 % |
| | 500-1500 | 0,1 | 23 % | 2 % |
| | 1500-3000 | 0,2 | 25 % | 1 % |

**Lecture 1 : les postes servent surtout au début, et à la fin.** Sur M02, F02 et F03, 3 à 5 drones attendent à la base pendant les 500 premiers pas. Ils suffiraient à relier les explorateurs. Au milieu de partie, sur les grandes cartes, il n'y a plus personne à poster.

**Lecture 2 : au milieu de partie, une chaîne de relais est hors de portée.** Il manque 2 à 3 relais par explorateur coupé et personne n'est libre. C'est sans doute pourquoi les relais en chaîne ont échoué.

**Lecture 3 : on repart souvent de la base.** Après le pas 100, 7 (M02) à 24 (F02) départs vont au-delà de 400 px, surtout pour explorer. Il faut 100 à 220 pas pour atteindre ces 400 px. Une partie vient de drones qui attendaient, le reste de drones qui viennent de déposer : les postes ne font gagner que les premiers.

### `opp_cost` et radio infinie (F02)

| Radio infinie | Blessés découverts au pas 1500 (environ) | Connu → pris (médiane) | 5e / 10e / 15e sauvetage | Dernier sauvetage |
|---|---|---|---|---|
| g7 sans `opp_cost` | 13 | 43 pas | 1649 / 2350 / 3568 | 5418 |
| g7 avec | 22 | **483** | 1921 / 2733 / 3854 | 4555 |
| g11 sans | 11 | 47 | 1597 / 2573 / 3792 | 5531 |
| g11 avec | 23 | **729** | 1690 / 2756 / 4205 | 4647 (18e, le 19e n'est jamais sauvé) |

« Découverts » compte deux fois les doublons et les blessés reposés, d'où des valeurs au-dessus de 20.

- **`opp_cost` découvre bien plus vite et finit l'exploration plus tôt** (90 % du temps d'exploration fait au pas 2360 environ, contre 3080 à 3320). Il perd ce gain parce que le blessé attend : les va-chercher partis de la base font plus de 2 000 px.
- **Pourquoi** (lu dans le code) : l'enchère de l'explorateur ajoute le trajet base → sa zone ; celle du drone libre, rien. Le drone libre à la base gagne donc presque toujours, si loin soit-il. En distance totale c'est égal ; pour le blessé, c'est 500 pas d'attente.
- **Second défaut** (lu dans le code, pas mesuré) : rien ne vérifie que quelqu'un d'autre connaît le blessé. Un explorateur isolé peut donc le laisser alors qu'il est **seul à le connaître**.
- **La radio infinie seule change peu la fin** : F02 g7 sans `opp_cost`, dernier sauvetage 5418, contre 5392 en radio normale (codes un peu différents). Les 10e et 15e blessés sont pris 260 et 330 pas plus tôt. L'information ne vaut que si la répartition s'en sert : **postes + partage + `opp_cost` corrigé vont ensemble**, mais chacun se mesure à son tour.

**Cible sur F02 :** la découverte rapide d'`opp_cost` sans l'attente, donc un 5e sauvetage vers 1650 **et** un dernier vers 4500 ou mieux.

### `opp_cost` et radio 250 (F02, 2026-12-09)

Question de l'utilisateur : avec `opp_cost`, on trouve plus vite, mais l'explorateur est isolé et personne ne sait,
donc tout le monde réexplore ? Agent réel, F02 avec zones, parties `debug_export/opp_cost_r250_2026-12-09/` (code du
09/12) ; parties en radio infinie : `debug_export/corrections_2026-12-02/opp_cost/` (code du 02/12, un peu différent).

| Pas | Radio inf, sans opp (g7 / g11) | Radio inf, opp (g11) | Radio 250, opp (g7 / g11) |
|---|---|---|---|
| 10e blessé connu | 1300 / 1390 | 700 | 810 / 770 |
| Dernier blessé connu | 3810 / 4060 | 3440 | 3640 / 3630 |
| 5e sauvé | 1649 / 1597 | 1690 | 2364 / 2372 |
| Dernier sauvé | 5418 / 5531 | 4647 | 5459 / 4936 |

- **La découverte tient** en radio 250 : presque aussi vite qu'en radio infinie, bien mieux que sans `opp_cost`.
- **Le retour perd.** Le trouveur est seul à connaître le blessé dans 48 à 67 % des découvertes. Il se passe alors 700 à
  800 pas avant que quelqu'un parte (490 quand il est relié).
- Un drone connaît moins de blessés que le mieux informé 42 à 57 % des pas (radio infinie : 2,5 %).
- Le trouveur ramène lui-même son blessé dans 14 % des cas.
- Réexploration (pas d'exploration à moins de 100 px d'un passage d'un autre drone, murs ignorés) : 75 à 78 %, contre
  65 % en radio infinie avec `opp_cost`.

**Conclusion : l'hypothèse est en partie vraie.** L'explorateur isolé ne ralentit presque pas la découverte, et la
réexploration reste modérée. Ce qui coûte, c'est que personne d'autre ne sait qu'il y a un blessé à ramener.
Même leçon dans le modèle (`perf/modele/ETAT.md`, « Exploration d'abord ») : trouver plus tôt ne suffit pas, le retour
devient le goulot.

## 3. Les postes : où attendent les drones libres

### 3.1 Règle
Un drone sans blessé ni zone à prendre va au poste le plus utile, au lieu de rentrer se garer. Aucun poste assez utile : il se gare à sa place de départ, comme aujourd'hui. La base est donc un poste comme un autre.

- **Candidats :** les entrées des passages (`keypoints`, régions de `world.topo`), **du côté base** du passage, et les entrées des zones sans radio. Toujours en terrain connu et sûr : pas dans l'inconnu, ni dans une zone sans radio, ni près d'une zone mortelle.
- **Place exacte :** à côté du passage, jamais dedans, hors des routes des porteurs (`_park_spot`, à adapter : il cherche d'abord dans la zone de retour). Un drone posté s'écarte devant un porteur comme un drone garé (`park_make_way`).
- **Pas de poste dans un cul-de-sac étroit** ni là où deux drones ne se croisent pas.

### 3.2 Valeur d'un poste
En px de chemin, la même unité que les enchères. Le **travail attendu** est là où sont les explorateurs : chacun peut trouver un blessé, ouvrir une nouvelle zone, ou quitter la sienne pour porter.

> gain(P) = somme, sur les explorateurs, de : ce que P raccourcit par rapport au drone libre le plus proche déjà placé (ou à la base)
> + bonus si P relie par radio un explorateur au reste
> + bonus si P est devant une zone sans radio où il y a du travail

- **Choix l'un après l'autre :** on place le meilleur poste, puis le suivant sachant que le premier existe. Deux postes ne couvrent donc pas le même endroit, et ils s'étalent sans règle d'espacement.
- **Début de partie :** tant que les explorateurs sont près de la base, le gain est nul et personne ne bouge, donc pas de file derrière eux. Ensuite les postes **suivent le front**. Rien n'est daté en dur.
- **Distances :** chemin pour les trajets (le long de l'arbre de `topo`, sans Dijkstra par candidat), vol d'oiseau pour la radio.
- **Valeurs préremplies :** `post_min` (gain minimal pour quitter la base, 150 px), `post_margin` (gain pour changer de poste, 100 px), `post_link` (bonus radio, 150 px), `post_nocom` (bonus zone sans radio, 300 px). Rien n'est mesuré en ligne.

### 3.3 Attribution
- **Tâche** `("p", clé de la porte)`, même enchère et même règle d'arbitrage (`tasks.mine`). Elle passe **après** les blessés, les zones et les vérifications. Exception à tester : un poste de zone sans radio peut valoir plus qu'une petite zone lointaine.
- **Ça n'engage pas :** dès qu'une tâche apparaît, le drone posté enchérit. Il est proche, donc il gagne.
- **Réservation longue pour les postes seulement** (`post_lease`, 300 pas) : un drone posté ne bouge pas, on sait où il est même sans l'entendre. Avec 10 pas, chaque drone libre hors de portée irait au même poste. L'échec de la réservation longue des zones ne s'applique pas ici : un poste bloqué à tort ne bloque aucun travail.
- **Nouvelle mission `POST`** (lettre P dans le debug). `IDLE` = garé à la base ; `RELAY` reste libre pour la navette (§ 4.4).

### 3.4 Cas particulier : l'entrée d'une zone sans radio
Tes commentaires : poste devant les entrées, compter les drones, éviter « que 5 explorateurs y aillent d'affilée », et « même si le 1er explorateur n'est pas sorti, ce drone doit savoir ce qu'il visait », pour dire au nouveau : viens pas.

En plus d'un poste normal :
- **Place :** quelques dizaines de px avant la ligne d'entrée (`Entry.frame`, along < 0), hors du couloir. Un poste par zone, à l'entrée la plus passée.
- **Qui :** le premier qui découvre l'entrée est devant, donc le moins cher.
- **Existe** tant qu'il y a un drone dedans ou du travail derrière.
- **Compte** les entrées et sorties qu'il voit (plus sûr que `zones.count_drones`), et `nocom_cap` s'appuie dessus. Au plus un drone en route à la fois vers une même entrée.
- **Publie** qui est dedans, depuis quand, et sa cible en entrant : cette cible reste réservée. **Limite :** ne pas bloquer toute une grande frontière.
- **`info_cost` seulement dans la zone :** plus j'ai de cases non transmises, plus je préfère une tâche qui me ramène au poste. Hors zone sans radio : rien.
- Si personne n'est libre (F01 : 0 drone libre de 500 à 1500), pas de poste. Reste la question de **prendre un explorateur pour ça** : à essayer à part, sur F01 et M02.

## 4. Le partage d'information

Du moins cher au plus cher. On ne passe au suivant que si la mesure montre un manque.

### 4.1 Passif : le poste relaie (début de partie)
Rien à coder de plus : le gossip transmet tout ce qu'il reçoit. C'est la réponse à « bien partager l'info au début » : avec 3 à 5 drones postés au lieu de garés, une grande partie des explorateurs devrait rester reliée jusqu'au pas 500, et plus longtemps sur M02. Le bonus `post_link` choisit, à trajet égal, le poste qui garde le lien.

### 4.2 Par les trajets existants : petits détours (milieu de partie)
Un drone qui se déplace déjà accepte un petit détour pour passer à portée d'un poste, ou d'un explorateur silencieux dont il connaît la route annoncée.

| Qui | Détour maximal proposé | Pourquoi |
|---|---|---|
| Porteur | 40 px | lent, le blessé attend |
| Va-chercher | 100 px | un blessé attend |
| Retour à sa zone après une dépose | 200 px | va vite, et vient de la base avec les dernières nouvelles |
| Explorateur entre deux zones | 200 px | va vite, et apporte les nouvelles du front |

- **Seulement s'il y a quelque chose à donner :** les versions de couches reçues de l'autre au dernier contact disent déjà ce qui lui manque. Un blessé libre ou une zone mortelle compte tout de suite ; des cases, au-delà d'un seuil.
- **Où le chercher :** sa route annoncée s'il se tait depuis moins de 300 pas, sinon la porte de sa zone. Pas trouvé : on continue, jamais d'attente.
- **Sens naturel :** les porteurs ramènent les nouvelles du front, ceux qui repartent les remontent. C'est l'aller-retour entre explorateurs que tu décris, sans drone dédié.

### 4.3 Laisser un blessé, c'est une information à remettre
`opp_cost` corrigé, deux conditions ajoutées. L'explorateur ne laisse le blessé que si :
1. **un drone libre ou posté l'entend** (contact récent) : il sait que le blessé sera pris ;
2. **ce drone est assez près** (`opp_wait`, 600 px de chemin, environ 150 pas).

Sinon il le prend lui-même, comme sans l'option. Avec les postes, la condition 2 devient souvent vraie. Sans eux, on retombe sur le comportement actuel, donc le risque est faible. Cas de g11 (blessé jamais pris) : cause toujours inconnue, ces conditions ne le règlent pas forcément.

**Le blessé posé comme message, sans radio** (idée de l'utilisateur, 2026-12-09 ; essayé dans le modèle, `rmsg`,
`perf/modele/ETAT.md`, « Exploration d'abord ») : le drone qui quitte une branche finie emporte ses blessés au
croisement et les pose **vraiment contre un mur**, un ou plusieurs. Un drone qui passe sans avoir croisé l'explorateur
lit « cette branche est finie, pas besoin d'y aller ». Un blessé au milieu d'un passage ne dit rien : il y en a
naturellement. Le signe doit donc se reconnaître à sa forme. Rien de codé dans l'agent.

### 4.4 Navette dédiée (`RELAY`, en dernier)
Un drone posté qui détient une nouvelle **utile à quelqu'un d'autre** fait l'aller-retour jusqu'au premier point de contact (poste suivant ou base), puis revient.
- **Déclencheur :** plus de blessés libres connus que de drones pour les prendre de ce côté, ou une zone mortelle confirmée que l'autre côté ignore et vers laquelle il travaille. Pas pour des cases seules.
- **Coût :** 2 × le trajet jusqu'à la portée radio, comparé à une valeur préremplie par nouvelle. Une navette à la fois.
- **Doute :** un drone posté qui connaît un blessé a souvent mieux à faire : aller le chercher. À ne coder que si les étapes précédentes laissent des blessés connus mais ignorés.

### 4.5 Qui fait quoi, en résumé

| Situation | Action |
|---|---|
| Libre, explorateurs partis loin | `POST` à la porte la plus utile |
| Posté, blessé ou zone à côté | il prend la tâche ; un autre drone libre reprend le poste s'il vaut encore le coup |
| Explorateur, blessé trouvé, drone libre proche qui l'entend | il le laisse et continue |
| Explorateur, blessé trouvé, seul | il le prend |
| Porteur, va-chercher, retour à sa zone | passe à portée d'un poste si le détour est petit |
| Vient de déposer, rien à prendre | repart vers le meilleur poste, pas à sa place |
| Tout exploré, blessés manquants | postes répartis sur la carte (§ 5) |
| Retour de fin de partie | inchangé (`_homing`), prioritaire sur tout |

## 5. Branches, couverture supposée, recherche (après les postes)

- **Branches :** un explorateur tient la partie de carte derrière une porte, finit sa pièce, et garde sa sous-branche quand elle se divise. Les autres sous-branches sont libres : le drone posté à cette porte est le mieux placé.
- **Durée de réservation :** toujours ouverte. Pas d'heure annoncée (durée inconnue, le drone peut mourir) et pas de vitesse mesurée en ligne. Idée : une durée préremplie selon la taille de la branche, libérée sur preuve (zone mortelle confirmée, épave vue, drone revu ailleurs). La réservation longue des zones a déjà coûté 320 à 420 pas au dernier blessé de M02.
- **Couverture supposée :** les cases le long des routes annoncées et des traces des autres valent moins. Remplace `trail_gain` et `burgard_gain`.
- **Deux rôles, une seule fonction de valeur :** explorer (cases inconnues) et chercher (ancienneté de la dernière observation). Remplace `search_idle`.
- **Blessés mobiles :** si les postes quadrillent la carte, ils en verront une partie sans rien faire. En fin d'exploration, le « travail attendu » du § 3.2 devient les endroits vus il y a longtemps : les drones libres se répartissent comme des guetteurs. À tester à part. Suivre le trajet du blessé, plutôt que sa seule position, reste une autre piste.

## 6. Problèmes visés et état

| # | Problème | Mesure | Réponse |
|---|---|---|---|
| A1 | Exploration en double | 42 à 67 % des cibles déjà vues par un autre, hors réseau dans 58 à 94 % des cas | § 3, 4.1, 4.2, 5 |
| A2 | Réseau éclaté | F02, toutes options (nuit du 29/11) : 5,1 groupes radio, jusqu'à 2 900 pas d'isolement | § 4 |
| A3 | Information non transmise | 6 600 à 10 600 cases chez un seul drone | § 4.2 ; `info_cost` en zone sans radio |
| A4 | Drones libres loin des fronts | va-chercher partis de la base : plus de 2 000 px avec `opp_cost` | § 3, 4.3 |
| A5 | Drones inactifs au début | F02, 0-500 : 41 à 50 % du temps sans `opp_cost`, 30 à 33 % avec (radio infinie) | § 3 |
| A6 | Blessés mobiles oubliés | jusqu'à environ 7 points en fin de partie | § 5 |
| A7 | Fausses frontières | réglé pour le choix des zones (murs disputés, 2 couches) ; le mur reste effacé pour les routes | § 8 |
| A8 | Zone perdue hors de portée radio | F02 g13 : prise 21 fois | laissé à 10 pas par choix ; § 5 |
| A9 | Carte en retard dans les zones sans radio | M02 : 400 à 1 500 versions manquent par drone ; F01 : reparti avec 33 000 versions de retard | § 3.4 |
| A10 | Blessé connu jamais pris | F02 g11 + `opp_cost`, près d'un drone mort | cause non établie, replay à regarder |

**Le score d'exploration se calcule sur les vraies positions.** Partager ne rapporte rien directement : ça évite les doublons, fait connaître les blessés, et sauve ce que savait un drone mort.

### Déjà essayé sans succès, seul
- **Relais en chaîne du plan, tâches de connectivité, suiveurs** (retirés du code) : immobilisaient des drones, sans doute à un moment où il n'y en avait pas de libres (§ 2).
- **Relais émergent** (« point d'articulation, je reste ») : l'endroit n'était pas choisi, et il tenait tant que n'importe qui travaillait.
- **`info_cost` partout :** faisait revenir les explorateurs pour rien.
- **Réservation longue des zones :** derniers blessés plus tardifs.

**Ce qui change ici :** un poste ne prend que des drones libres, il a un autre intérêt que la radio (être près du travail), et on le quitte dès qu'une tâche se présente.

## 7. Risques

- **Bouchons :** des drones postés près des portes, là où passent les porteurs. À vérifier d'abord sur M02 g7 (écartement, pas de contact), avant tout score.
- **Drones perdus :** plus de drones dehors, donc plus d'exposition. Terrain connu et sûr seulement.
- **Va-et-vient entre postes :** `post_margin` et la réservation longue.
- **Cartes différentes selon les drones :** deux drones peuvent viser le même poste ; l'enchère tranche à portée radio.
- **Gain limité au milieu de partie :** c'est attendu (§ 2). Juger sur les périodes 0-1500 et la fin.

## 8. Autres points ouverts (hors postes)

- **Fusion de carte :** un drone mal placé efface les murs sûrs des autres pour les routes. « 2 couches ≥ 18 gardent le mur » : 6 à 26 % de murs effacés en moins au banc, 7 à 19 % de vraies cases inatteignables en plus. Derrière une option, F01 d'abord.
- **Tâches invisibles :** le choix n'utilise que le gonflage normal (`perf/inatteignables.py` : 0 blessé caché sur 515 cas).
- **`wounded_cost` :** à juger sur d'autres graines (M02 g11, g13).
- **Dépose par tronçons (`leg_drop`) :** à revoir une fois les postes en place (poser le blessé près d'un drone posté).
- **Couloirs et portes qui divergent d'un drone à l'autre :** pas revérifié. Les postes utilisent ces portes comme identité : à contrôler à l'étape 0.

## 9. Ordre et tests

Un changement à la fois, derrière une option, court d'abord.

| Étape | Quoi | Parties | Ce qu'on regarde |
|---|---|---|---|
| 0 | Outil de mesure (tableaux du § 2) rangé dans `perf/` ; références ; accord des portes entre drones | existantes | – |
| 1 | Postes simples (§ 3.1 à 3.3), sans cas zone sans radio | M02 g7 (1 400 pas), F02 g7 (1 500 pas) | bouchons et contacts, puis % relié et `IDLE` 0-1500, 5e et 10e sauvetage |
| 2 | `opp_cost` corrigé (§ 4.3), avec et sans postes | F02 g7 et g11 | connu → pris, 5e / 10e / 15e / dernier |
| 3 | Poste de zone sans radio (§ 3.4), puis `info_cost` dans la zone | M02 g7 toutes zones, F01 g11 et g13 | retard d'information (`map_lag`, `zone_trace`), compte contre vérité (`nocom_offline`) |
| 4 | Petits détours (§ 4.2) | F02, F03 | retard d'information, doublons, temps perdu en détours |
| 5 | Branches, couverture supposée, recherche (§ 5) | F02, F03 | doublons, blessés mobiles |
| 6 | Navette (§ 4.4), si des blessés connus restent ignorés | F02 | connu → pris |

Plafond de comparaison : la même partie en radio infinie (`record_debug --comm-range 0`), avec les mêmes options. Sur F02, comparer les pas de sauvetage, pas le score (plafonné à 87,5).

**Code :** un seul fichier pour les postes et la liaison (`brain_conn.py`). La valeur des postes sert aussi au mode plan si on le garde. Pas de nouvelle analyse de carte (`topo`, `keypoints`). On retire ce que chaque étape remplace.

## 10. À décider avec toi

1. **Ordre :** postes avant `opp_cost` corrigé ? Je propose oui : les postes servent même sans lui (remplacer un explorateur parti porter). L'inverse est plus rapide à coder.
2. **Combien de drones sortent :** tous ceux dont le poste vaut plus que `post_min` (proposé), ou garder un drone à la base ?
3. **Zone sans radio sans drone libre :** un explorateur prend-il le poste ? Je propose non au départ, puis un essai à part.
4. **Branches (étape 5) :** toujours en attente de ton accord.
