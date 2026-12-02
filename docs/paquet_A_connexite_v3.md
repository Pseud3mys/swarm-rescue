# Paquet A, version 3 : exploration, connexité et postes

Fusion de la v1 (`paquet_A_connexite.md`, avec tes commentaires d'origine) et de la v2 (`paquet_A_connexite_v2.md`), gardées telles quelles.
Ici : ce qui est réglé en bref, ce qui est encore ouvert en détail. Mesures : `docs/recap_2026-12-02.md`. Options : `docs/OPTIONS.md`.

Statut au 2026-12-02 : **postes, branches, rôle chercheur et rôle relais : rien n'est codé.** La base propre est en grande partie faite (§ 2).

## 1. Problèmes, v1 et v2 réunis

| # | Problème | Mesure | État |
|---|---|---|---|
| A1 | Exploration en double | 42 à 67 % des cibles déjà vues par un autre drone, hors réseau dans 58 à 94 % des cas | **Ouvert** : postes (§ 3), branches (§ 4) |
| A2 | Réseau éclaté (F02, toutes options, nuit du 29/11) | 5,1 groupes radio en moyenne ; 45 à 74 % du temps hors du groupe de la base ; jusqu'à 2 900 pas d'isolement | **Ouvert** : § 5 |
| A3 | Information non transmise | jusqu'à 6 600 à 10 600 cases par un seul drone | **Ouvert** : postes et `info_cost` en zone sans radio (§ 3) |
| A4 | Drones libres loin des fronts | aller chercher un blessé coûte jusqu'à 4 fois plus sur la carte 02 | **Ouvert** : `opp_cost`, postes |
| A5 | Drones inactifs au début quand les options d'exploration sont actives | – | **Ouvert**, pas remesuré |
| A6 | Blessés mobiles oubliés | jusqu'à environ 7 points perdus en fin de partie | **Ouvert** : rôle chercheur (§ 4), suivi de trajet (§ 6) |
| A7 | Fausses frontières (murs effacés dans la carte fusionnée) | F02 g7 : 38 prises de 2 zones en fin de partie | **Réglé pour le choix des zones** (murs disputés, règle à 2 couches). Le mur reste effacé pour les routes : § 6 |
| A8 | Zone réservée perdue hors de portée radio | F02 g13 : une zone prise 21 fois | **Laissé à 10 pas**, par choix. Réservation longue essayée et retirée : dernier blessé de M02 pris 320 à 420 pas plus tard |
| A9 | Carte en retard dans les zones sans radio | M02 : il manque à D3 400 à 1 500 versions par drone ; F01 : un drone repart en fin de partie avec 33 000 versions de retard | **Ouvert** : postes (§ 3) |
| A10 | Accès fermé, invisible | F02 g11 + `opp_cost` : un blessé connu n'est jamais pris ; il est près d'un drone mort | **Ouvert** : cause non établie (zone rouge ?) |

**Fait du simulateur qui oriente tout (v1) :** le score d'exploration se calcule sur les **vraies** positions de tous les drones. Partager l'information ne rapporte rien directement au score d'exploration. Ça sert à éviter les doublons, à faire connaître les blessés et à ne pas perdre ce que sait un drone qui meurt.

**Échelle :** la carte 02 fait environ 1 600 × 1 000 px. Une chaîne fixe base → drone le plus loin demanderait 6 à 7 relais. On vise un réseau **presque** connecté.

### Essayé sans succès, seul
- **Tâches de connectivité** (`conn_tasks` : garder un meneur isolé, pont entre deux groupes), **chaîne de relais du plan** (`plan_relays`) et **suiveurs** : retirés du code le 2026-12-02. Ils immobilisaient des drones, et aucun n'a apporté de gain à lui seul.
- **Relais émergent** (« je suis un point d'articulation, je reste sur place ») : retiré. Le poste était l'endroit où le drone se trouvait, et il tenait tant que n'importe qui travaillait.
- **Coût de l'information non transmise partout** (`info_cost`) : faisait revenir les explorateurs pour rien.
- **Réservation longue** des zones (A8).

À retenir : c'est l'essai **isolé** qui n'a rien donné. L'idée peut redevenir utile avec des postes et des tâches bien placés.

## 2. Base propre : fait

En bref (détail : récap) : `RELAY` → `IDLE` avec sa place ; vérification d'un voisin tu commune aux modes tasks et plan (`VERIFY`) ; relais émergent retiré ; options actives codées en dur, mortes retirées ; murs disputés ; places de dépose ; porteur par du connu ; entrées et sorties des zones sans radio ; fusion des doublons de blessés à 30 px ; anneau autour de la base supprimé (ton commentaire de la v1 : « les drones rangés, on peut les ranger normalement »).

**Reste de ce lot :** `opp_cost` à décider, options « Retirer » d'`OPTIONS.md`, d'autres graines sur F01, F02, F03 et M02.

`opp_cost`, F02 radio infinie, 2 graines : -37 à -42 % d'exploration, sauvetages plus lents jusqu'au 15e, plus rapides à la fin, un blessé jamais pris sur g11 (A10). À juger avec les postes : c'est leur information partagée qui doit le rendre utile.

## 3. Postes aux zones sans radio (le cœur, rien de codé)

Tes commentaires à l'origine de cette partie :
> « les entrées et sorties de zone no comms sont importantes (pour diffuser les infos de ceux qui rentrent et sortent) »
> « compter le nombre de drones entrés dans chaque zone no comm, pour le limiter et éviter que 5 explorateurs y aillent d'affilée »
> « même si le 1er explorateur n'est pas sorti, ce drone doit savoir ce qu'il visait, donc ça pourra aider à dire au nouvel explorateur : viens pas »
> « laisser un poste devant, peut-être le premier qui découvre la zone »

### 3.1 Ce qu'est un poste
- **Une tâche comme les autres** : `("p", entrée)`, même enchère, même règle d'arbitrage.
- **Créée** quand une zone sans radio a une entrée confirmée **et** du travail (un drone dedans, ou une zone à explorer derrière). **Disparaît** quand il n'y a plus personne dedans ni rien derrière, ou en fin de partie.
- **Une par zone**, à l'entrée la plus passée.
- **Où :** quelques dizaines de px avant la ligne d'entrée, côté radio (`Entry.frame` : along < 0), hors du couloir.
- **Qui :** l'enchère. Le premier qui découvre l'entrée est déjà devant, donc le moins cher : il prend le poste sans règle spéciale.
- **Valeur :** préremplie, en pas de drone, comme `verify_bonus`. Pas de grandeur mesurée en ligne.

### 3.2 Ce qu'il fait
- **Relaie** ce que le gossip porte déjà : carte, zones mortelles, blessés, à chaque drone qui passe.
- **Compte** les entrées et les sorties : un fait observé, plus sûr que la déduction actuelle (`zones.count_drones`).
- **Publie** qui est dedans, depuis quand, et ce qu'il visait en entrant. Ces tâches restent réservées : « viens pas ».
- **Plafond** : `nocom_cap` s'appuie sur ce compte. « Pas tous en même temps » : au plus un drone en route à la fois vers une même entrée.
- **À ne pas faire :** bloquer une grande frontière pour tout le monde. C'est probablement ce qui a fait perdre du temps avec la réservation longue.

### 3.3 `info_cost` seulement en zone sans radio
L'explorateur préfère les tâches qui le ramènent au poste à mesure que ses cases non transmises grandissent. L'ancre est le poste, pas « un drone vu il y a moins de 150 pas ». Hors des zones sans radio : rien.

### 3.4 Par où commencer (v1, toujours valable)
Mesurer d'abord le **retard d'information** (pas entre un fait et sa connaissance par chaque drone), puis placer **un** poste à l'entrée la plus passée et mesurer le même retard. Outils : `perf/map_lag.py`, `perf/zone_trace.py`, `perf/nocom_offline.py`. Parties : M02 g7 toutes zones, F01 sans radio g11 et g13.

## 4. Branches, couverture supposée, rôle chercheur (rien de codé)

- **Deux rôles, une seule fonction de valeur** des zones sur la carte topologique : explorer (cases inconnues) et chercher (ancienneté de la dernière observation, blessés mobiles). Le rôle est le terme qui domine. `search_idle` disparaît alors.
- **Chaque explorateur tient une branche** (la partie de carte derrière une porte), pas un point. Quand elle se divise, il garde la sienne et les autres deviennent libres.
- **Pas de réservation jusqu'à une heure annoncée** (v1) : la durée d'une exploration est inconnue, et le drone peut mourir. La durée est **à redéfinir** : la v1 la calculait (cases inconnues / vitesse d'exploration mesurée), tu préfères des valeurs simples, et la réservation longue a échoué sur de grandes zones. Idée : une durée préremplie par taille de branche, libérée sur preuve (zone mortelle confirmée, épave vue, drone revu ailleurs).
- **Couverture supposée :** les cases le long des routes annoncées et des traces des autres valent moins (remplace `trail_gain` et `burgard_gain`).
- **L'explorateur ne lâche pas sa route pour le premier blessé** s'il y a un poste ou un drone libre mieux placé (`opp_cost`).

## 5. Connexité et drone isolé (plus tard)

**Ton commentaire sur la v1 :** des mesures en ligne trop compliquées ne valent pas le coup ; des valeurs préremplies ou plus simples, sans comportement codé en dur, liées au déplacement et à ce qu'on perd.

L'idée de la v1, à garder sous forme simple :
- le coût d'un drone isolé grandit avec son silence : doublons probables, blessés qu'il est seul à connaître, risque de mort ;
- chaque drone accepte un **petit détour** pour passer à portée radio si ce que ça évite vaut plus que le temps perdu ; un porteur fait de petits détours, un explorateur de plus grands ;
- un **vrai rôle relais** (`RELAY` est libéré pour lui) : un poste choisi, tenu pour un drone précis de l'autre côté de la coupure, libéré quand il revient.

**Avant de coder :** les parties à radio infinie (`record_debug --comm-range 0`) disent ce que la connexité peut rapporter au mieux. F02 g7, sans `opp_cost` : dernier sauvetage 5418 en radio infinie contre 5675 en radio normale. Les codes diffèrent un peu, et c'est **une seule graine** : à refaire sur le même code, avec d'autres cartes, avant de décider.

Ordre de la v1 pour le degré de connexité : 0 = branches et couverture supposée ; 1 = plus les postes et les petits détours ; 2 = une frontière coûte plus cher si elle demande beaucoup de relais ; 3 = réseau presque connecté imposé.

## 6. Autres points ouverts

- **Fusion de carte :** un drone mal placé efface les murs sûrs des autres pour les routes. « 2 couches ≥ 18 gardent le mur » : 6 à 26 % de murs effacés en moins au banc, 7 à 19 % de vraies cases inatteignables en plus au gonflage normal. Derrière une option, F01 d'abord.
- **Tâches invisibles :** le choix des tâches n'utilise que le gonflage normal (`perf/inatteignables.py` : 0 blessé caché sur 515 cas aujourd'hui).
- **Blessés mobiles :** suivre leur trajet plutôt qu'une seule position.
- **Blessés sur le passage :** `wounded_cost` à juger sur d'autres graines.
- **Cases en commun avec ta remarque :** zones mortelles qui convergent (fait), couloirs et portes qui divergent d'un drone à l'autre (pas revérifié).

## 7. Ordre proposé

1. Finir la base propre : d'autres graines, puis `opp_cost`.
2. Postes (§ 3) : le retard d'information, un poste, la même mesure ; puis le plafond ; puis `info_cost` en zone sans radio.
3. Branches, couverture supposée et rôle chercheur (§ 4). **En attente de ton accord avant de lancer.**
4. Connexité (§ 5), si les parties à radio infinie montrent un vrai gain.

Un changement à la fois, mesuré seul, court quand c'est possible.

## 8. Ne pas dupliquer le code (v1)

Une seule fonction de valeur pour les zones ; un seul « coût d'un pas » par drone, partagé par les détours, la liaison et `opp_cost` ; les branches viennent de `topo` / `keypoints` ; un seul fichier pour la connexité (`brain_conn.py`).
