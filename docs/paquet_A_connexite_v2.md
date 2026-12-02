# Paquet A, version 2 : exploration, connexité et postes

Statut : **proposition.** Du lot A-0, les points 2 (en partie), 3 et 5 sont codés et testés ; le 6 est abandonné ; le reste n'est pas codé (état : § 2). Remplace `paquet_A_connexite.md` (v1, gardé avec tes commentaires). Mesures et
analyse du code : `docs/recap_2026-12-02.md`.

## 0. Ce qui a changé depuis la v1

**Déjà fait** (v1, § 7 à 7 ter) :
- zones sans radio en entrées et sorties (`e242ed2`, `a568551`) :
  - passages et liens en mémoire fusionnée, plus de limite à 8 ;
  - une zone = des entrées reliées par un drone entré par l'une et ressorti par l'autre ;
  - comptage des drones dedans ou en route (`zones.count_drones`), plafond `nocom_cap` ;
  - « tell » vers la base ;
- zone mortelle en goutte d'eau qui converge vers la plus petite (`ec068e8`) ;
- partage de carte « à jour mais troué » corrigé (`9157e4e`) ;
- évitement v3 et places de dépose (série du 01/12 : pv perdus divisés par 3 à 20).

**Tes commentaires pris en compte :**
- pas de grandeurs mesurées en ligne compliquées (§ 4 de la v1) : des valeurs simples, préremplies, en pas de drone ;
- pas d'anneau autour de la base : les drones sans tâche se garent normalement dans la zone de retour ;
- des postes aux entrées des zones sans radio, qui retransmettent et comptent ;
- `info_cost` seulement en zone sans radio ;
- le relais émergent est désactivé, et un vrai rôle relais viendra plus tard ;
- `opp_cost` : à activer (pas encore fait). Mesuré en radio infinie sur F02, 2 graines : -37 à -42 % d'exploration, sauvetages plus tardifs au début, plus rapides à la fin, un blessé jamais pris sur g11 (récap § 8.7).

**Nouveaux constats (série du 01/12),** qui passent avant le reste parce qu'ils faussent toute mesure d'exploration :
- **A7 : frontières fantômes.** Des tuiles reçues érodent, dans la somme des couches, un mur à faible preuve (trou de 4 cases, 32 px). L'intérieur inconnu du bloc est alors compté comme une zone à explorer. Couche fautive non identifiée. F02 g7 : 2 zones fantômes, 38 prises par 9 drones en fin de partie. **Réglé** (murs disputés, récap § 3.1) : plus aucune exploration après le dernier sauvetage sur F02 g7.
- **A8 : une zone réservée ne survit pas à la portée radio.** La réservation d'une zone tombe 10 pas (`lease`) après le dernier état reçu du tenant. Les drones garés reprennent la zone par vagues dès que l'explorateur sort de portée. F02 g13 : une zone prise 21 fois en 1 000 pas. **Laissé tel quel :** la réservation longue a été essayée puis retirée (elle retardait les derniers blessés de M02) ; 10 pas, et les rôles du paquet changeront la question.
- **A9 : retard de carte dans les zones sans radio.** M02 : D3 et D1 réexplorent l'intérieur de la zone sans radio que D4 avait vu (v1, § 7 bis). Mesuré avec `perf/map_lag.py` (recap § 3.5) : c'est un **retard**, rien n'indique un bug du protocole. Il manque à D3 400 à 1 500 versions sur chaque origine ; rattrapage une fois relié observé sur D0 seulement (environ 100 pas).

## 1. Problèmes (v1 + nouveaux)

| # | Problème | Où on le traite |
|---|---|---|
| A1 | Exploration en double (42 à 67 % des cibles déjà vues) | A-0 (A7, A8), A-1 (postes), A-2 (branches) |
| A2 | Réseau éclaté sur les grandes cartes | A-3 (connexité) ; référence : parties à portée infinie |
| A3 | Information non transmise | A-1 (`info_cost` en zone sans radio, postes) |
| A4 | Drones libres loin des fronts | A-0 (`opp_cost`), A-2 |
| A6 | Blessés mobiles oubliés | A-2 (rôle chercheur) |
| A7 | Frontières fantômes (murs érodés) | réglé (A-0, point 5) |
| A8 | Réservations de zones perdues hors de portée | laissé à 10 pas ; rôles et postes (A-1, A-2) |
| A9 | Retard de carte autour des zones sans radio | A-1 |

## 2. Lot A-0 : base propre (petit, à faire en premier)

Le but : partir d'un comportement normal et lisible, sans options mortes, et sans les deux défauts qui font réexplorer en fin de partie. Chaque point est mesuré seul.

1. **Ménage des options** (inventaire : recap § 4). On retire les options mortes, les autres deviennent le comportement normal. **Pas fait.** Le mode plan est gardé pour l'instant (ta décision).
2. **`RELAY` → `IDLE` avec une place** (recap § 2.5). Le stationnement, l'écartement devant les porteurs et la priorité de passage passent sur `IDLE`. La vérification d'un voisin tu prend son propre nom de mission (« poste d'observation »). « tell » reste un état de `_probe`. `RELAY` est libéré pour le futur rôle relais (§ 7). **Fait** pour le stationnement (`IDLE` avec sa place) ; vérification et « tell » utilisent encore `RELAY`.
3. **Relais émergent désactivé** : `goal = pose.pos` sur point d'articulation, et `cut_penalty`. **Fait** (`relay_hold` = faux).
4. **`opp_cost` activé.** **Pas fait.**
5. **A7, murs érodés.** Agir sur la **fusion** des couches (`gridmap.view`). Une largeur minimale d'ouverture ne suffit pas : le trou mesuré fait 32 px, et le couloir de 39 px de la carte 01 doit rester une frontière. **Fait :** murs disputés, barrière pour les frontières seulement, les routes gardent la somme (récap § 3.1). À surveiller : au banc, quelques vraies frontières disparaissent aussi (8 sur 87 sur F02 g13). Complété par la règle à 2 couches (récap § 8.1).
6. **A8, une zone réservée dure comme un blessé réservé.** La réservation vaut jusqu'à l'arrivée annoncée sur la route du tenant, plus un temps d'exploration simple et prérempli (par exemple 300 pas), au plus 600 pas. Elle tombe tout de suite sur une preuve : mort, épave, ou tenant revu ailleurs sans elle. Même règle que `tasks.claims` pour les blessés, pas de cas particulier. **Abandonné** après essai (aller et retour annoncés) : dernier blessé de M02 pris 320 à 420 pas plus tard qu'avec le code de la nuit, sur 3 graines (récap § 3.2). On garde 10 pas.

Fait aussi, hors paquet : places de dépose et porteur par du connu (récap § 2.1 et 2.3) ; blessé sur le passage, fusion des doublons, mode plan (récap § 8).

**Mesures A-0** : explorations lancées après la dernière frontière réelle, reprises de la même zone, score. Parties : F02 g7, F02 g13, M02 g7. Résultats des parties complètes (une graine par carte) : récap § 7 ; outil : `perf/explo_fin.py`.

## 3. Lot A-1 : postes aux zones sans radio (le cœur du paquet)

### 3.1 Ce qu'est un poste
- **Une tâche comme les autres** : `("p", identité de l'entrée)`, même enchère (coût de chemin), même règle d'arbitrage.
- **Créée** quand une zone sans radio a une entrée confirmée **et** du travail : un drone dedans, ou une zone à explorer derrière l'entrée.
- **Disparaît** quand personne n'est dedans et qu'il n'y a plus rien à explorer derrière, ou au retour de fin de partie.
- **Une seule par zone sans radio :** à l'entrée la plus passée (le plus de passages). Une deuxième entrée n'a de poste que si des drones y passent vraiment.
- **Où :** quelques dizaines de px **avant** la ligne d'entrée, côté radio (`Entry.frame` : along < 0), hors du couloir si possible (`_park_spot` / `_yield_place` savent déjà chercher une place libre hors des passages).
- **Qui le tient :** l'enchère. Le premier qui découvre la zone (demi-tour de `_probe`) est déjà devant l'entrée, donc le moins cher : il prend naturellement le poste, comme tu le proposais, sans règle spéciale. Un explorateur qui a mieux à faire reste libre de céder sa place, à `claim_margin` près.
- **Sa valeur** (préférence, pas enchère) : la même unité que `opp_cost`, des pas de drone. Elle vaut en gros le travail perdu par un drone qui entrerait pour rien, multiplié par le nombre de drones qui passent. On prend une valeur préremplie (comme `verify_bonus`), à régler sur M02 et F02. Rien n'est mesuré en ligne.

### 3.2 Ce que fait le poste (mémoire physique à l'entrée)
- **Relaie** : le gossip relaie déjà tout ce qu'il reçoit. Placé là, il croise chaque drone qui entre ou sort et lui transmet carte, zones mortelles et blessés (A9 : la zone mortelle de M02 arrivait en 130 à 520 pas aux autres).
- **Compte les entrées et les sorties.** Il entend un drone se taire en passant la ligne, ou ressortir. Il publie l'état de la zone : qui est dedans, depuis quand, et ce que chacun visait (sa tâche et sa cible au moment d'entrer). C'est un **fait observé**, plus fiable que la déduction actuelle (`count_drones` : tu près d'une entrée, ou route qui y entrait).
- **Garde les réservations de ceux qui sont dedans** (seul cas de réservation longue du paquet ; ne pas y bloquer une grande frontière pour tous, c'est ce qui semblait gêner sur M02)**.** La tâche annoncée par un drone entré reste réservée, publiée par le poste, tant qu'il n'est pas ressorti ou présumé mort. C'est ce qui permet de « dire au nouvel explorateur : ne viens pas » (ton commentaire du § 7 bis), même si le premier explorateur n'est pas encore ressorti.
- **Plafond :** `nocom_cap` s'appuie sur le compte du poste. Le plafond actuel ne marche pas faute de coordination : il ne sait pas qui est dedans. On garde la règle actuelle (au-delà du plafond, ses zones ne sont plus proposées), avec un vrai nombre.
- **« Pas tous en même temps » :** au plus un drone **en route** à la fois vers une même entrée pendant qu'un autre y entre (même règle de réservation : la tâche d'entrée est prise). Le suivant attend la sortie ou le délai.

### 3.3 `info_cost` seulement en zone sans radio
- Dans une zone sans radio, un drone accumule des cases que personne n'a. Sa préférence pour les tâches qui le ramènent **au poste**, ou à une entrée connue de sa zone, grandit avec ces cases non transmises. Mêmes paramètres qu'aujourd'hui (`info_w`, `info_cap`), mais :
  - l'ancre est le poste, pas « un drone vu il y a moins de 150 pas » ;
  - c'est actif seulement quand je suis dans une zone sans radio (`my_nocom_zone`).
- Effet attendu : l'explorateur ressort de lui-même annoncer sa carte quand elle vaut le détour (piste du v1, § 7 bis), et le poste la diffuse. Hors des zones sans radio, plus rien, puisque c'est là que l'option faisait revenir les explorateurs pour rien.

**Mesures A-1** (outils existants) :
- retard d'information : pas entre un fait (passage, zone mortelle, case vue) et sa connaissance par chaque drone (`perf/map_lag.py`, `perf/zone_trace.py`) ;
- nombre de drones dans la zone sans radio : compte du poste contre la vérité (`perf/nocom_offline.py`) ;
- exploration en double dans la zone ;
- score.

Parties : M02 g7 toutes zones, F01 sans radio g11 et g13.

## 4. Lot A-2 : branches, couverture supposée, rôle chercheur (v1, § 2 et 3, allégés)

- **Une seule fonction de valeur** des zones sur la carte topologique (`world.topo`, déjà calculée) : inconnu de la branche, plus ancienneté de la dernière observation (blessés mobiles). Le rôle dépend du terme qui domine : explorer (`EXPLORE`) ou chercher (`SEARCH`, nouvelle lettre). `search_idle` et ses blocs de 120 px disparaissent au profit du terme d'ancienneté.
- **Chaque explorateur tient une branche** (sous-arbre derrière une porte), pas un point. Quand elle se divise, il garde la sienne ; les autres deviennent des tâches libres. La durée de la réservation est à redéfinir (A-0, point 6, abandonné) : une branche est justement une grande zone, et la réservation longue y a fait perdre du temps. Plus de formule `U_B / r` : un temps prérempli par taille de branche suffit, par exemple les cases inconnues de la branche à 0,5 case par pas.
- **Couverture supposée** : les cases le long des routes annoncées et des traces des autres valent moins. Elle remplace `trail_gain` et `burgard_gain`, retirés en A-0.
- **L'explorateur ne lâche pas sa route pour le premier blessé** s'il y a un poste ou un drone libre mieux placé (enchère, `opp_cost` compris).
- **Drones sans tâche :** garés dans la zone de retour (places de départ, `_park_spot`). Pas d'anneau autour de la base.

## 5. Lot A-3 : connexité (plus tard, v1 § 4 simplifié)

- **Référence d'abord** : les mêmes parties à portée radio infinie (`record_debug --comm-range 0`). L'écart de score donne le **maximum** que la connexité peut rapporter sur chaque carte. Si l'écart est petit, A-3 ne vaut pas sa complexité.
- **Si ça vaut le coup :** le coût d'un drone isolé en pas de drone, avec des valeurs préremplies (pas d'estimation en ligne de `r`, `ρ`, `h`), des détours selon le coût d'un pas de chaque drone, et un vrai rôle **relais** (`RELAY`, § 7) à la place du relais émergent.

## 6. Ordre et tests

1. **A-0**, ce qui reste : ménage des options, `opp_cost`, et d'autres graines (F01, F03) pour juger les corrections déjà codées.
2. **Parties de référence à portée infinie** (F02 g7, M02 g7, F01 g11), qui fixent le plafond de A-1 et A-3.
3. **A-1** : postes, puis `info_cost` en zone sans radio.
4. **A-2**, puis **A-3** selon les résultats de l'étape 2.

Une partie à la fois, courte quand c'est possible (murs érodés : hors ligne sur les cartes enregistrées).

## 7. Le futur rôle relais (note, hors paquet)

Ce qui remplacera le relais émergent, sans être codé ici :
- un poste choisi, pas l'endroit où l'on se trouvait ;
- tenu pour un drone précis, de l'autre côté de la coupure, et pas parce que « quelqu'un travaille quelque part » ;
- libéré quand ce drone revient.

Le poste de zone sans radio (A-1) en est le premier cas particulier. Les mêmes règles (tâche, enchère, mémoire physique) serviront au relais général.
