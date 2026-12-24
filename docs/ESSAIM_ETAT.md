# État de l'agent `swarm` et des modèles (ancien point d'entrée du projet)

> **2026-12-18 : le point d'entrée du projet est maintenant [`docs/README.md`](README.md)** (deux agents, modèles, outils, carte des
> documents). Depuis le 2026-12-24 la soumission joue `agent_slam`; `swarm` est gardé (repli, comparaison). Ce fichier reste l'état de l'agent `swarm` (gelé) et des modèles, tel que revu le 2026-12-07 : nommage modèle / agent
> × oracle / réel (§ 1), pistes ouvertes (§ 5), ce qui n'a pas marché (§ 6). Rien ici ne concerne `agent_slam`, sauf le § 1 (score).

Pour reprendre le travail ou explorer le code. Revu le 2026-12-07. Le `README.md` de la racine est la documentation
du simulateur (dépôt d'origine, en anglais) : règles, capteurs, API, calcul du score.

## 1. Le projet en bref

> **Seul l'agent réel compte** : c'est lui qui joue le concours. Le modèle réel et les deux oracles sont des
> instruments de mesure pour trouver ce qui pèche chez lui et tester des idées vite. Les optimiser pour eux-mêmes ne
> rapporte aucun point : une règle ne vaut que si elle peut passer dans l'agent réel et y gagner, mesuré dans le
> simulateur.

- **Le défi** : 10 drones sauvent des blessés sur une carte inconnue (lidar, capteur sémantique, radio à 250 px, zones
  sans radio, sans GPS ou mortelles). Score officiel sur 100 : 50 × part des blessés sauvés, 20 × exploration,
  20 × santé des drones rentrés dans la zone de retour, 10 × vitesse (seulement si tout est sauvé et l'exploration
  dépasse 97 %). Limite de temps réel : 0,2 s par pas.

### Ordres de grandeur du score (à lire avant de comparer deux parties)

Score = 0,5 × % blessés sauvés + 0,2 × exploration + 0,2 × santé rendue + 0,1 × vitesse. Santé rendue = somme des pv
des drones **dans la zone de retour** à la fin / (10 drones × 40 pv). Vitesse = (pas max - pas du dernier sauvetage) /
pas max, **nulle** si un blessé manque ou si l'exploration est sous 97 %. Pas max : 7200 (F01, F02, F03), 5000 (M02),
15000 (G01). Code : `simulation/reporting/score_manager.py`, `gui_map/map_abstract.py` (`compute_score_health_returned`).

| Événement (10 drones, 40 pv chacun) | Points de score finale |
|---|---:|
| 1 pv perdu (un choc) | -0,05 |
| 10 pv perdus, ou 360 pas de plus au dernier sauvetage sur F01-F03 (**0,5 point**) | -0,5 |
| 100 pas de plus au dernier sauvetage : F01-F03 / M02 / G01 | -0,14 / -0,2 / -0,07 |
| 1 % d'exploration en moins (au-dessus de 97 %) | -0,2 |
| Drone vivant, plein de pv, **hors de la zone de retour** à la fin (même 6 px dehors) | -2,0 |
| Drone mort | -2,0 (ses pv n'y sont plus) |
| Exploration sous 97 % : la vitesse tombe à 0 d'un coup | -5 à -8 |
| Un blessé non sauvé, sur 14 / 20 / 6 blessés (F01 / F02 / M02), vitesse perdue comprise | -9 / -8 / -16 environ |

Lecture : **0,5 point est beaucoup** (10 pv ou 360 pas) ; un drone resté à la limite de la zone de retour pèse autant que
40 chocs ; un blessé oublié pèse 4 à 8 drones perdus. Mais une partie est chaotique : un changement d'un pixel dans une
estimation (F01 g11, 2026-12-18) a fait passer 94,64 -> 93,74 (santé 97,0 -> 88,5 % : un drone garé à 6 px hors de la zone
de retour). **Une comparaison ne vaut qu'au-delà d'une graine** : au moins 3 graines par carte, et lire la santé rendue
et la vitesse à part avant de conclure.

### Quatre façons de jouer une carte : modèle ou agent, oracle ou réel

Tout sert un seul but : améliorer l'**agent réel** (celui du concours) ou trouver ce qui pèche encore chez lui. Deux
distinctions, croisées :

| | **oracle** : carte et blessés connus au pas 0 | **réel** : carte inconnue, il faut chercher |
|---|---|---|
| **Modèle** : hors simulateur, trajectoires parfaites, pas de choc, vitesse mesurée sur l'agent | **modèle oracle** : seulement des allers-retours base -> blessés, répartis au mieux entre les drones. Le dernier sauvetage le plus tôt possible. `perf/reference.py` (fonction `borne`) | **modèle réel** : mêmes portées de capteurs, radio 250, carte de chaque drone, coordination à tester. Versions V0 à V8. `perf/modele/`, `perf/modele_ref.py` |
| **Agent** : notre agent dans le simulateur (vraie physique, évitement, chocs) | **agent oracle** : carte vraie et blessés injectés, radio infinie. `perf/oracle_run.py` | **agent réel** : le concours. `src/swarm_rescue/solutions/`, parties par `perf/record_debug.py` |

Les écarts, mesurés sur le **dernier blessé ramené** (seul temps qui compte au score) :
- **réel - oracle**, sur une même ligne = ce que coûte la **recherche** (découvrir la carte et les blessés) ;
- **agent - modèle**, dans une même colonne = ce que coûte l'**exécution** (trafic, évitement, chocs, changements
  de cible, répartition).
On améliore le modèle réel en essayant des règles (une minute pour 4 cartes) ; on rapproche l'agent réel du modèle
réel en corrigeant l'exécution ou en reprenant une règle qui a fait ses preuves dans le modèle.

Exemple, F02, dernier sauvetage en pas (agent : une graine ; modèle réel : V6, 3 graines) :

| | oracle | réel | recherche (réel - oracle) |
|---|---|---|---|
| modèle | 2971 | 4183 | 1212 |
| agent | 4330 | 5392 | 1062 |
| **exécution (agent - modèle)** | 1359 | 1209 | |

Avec tout connu (colonne oracle), l'agent est 1359 pas plus lent que le modèle : là, c'est l'exécution. Mais partie réelle
contre partie réelle, son retard vient surtout de la découverte du dernier blessé (F02, F03, M02), sauf sur F01 :
voir `docs/comparaison.md`, § 4.

### Versions stables : à quoi comparer

| | Version stable | Mesures de référence |
|---|---|---|
| modèle réel | **V8** (`perf/modele/reglages.py`, `STABLE`) | `python perf/tableau_points.py` (défaut : V8 contre l'agent réel) ; `perf/modele/ETAT.md` |
| agent réel `swarm` | **commit `a846c3b`** (02/12), dernière série complète de référence : `run_e9db78b_2026-12-04` | [`docs/agent_essaim/README.md`](agent_essaim/README.md) (scores par carte et archive), [`docs/serie_e9db78b_2026-12-04.md`](serie_e9db78b_2026-12-04.md) (analyse) |
| agent oracle | même code, F02 seulement | même série, § 6 |
| modèle oracle | pas de versions (un calcul) | `debug_export/reference/*_mesuree.json` |

Une nouvelle version se juge contre la stable, au moins 4 cartes x 3 graines pour le modèle, plusieurs graines pour
l'agent ; si elle est meilleure, elle devient la stable (mettre à jour ce tableau).

Anciens noms, encore présents dans les notes datées : « optimal », « borne », « transport seul », « modèle A » =
modèle oracle ; « modèle de référence », « référence », « modèle optimal » (dossier vidéo), « modèle essaim » = modèle
réel (ou ses générations précédentes) ; « vrai agent » = agent réel ; « information parfaite », « oracle » = agent oracle.

## 2. Où on en est (2026-12-07)

**Comparaison détaillée de l'état stable** (agent réel, modèle réel, oracles ; chiffres par carte, où l'agent perd,
limites de chaque niveau) : **`docs/comparaison.md`**.

**Agent `swarm`** : dernière série complète de référence du 04/12, une graine par configuration
([archive et scores par carte](agent_essaim/README.md), [analyse détaillée](serie_e9db78b_2026-12-04.md)) :

| Configuration (finales 2025-26) | Nous | Maximum possible | Meilleure autre équipe (106) |
|---|---|---|---|
| 01 sans zones / sans radio | 92,47 / 93,68 | 96,48 | 85,2 / 79,6 |
| 02 sans zones / zone mortelle | 86,98 / 85,22 | 87,50 / 85,50 | 83,9 / 64,8 |
| 03 sans zones / sans GPS | 94,47 / 94,68 | 96,85 | 84,9 / 51,1 |
| MapMedium02 toutes zones | 95,08 | 96,32 | (hors challenge) |

Devant toutes les équipes du challenge sur les 6 configurations. Il reste 0,3 à 4 points par carte, surtout en
**vitesse** (dernier blessé ramené 1,4 à 1,8 fois plus tard que le modèle oracle) et en **santé sur
F01** (chocs entre drones dans la zone sans radio).

**Modèle réel** (stable V8) : 93,4 points en moyenne (4 cartes x 3 graines, 10 drones) contre **91,8** pour l'agent
réel dans les mêmes configurations de zones, soit **1,5 point d'écart** : vitesse +0,8 (dernier blessé ramené 861 pas
plus tôt en moyenne), santé +0,5 (en partie flatteur : le modèle ne compte ni dégâts ni zone de retour), exploration
+0,2. Entre les versions de coordination du modèle, 0,1 point au plus ; ni le partage d'information ni un partage
parfait des cartes n'y gagnent. Détail : `perf/modele/ETAT.md`, « Pour reprendre ».

**Exploration d'abord (2026-12-09)** : dans le modèle (V9mf) comme dans l'agent (`opp_cost`), on trouve plus tôt, mais
on ne ramène pas plus tôt. En radio 250, le trouveur est seul à savoir dans 48 à 67 % des découvertes de l'agent, et le
blessé attend 700 à 800 pas. Ce qui coûte, c'est que personne d'autre ne sait qu'il y a un blessé à ramener
(`docs/paquet_A.md`, § 2 ; `perf/modele/ETAT.md`, « Exploration d'abord »).

## 3. Les documents, et dans quel ordre les lire

| Document | Contenu | Statut |
|---|---|---|
| `docs/ESSAIM_ETAT.md` (ici) | état de `swarm` et des modèles, pistes ouvertes | daté (07/12) ; la carte des documents est dans `docs/README.md` |
| `docs/comparaison.md` | agent réel contre modèle réel et oracles : points, dernier sauvetage, où l'agent perd, limites | **à refaire quand une version stable change** |
| `src/swarm_rescue/solutions/swarm/README.md` | architecture : qui fait quoi (modules), un pas de `Brain.step`, pose, carte, objets, radio | à jour (structure) ; résultats datés |
| `src/swarm_rescue/solutions/swarm/MECANISMES.md` | toutes les règles spéciales codées à la main, avec où les trouver | **à jour, à tenir** |
| `src/swarm_rescue/solutions/agent_slam/README.md` | **agent soumis depuis le 2026-12-24** (`my_drone_eval.py`) : voir `docs/README.md`. L'ancien (`solutions/swarm/`, `solutions/drone.py`) est **à garder** : repli et comparaison | à tenir |
| `src/swarm_rescue/solutions/swarm/ZONES.md` | zones sans radio et mortelles : fait, mesures, à faire | à jour |
| `docs/radio.md` | la radio du simulateur : limites, délai, zones, pièges (pour coder la communication) | stable ; à revérifier si le simulateur change |
| `docs/OPTIONS.md` | les options de `config.py` et leur avis (garder, essai, retirer) | **à tenir** (`python perf/options.py` le vérifie) |
| `codegraph/v1/agent_graph.html` | graphe cliquable de l'agent, capteurs -> commande (ouvrir dans un navigateur) | **à tenir** (`python codegraph/v1/agent_graph.py` le régénère et signale les références mortes) ; tout l'outillage de graphe est dans `codegraph/` (voir son README) |
| `perf/README.md` | outils de mesure, commandes, durées | à jour |
| `perf/portage2/PLAN_AGENT.md`, `ETAT.md` | porter un blessé à deux : banc, résultats, estimation du gain sur les parties déjà jouées, plan (rien dans l'agent) | à valider |
| `perf/modele/ETAT.md` | modèle hors simulateur : conclusions, essais, pistes | **à jour, à tenir** |
| `docs/serie_e9db78b_2026-12-04.md` | série de référence de l'agent réel `swarm` (`a846c3b`) : challenge, maximum possible, agent oracle sur F02, problèmes | analyse de la référence stable (anciens noms : voir § 1) |
| `docs/agent_essaim/README.md` | point d'entrée de la référence stable `swarm` : scores par carte, précautions de comparaison et archive complète | **base de comparaison long terme** |
| `perf/COMPETITION.md` | scores des autres équipes du challenge | stable |
| `docs/HISTORIQUE.md`, `docs/releases/` | ce qui a été fait, par étape (tags git `etape-1` à `etape-5`) | historique |
| récap du 02/12, bilan des collisions du 01/12 | supprimés le 2026-12-07 (réglé ou repris ici, § 5) ; lisibles par `git show b7b7828:docs/recap_2026-12-02.md` et `git show f50a90f:docs/bilan_collisions_2026-12-01.md` | dans git |
| `docs/paquet_A.md` | proposition « postes et partage d'information », jamais codée | priorité baissée (bandeau en tête) |
| `debug_export/LISEZMOI.txt` | index des parties enregistrées (hors git : vidéos, journaux, boîtes noires) | à compléter à chaque série |
| `TD_slam/` | rapport de TD SLAM | sans lien avec l'agent |

Le code fait foi : chaque module de `swarm/` commence par une docstring qui explique le pourquoi, et chaque paramètre
de `config.py` a son commentaire.

## 4. Mesurer

- Une partie complète, journal et score officiel : `python perf/record_debug.py --map <Carte> --seed 7 --steps 0 --idle 200 --no-video`
  (`--zones ...`, `--bb` pour la boîte noire, `--comm-range 0` pour la radio infinie, `--set option=valeur`).
- Comparer deux parties ou deux séries : `perf/compare_runs.py`. Points officiels modèle réel contre agent réel :
  `perf/tableau_points.py`. Agent oracle : `perf/oracle_run.py`. Modèle réel : `perf/modele_ref.py`.
- Le reste (temps de calcul, chocs, zones, cartes, pose...) : `perf/README.md`.
- Règles de travail : parties courtes et sans fenêtre quand c'est possible ; au moins 2 graines avant de conclure (une
  seule graine = un indice) ; juger le modèle en radio 250 (la radio infinie n'est qu'une aide) ; demander avant de
  changer un comportement collectif de l'agent.

## 5. Pistes ouvertes, par points en jeu

Statut de la preuve entre crochets. Détail dans le document cité.

0. **Retour à la base quand le temps réel coupe la partie, jusqu'à environ 17 points** [lu dans le code, une graine ;
   à traiter plus tard]. L'agent rentre selon la limite de **pas** seulement (`drone.py` : `t_limit =
   max_timestep_limit`) ; il ne regarde pas le temps réel. Si la partie est coupée par le temps, les drones restent
   dehors et la santé rendue (20 % du score) est perdue. Vu sur `MapIntermediate02` à 270 s : santé rendue 10 à 20 %,
   contre 96 % en partie complète (sans zones). 4,5 à 5 pas/s avec 10 drones (`perf/COMPETITION.md`).
0 bis. **Intermédiaire 1 (1 drone) : exploration et vitesse** [10 parties locales, 08/12 ; `perf/COMPETITION.md`].
   Officiel 94,41 et 95,39 (8e sur 15). La vitesse ne compte que si l'exploration dépasse 97 % (code ; le site écrit
   100 %).
   - **Le drone repart explorer pour presque rien après la dépose** : à lire avant de corriger,
     `docs/probleme_petits_restes.md`. Sans effet sur le score ici, mais ce serait plus efficace, et des ombres
     oubliées coûtent parfois des points ailleurs (F02, F03).
   - **Règle des 200 px** : le lidar voit à 300 px, le score ne compte qu'à 200 px du trajet. Question à poser aux
     organisateurs (la règle peut-elle évoluer ?) ; en attendant, noté, pas codé.
   - **Vitesse de croisière à augmenter, puis tester.** À vide : réglée à 4, max physique environ 11 px/pas. En portant :
     3,2 pour un max de 3,6, mais 2,4 de moyenne (virages, freinages). Essai interrompu (6 à vide, 4,5 en portant,
     5 graines sans zones, `debug_export/intermediaire1_vitesse_2026-12-08/`) : dépose 100 à 150 pas plus tôt sur
     4 graines, 90 pas plus tard sur 1, aucun choc ; graine 2 à 96,7 % d'exploration, donc vitesse nulle.
1. **Santé sur F01 sans radio, environ 0,75 point** [une graine] : 15 des 23 points de vie perdus dans le couloir de
   droite, surtout des drones sans mission qui rentrent à contresens (série e9db78b, § 7.1 ; outils
   `perf/hits_context.py`, `perf/collision_why.py`). Décision collective à prendre (sens de passage, autre route de retour).
2. **Vitesse : l'exécution** [une partie] : 1359 pas entre l'agent oracle et le modèle oracle sur F02
   (série e9db78b, § 6). À décomposer blessé par blessé contre le modèle (`perf/compare_runs.py`) : attente, aller,
   retour, changements de cible. Jouer l'agent oracle sur F01.
3. **Dérive de F01 graine 11** [une graine, tendance sur 3 commits] : dernier sauvetage 2894 -> 3401 -> 3579 (série
   e9db78b, § 7.2). D'autres graines, puis chercher le commit.
4. **Pièces oubliées** (voir aussi les ombres, `docs/probleme_petits_restes.md`) [à vérifier sur l'agent réel] : dans le modèle, une pièce dont l'entrée n'est vue qu'en biais
   (frontière d'une case) était ignorée tant qu'il restait de grandes frontières : F01, 2 blessés trouvés 2400 pas trop
   tard (corrigé le 07/12, `perf/modele/ETAT.md`, « Petites frontières »). L'agent réel juge déjà la région derrière
   la frontière (`pathing.frontiers`, depuis le 01/12) ; à vérifier sur ses journaux qu'aucune pièce n'y attend
   longtemps pour une autre raison (instant de découverte de chaque blessé contre premier passage près de lui).
5. **Fin de partie longue sur F01** [une partie, sans effet sur le score] : 2300 pas entre le dernier sauvetage et
   l'arrêt (série e9db78b, § 7.4).
6. **Autres graines sur toutes les cartes** et temps de calcul mesurés sans parallélisme (série e9db78b, § 7.5).
7. **Grande carte** (dessinée le 10/12, jouée par le modèle seulement, pas par l'agent) : `MapGrande01`, 3400 x 2200, trois grandes zones à un
   seul passage chacune ; pour observer la répartition de l'essaim (`perf/modele/ETAT.md`, « Grande carte »).
8. Zones : intention annoncée avant d'entrer dans une zone sans radio, épave attribuée à un drone vivant (`ZONES.md`, « À faire »).
9. **Le monde change après avoir été vu : blessés mobiles et portes** [blessés : observé ; portes : lu dans le code].
   Un seul problème sous deux formes, à traiter par une solution commune : l'agent garde comme vrai ce qu'il a vu une
   fois.
   - **Blessés mobiles** : parfois plus retrouvés après s'être déplacés, et encore des doublons (idée : suivre leur
     trajet, pas seulement leur position). Voir aussi `docs/paquet_A.md`, § 5.
   - **Portes** (nouveauté du challenge : des murs disparaissent et ouvrent de nouvelles zones ;
     `DisappearingWall`, carte de test `MapDoors01`) : un mur vu reste un mur dans la carte, et rien ne renvoie un drone
     vérifier. Le pas de la dernière porte serait donné à l'agent (annoncé en réunion, format inconnu).
     Mesure (agent réel, `MapDoors01`, graine 7, 07/12 ; `debug_export/portes_2026-12-07/`) : **4 blessés sur 12**,
     score 56,55. Seules la pièce ouverte et celle de la porte 150 sont visitées ; les pièces des portes 300, 450, 600
     et 1200 jamais. Les 10 drones sont sans mission à la base au pas 800 et y restent. L'exploration affiche pourtant
     99,4 % : le simulateur la rapporte à la zone accessible au départ.
9 bis. **Porter le dernier blessé à deux, environ 0,2 point, plutôt moins** [estimé le 10/12 sur 8 parties de l'agent
   actuel, aide au repos et au courant par radio ; banc à part ; rien dans l'agent] : le banc donne 20 à 30 % de temps de portage en moins ; plan et pièges dans
   `perf/portage2/PLAN_AGENT.md`. Changement collectif : à valider avant de coder.
9 ter. **Portage à deux (`agent_slam`) : l'aide accroche trop tard, ou jamais** [6 parties ; demande d'Alexandre, 24/12 ;
   à traiter plus tard]. Elle va plus vite que le porteur, elle ne devrait pas peiner à le rattraper ni à saisir le blessé :
   6 accroches sur 28 aides parties. Mesures et pistes : README d'`agent_slam`, § 8, « Point ouvert ».
10. Petits points repris du récap du 02/12 (supprimé, `git show b7b7828:docs/recap_2026-12-02.md`) :
   - stationnement : des drones garés se bloquent au bord de la zone de retour (M02) ; sans doute lié à la fin de
     partie longue de F01 (piste 5) ;
   - dépose : une surface du centre mémorisée fausse fait encore perdre 150 pas (viser la surface vue en direct, pour
     tous les porteurs : pas codé) ;
   - F02 g11, radio infinie, `opp_cost` : le blessé n° 17, près du drone mort, n'est plus visé après le pas 4000
     (la zone rouge ferme peut-être un accès) ; cause non établie ;
   - murs disputés : la règle « 2 couches » protège les frontières, pas les routes (le mur reste effacé pour elles) ;

## 6. À ne pas reprendre sans nouvelle mesure

Diagnostics ou idées qui ont l'air prometteurs mais que les mesures n'ont pas confirmés.

- **Le partage d'information comme goulot** (paquet A, messagers, navettes, relais, plan partagé, suiveurs) : rien
  de mesurable dans le modèle en radio 250 ; suiveurs et relais en chaîne déjà retirés de l'agent. Exception mesurée le
  2026-12-09 : avec `opp_cost`, le retour des blessés trouvés par un explorateur isolé (`docs/paquet_A.md`, § 2).
- **`opp_cost`** (coût d'opportunité d'un blessé) : 2 graines en radio infinie sur F02, -40 % d'exploration, un blessé
  jamais pris ; désactivé (`docs/OPTIONS.md`).
- **`wounded_cost`** (routes autour des blessés) : actif, mais M02 g7 moins bon avec (une graine) ; à rejouer.
- **Porteur « le plus loin d'abord »** (`lpt` dans le modèle) : moins bon ; l'ordre des courses ne change pas la fin
  d'un porteur.
- **Indice des 134 GOTO_WOUNDED** de l'agent oracle (série e9db78b, § 6) : compte des changements de cible,
  pas des trajets ratés ; non vérifié.
- **« La fin de partie de F01 bloque sur des cartes pas à jour »** (écrit le 07/12 puis réfuté le même jour) : la
  pièce était connue de tous ; c'était un défaut de frontières du modèle. Le contrôle « carte parfaite » ne gagne plus
  rien une fois ce défaut corrigé.
- **« Finir la pièce avant de partir »** (`poche`, V7 du modèle) : sans effet net, même avec des seuils à la taille
  d'une pièce.
- **Santé du modèle** : optimiste (ni dégâts ni zone de retour) ; ne pas lire son +0,4 de santé comme un gain possible.

## 7. Tenir la doc à jour

Quand l'agent change : `MECANISMES.md` (règle ajoutée ou retirée), `docs/OPTIONS.md` puis `python perf/options.py`,
`codegraph/v1/agent_graph_spec.py` puis `python codegraph/v1/agent_graph.py`, et la ligne de la section 2 ici si un résultat change.
Quand le modèle change : `perf/modele/ETAT.md`. Une nouvelle série : une note dans `docs/` et une ligne dans
`debug_export/LISEZMOI.txt`.
