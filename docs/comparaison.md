# Agent réel, modèle réel et oracles : où en est la version stable

> **Seul l'agent réel compte** : c'est lui qui joue le concours. Le modèle réel et les deux oracles sont des
> instruments de mesure pour trouver ce qui pèche chez lui et tester des idées vite. Les optimiser pour eux-mêmes ne
> rapporte aucun point : une règle ne vaut que si elle peut passer dans l'agent réel et y gagner, mesuré dans le
> simulateur.

État au 2026-12-07. **Agent réel `swarm` de référence : commit `a846c3b`** (série `run_e9db78b_2026-12-04`, archivée dans [`docs/agent_essaim/`](agent_essaim/)). **Modèle réel stable : V8.**
Les noms (modèle / agent x oracle / réel) sont définis dans `docs/ESSAIM_ETAT.md`, § 1. La comparaison aux autres équipes du
challenge est ailleurs (`docs/serie_e9db78b_2026-12-04.md`, § 4) ; ici, on compare nos quatre façons de jouer une carte,
pour savoir ce qui pèche encore chez l'agent réel et ce que vaut chaque chiffre.

## En bref

- **Score officiel, moyenne des 4 cartes, 10 drones** : modèle oracle (maximum possible) **93,8**, modèle réel V8
  **93,4**, agent réel **91,8**. Le modèle réel est à 0,4 point du maximum ; l'agent réel à 1,6 point du modèle réel.
- Les points qui manquent à l'agent réel sont en **vitesse** (dernier blessé ramené 400 à 1400 pas après le modèle
  réel) et en **santé** (chocs, surtout F01 ; le modèle ne compte pas les chocs, cet écart est en partie flatteur).
- **D'où vient le retard du dernier sauvetage** (une partie par carte) : sur F02, F03 et M02, surtout de la
  **découverte** du dernier blessé (350 à 1300 pas plus tard que dans le modèle) ; sur F01, surtout de **ce qui suit la
  découverte** (dernier connu +380 pas, dernier ramené +1436).
- Partout, l'agent réel a **plus de drones sans tâche** (début de partie surtout), **plus de distance par sauvetage**
  (+20 à +60 %) et **plus de changements de mission** (+40 à +130 %) que le modèle réel.
- Avec tout connu d'avance (oracles, F02 seulement), l'agent est 1359 pas plus lent que le modèle : là, c'est
  l'exécution (trafic, évitement, répartition, changements de cible).

## 1. Ce qui est comparé, et d'où viennent les chiffres

| | Source | Graines | Configuration des zones |
|---|---|---|---|
| modèle oracle | `perf/modele/monde.borne` (`perf/reference.py`), vitesse mesurée sur l'agent | calcul | zone mortelle de F02 et M02 contournée |
| modèle réel V8 | `perf/tableau_points.py` (points, 3 graines) ; `perf/modele_ref.py log` (journaux, graine 0) | 3 (points), 1 (détail) | F02 et M02 : zone mortelle seulement ; F01, F03 : aucune |
| agent oracle | `perf/oracle_run.py`, F02 seulement | 1 (g7) | F02 zone mortelle (peinte en mur) |
| agent réel `swarm` | [`docs/agent_essaim/baseline_stable_swarm_e9db78b_2026-12-04/`](agent_essaim/baseline_stable_swarm_e9db78b_2026-12-04/) (copie de `debug_export/run_e9db78b_2026-12-04/`) | 1 par configuration | F01 et F03 sans zones (g11, g7), F02 et M02 toutes zones (g7) |

Les configurations de l'agent réel sont choisies pour être celles du modèle (`tableau_points.CONFIG`). Le
challenge joue aussi F01 « sans radio » et F03 « sans GPS » : le modèle ne sait pas les jouer (voir § 5).

## 2. Score officiel par carte (10 drones)

Postes : sauvés /50, exploration /20, santé rendue /20, vitesse /10.

| Carte | Modèle oracle (maximum) | Modèle réel V8 | Agent réel | V8 - agent |
|---|---|---|---|---|
| F01 sans zones | 50 / 20 / 20 / 6,5 = **96,5** | 50 / 20 / 20 / 5,8 = **95,8** | 50 / 19,7 / 18,7 / 4,1 = **92,5** | +3,3 |
| F02 zone mortelle | 47,5 / 20 / 18 / 0 = **85,5** | 47,5 / 20 / 18 / 0 = **85,5** | 47,5 / 20 / 17,8 / 0 = **85,2** | +0,3 |
| F03 sans zones | 50 / 20 / 20 / 6,9 = **96,9** | 50 / 20 / 20 / 6,1 = **96,1** | 50 / 19,8 / 19,4 / 5,2 = **94,5** | +1,6 |
| M02 toutes zones | 50 / 20 / 18 / 8,3 = **96,3** | 50 / 20 / 18 / 8,1 = **96,1** | 50 / 19,9 / 18,0 / 7,2 = **95,1** | +1,0 |
| **Moyenne** | **93,8** | **93,4** | **91,8** | **+1,6** |

- Maximum = tout sauvé (F02 : 19/20, un blessé inatteignable), exploration 100 %, un drone perdu par zone mortelle,
  dernier sauvetage au temps du modèle oracle (calcul : `docs/serie_e9db78b_2026-12-04.md`, § 5).
- F02 : vitesse 0 pour tous (blessé n° 6 inatteignable). Seuls la santé et l'exploration y départagent.

## 3. Dernier blessé ramené (pas, 10 drones)

| Carte | Modèle oracle | Modèle réel V8 (3 graines) | Agent oracle | Agent réel | Agent réel / modèle réel |
|---|---|---|---|---|---|
| F01 | 2538 | 3038 | - | 4246 | 1,40 |
| F02 | 2971 | 4183 | 4330 | 5392 | 1,29 |
| F03 | 2267 | 2833 | - | 3449 | 1,22 |
| M02 | 842 | 972 | - | 1385 | 1,42 |

Sur F02, les quatre cases sont remplies :

| | oracle | réel | réel - oracle (recherche) |
|---|---|---|---|
| modèle | 2971 | 4183 | 1212 |
| agent | 4330 | 5392 | 1062 |
| agent - modèle | 1359 | 1209 | |

Lecture prudente : les deux lignes « réel - oracle » se ressemblent, mais elles ne mesurent pas la même chose (le
modèle réel explore et ramène en même temps ; l'agent oracle garde la répartition de l'agent, voir § 5). Le détail
blessé par blessé (§ 4) montre que, partie réelle contre partie réelle, l'agent sur F02 perd surtout à la découverte
du dernier blessé.

## 4. Où l'agent réel perd sur le modèle réel (une partie par carte)

`perf/compare_runs.py <journal modèle V8 graine 0> <journal agent réel>`. A = modèle réel, B = agent réel ; une seule
partie de chaque côté : des ordres de grandeur.

| Mesure | F01 (A / B) | F02 | F03 | M02 |
|---|---|---|---|---|
| dernier blessé **connu** (pas) | 1310 / 1690 (+380) | 2630 / 3930 (+1300) | 2080 / 2610 (+530) | 460 / 810 (+350) |
| dernier blessé **ramené** | 2810 / 4246 (+1436) | 4170 / 5392 (+1222) | 2820 / 3449 (+629) | 990 / 1385 (+395) |
| sauvetage moyen | 1224 / 1457 | 2255 / 2664 | 1509 / 1739 | 658 / 865 |
| 5e blessé connu | 310 / 320 | 460 / 400 | 220 / 250 | 410 / 640 |
| drones sans tâche, toute la partie | 31 % / 67 % | 24 % / 31 % | 18 % / 25 % | 54 % / 58 % |
| sans tâche en début de partie | 0-500 : 13 / 25 % | 500-1000 : 8 / 38 % | 0-500 : 10 / 35 % | 0-500 : 39 / 43 % |
| distance par sauvetage (px) | 4509 / 5424 (+20 %) | 4722 / 6656 (+41 %) | 3305 / 4601 (+39 %) | 2822 / 4503 (+60 %) |
| changements de mission | | 342 / 776 | 349 / 490 | 211 / 331 |
| allers-retours A -> B -> A (< 60 pas) | | 25 / 122 | | |
| arrêté en mission de déplacement (drone-pas) | 490 / 800 | 220 / 330 | 250 / 330 | 120 / 360 |
| attente d'un blessé connu avant d'être pris (moyenne) | 204 / 221 | 419 / 271 | 200 / 233 | 53 / 53 |
| chocs (agent seulement) | 26 | 5 | 11 | 1 |

Ce qui revient sur toutes les cartes :
1. **Le dernier blessé est trouvé plus tard** (sauf F01, où l'écart est surtout après sa découverte). Les premiers
   blessés sont trouvés aussi vite que dans le modèle : c'est la fin de l'exploration qui traîne.
2. **Plus de drones sans tâche**, surtout en début de partie (F02 : 38 % entre 500 et 1000 contre 8 %), alors que
   le modèle réel les fait tous explorer.
3. **Plus de chemin et plus d'hésitations** pour le même travail : distance par sauvetage, changements de mission,
   allers-retours, arrêts en route.
4. L'attente d'un blessé connu avant qu'un drone le prenne est la même (ou meilleure chez l'agent) : la répartition
   des blessés connus n'est pas le problème.

Non expliqué à ce stade (à creuser avant de changer quoi que ce soit) : pourquoi l'agent a tant de drones sans tâche
en début de partie, et ce qui se passe sur F01 entre la découverte du dernier blessé (1690) et son sauvetage (4246).

## 5. Limites de chaque niveau (ce que chacun ne voit pas)

**Modèle oracle**
- Suppose tout connu au pas 0 : pas d'exploration, pas de blessé à confirmer.
- Trajets parfaits à la vitesse **moyenne mesurée** sur l'agent (3,3 / 3,4 / 2,4 px par pas : explorer, aller
  chercher, porter ; freinages et attentes compris) : il est donc réaliste pour cet agent, pas pour un agent plus
  rapide. À la vitesse « bonne » (3,8 / 3,8 / 3,0), il serait environ 12 % plus bas.
- Aucune gêne entre drones (ni file au centre de secours, ni croisement) ; prise et dépose en 10 pas fixes.
- Répartition des blessés par une heuristique (plus longs d'abord, puis déplacements et échanges) : très proche de
  l'optimum, pas prouvée optimale.

**Modèle réel**
- Grille de 8 px, lidar 300 px avec ligne de vue, sémantique **130 px** (portée sûre ; le vrai capteur va à 200 px).
- Radio : à 250 px, deux drones mettent **tout** en commun au même pas (ni débit, ni retard, ni perte, ni carte fausse).
- Pas d'erreur de pose, pas de mur effacé ni de fausse frontière, pas de choc, pas de point de vie perdu :
  la **santé** n'y compte que les drones morts (optimiste).
- Zones : seule la zone mortelle existe (le premier mort la révèle à tous, sans vérification) ; **pas de zone sans
  radio ni sans GPS** : F01 « sans radio » et F03 « sans GPS » du challenge ne se jouent pas dans le modèle.
- Blessés immobiles ; décisions tous les 5 pas, prises en commun par chaque groupe radio (consensus parfait).
- Le modèle a eu un défaut de frontières jusqu'au 2026-12-07 (V0 à V7) : une pièce vue en biais pouvait être ignorée
  longtemps ; V8 le corrige (`perf/modele/ETAT.md`).
- **Décision : pas les mêmes règles que l'agent** (lu dans le code, 2026-12-09) :

  | | Modèle réel (V8) | Agent réel |
  |---|---|---|
  | Qui décide | chaque groupe radio, en commun, sur des événements | chaque drone, enchère sur les tâches (`tasks.py`) |
  | Exploration | affectation hongroise des frontières (biais `loin`, `dfs`) | enchère par coût de chemin, zones regroupées à 150 px, revue tous les 10 pas |
  | Transport | plan des blessés connus (plus longs d'abord, échanges, chemin critique) | enchère, bonus de 80 px pour un blessé |
  | Drones libres | postés sur les chemins explorateurs -> base | garés à leur place de départ |
  | Radio | tout en commun à 250 px, au même pas | échange par petits paquets (40 cases par pas) |

  Les postes existent dans toutes les versions du modèle ; l'agent n'en a aucun.

**Agent oracle**
- Carte injectée (92 % des cases « mur » d'une vraie partie retrouvées), blessés libres injectés tous les 2 pas,
  radio infinie, zone mortelle peinte en mur (donc aucun mort) : ce n'est pas le modèle oracle joué dans le
  simulateur. Surtout, **l'agent garde sa propre répartition des tâches** (enchères au fil de l'eau), pas le plan
  optimisé du modèle oracle : il ne donne pas « l'exécution seule ». Une priorité aux blessés lointains a été
  essayée dans l'agent : moins bonne en vraie partie.
- Le score d'exploration n'a pas de sens dans ce mode ; une seule partie (F02 g7). Pas prévu d'en jouer d'autres
  pour l'instant.

**Agent réel**
- Une graine par configuration : un écart de quelques centaines de pas peut être du bruit (F01 g11 a varié de 2894
  à 3579 entre commits sur la même graine).
- Les cartes du dépôt peuvent différer de celles de l'évaluation ; temps réel non vérifié sur toutes les cartes.

## 6. Ce que ça suggère (rien n'est décidé)

Par ordre de points en jeu ; détail et statut : `docs/ESSAIM_ETAT.md`, § 5.
1. **Santé sur F01** (environ 0,75 point) : chocs dans le couloir de droite de la zone sans radio.
2. **Fin d'exploration** : le dernier blessé trouvé 350 à 1300 pas après le modèle. Comparer, sur une même carte, où
   sont les drones de l'agent pendant que le modèle trouve le dernier blessé (journaux de § 4).
3. **Drones sans tâche en début de partie** : comprendre pourquoi (pas assez de zones proposées ? zones trop
   grosses pour être partagées ?) avant d'y toucher.
4. **F01 après la découverte du dernier blessé** : 2556 pas entre « connu » et « ramené » chez l'agent, 1500 dans le
   modèle.
5. **Exploration d'abord** (2026-12-09) : `opp_cost` dans l'agent et V9 dans le modèle trouvent plus tôt, mais le
   retour devient le goulot ; en radio 250, le trouveur est souvent seul à savoir (`docs/paquet_A.md`, § 2 ;
   `perf/modele/ETAT.md`, « Exploration d'abord »).

## 7. Refaire ce document

```
python perf/tableau_points.py --versions V6 V8                 # § 2 : points, modèle réel contre agent réel
python perf/modele_ref.py log MapFinal_2025_26_02+zones --versions V8 --seed 0   # journal du modèle (une carte)
python perf/compare_runs.py debug_export/modele/logs/log_ref_V8_<carte>_r250_seed0.json <journal de l'agent réel>   # § 4
```
Quand l'agent réel ou le modèle réel stable change, refaire les § 2 à 4 et mettre la date en tête.
