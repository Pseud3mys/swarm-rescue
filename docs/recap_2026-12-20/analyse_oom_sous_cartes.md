# Diagnostic OOM (`MapGrande01`) & Analyse architecturale de la compaction (`zlib`) des sous-cartes

*Fiche issue du sous-agent d'analyse mémoire & architecture du 2026-12-20. Analyse seule (aucun code appliqué). Retour au [récapitulatif général](README.md).*

> Mesures réelles obtenues sur `MapGrande01` (sans zones, 10 drones, graine 7) avec `tracemalloc`, `malloc_trim(0)`, parcours complet des structures mémoire et banc séparé PySide6/pyqtgraph (`--debug-video`).

---

## 1. Diagnostic complet du bug OOM

### 1.1 Cause racine sur `main` (`d7483a5`)

Chaque sous-carte finie (`300 × 300` cases 3 px) immobilisait **~4,55 Mo** dans la RAM totale du processus (10 drones) :
1. **Grille propre non compactée** (`Grid`) : `L` (360 ko) + `hits` (360 ko) + `cov_cls` (22,5 ko) + `cov_t` (90 ko) = **832,5 ko**.
2. **Champ lissé conservé à vie** (`Field._c[0]` + `_c[1]`, `300×300×3×float32×2`) : **2,16 Mo**, jamais libéré quand la sous-carte finit.
3. **Duplication ×9 des crops décompressés chez les receveurs** (`Slam._rend[("r", o, sid)]["crop"]` + `"ccrop"` + `Slam._cov_src`) : boîte utile moyenne mesurée = **44 473 cases** (49,4 %), soit `184,6 ko × 9 receveurs` = **1,62 Mo** (effet quadratique $O(N^2)$).

Au rythme mesuré à 10 drones vivants (**~0,50 sous-carte/pas** : 159 à `t=300`, 303 à `t=600`), l'essaim atteint **~3 000 sous-cartes au pas 6 000** (~300/drone) et **~5 000 au pas 10 000** :
- `3 000 × 4,55 Mo` ≈ **13,6 Go** rien que pour les sous-cartes → **~15,0 Go RSS** → **OOM kill vers `t=6 000`**.
- **Pourquoi `G01 3 zones` (5 morts) a fini à 9 729 pas** : les 5 morts divisent par ~2 la création de sous-cartes et `RoutePlanner`, et par **~3–4×** la duplication $N(N-1)$ dans `_rend`.

### 1.2 Second gros poste identifié (`RoutePlanner._mode["intra"]`) et vérifications hors-SLAM

Un profilage `tracemalloc` sur un patch préliminaire (compaction + LRU 4 + 0 crop `_rend`) a expliqué les +123 Mo restants entre `t=300` et `t=600` :
- **91 % (+88 Mo sur +96,5 Mo)** viennent de **`RoutePlanner._mode[m]["intra"]`** (`route.py:380`), **borné par la taille de la carte** :
  - Chaque bloc HPA* `16×16` coûte **41,2 ko** (`dist` `float64` + `pred` `int32` + **`data = G.data` `14,9 ko` stocké sur chaque bloc alors qu'il ne sert que pour le seul bloc courant `self._sb`**).
  - Plafond sur `MapGrande01` (`10 drones × 2 modes × 888 blocs`) = **~760 Mo**.
  - **Allègement trivial (0 changement fonctionnel)** : retirer `data` de `m["intra"][k]` + `dist` en `float32` + `pred` en `int16` → **760 Mo → ~250 Mo (-510 Mo)**.
- **Aucune fuite cachée détectée ailleurs** :
  - **`--debug-video` (PySide6 / pyqtgraph / `grab`)** : `149,5 Mo` strictement constant sur 300 captures en `1600×1000` (**0 fuite Qt** ; surcoût fixe ~200 Mo).
  - **`map_events.py`** : allocation paresseuse unique de +17,4 Mo après `t=100`, puis flat.
  - **Rétention glibc** (`RSS - malloc_trim`) : ~50–100 Mo stables.

---

## 2. Faut-il encore compresser / décompresser (`zlib`) avec une radio à débit infini ?

**Réponse : NON.** Dans le simulateur (`docs/radio.md`, `net.py`), la radio n'a ni limite de taille, ni sérialisation, ni copie : un `Item` gelé créé par le propriétaire est transmis **par référence** aux 9 autres drones. Un tableau NumPy passé en **lecture seule** (`arr.setflags(write=False)`) dans `Item.data` est conforme aux règles et n'occupe qu'**une seule copie en RAM** pour les 10 drones ($O(S)$ au lieu de $O(N \cdot S)$).

### Mesures réelles sur 66 sous-cartes finies de `MapGrande01`

| Couche | Plein (`main`) | Crop serré sans `zlib` (partagé `read-only`) | `zlib` (niv. 1) | Remarque fidélité / coût |
|---|---:|---:|---:|---|
| `L` (3 px) | 360,0 ko (`f32`) | **43,4 ko (`int8` × 0,1)** | 25,9 ko (`f32`) / 13,5 ko (`i8`×0,4) | Avec `lo_hit=0,9`, `lo_free=-0,4`, `[-6,+8]`, `w=1`, `L` est un **multiple exact de `0,1` dans `[-60,+80]`** → **`int8` × 0,1 est 100 % sans perte** et **4× plus précis** que `comm_q=0,4` ! |
| `hits` (3 px) | 360,0 ko (`f32`) | **4,3 ko (COO `i32+u16`)** | 2,4 ko (`f32`) | **Creux à 99,2 %** (~730 cases non nulles sur 90 000). Dépaquetage ~5 µs. |
| `cov_cls` (6 px) | 22,5 ko (`u8`) | **10,9 ko (`uint8`)** | 1,0 ko (`u8`) | Partagé tel quel (proprio + radio), 0 conversion. |
| `cov_t` (6 px) | 90,0 ko (`i32`) | **21,8 ko (`uint16`)** | 1,7 ko (`i32`) | Jusqu'à 65 535 pas (10,9 ko en delta `uint8` sur `s.t0`). |
| **Total / sous-carte (essaim entier)** | **4 654 ko** (avec `Field` + ×9 `_rend`) | **80,4 ko** (1× partagé) | **45,5 ko** (propre + radio) | Écart à 3 000 sous-cartes : **+105 Mo seulement** sans `zlib`. |

**Coûts CPU mesurés** : `zlib.decompress -> f32` coûte **0,180 ms** vs `q_i8.astype(f32) * 0.1` en **0,012 ms** (**15× plus rapide**). Garder `zlib` local + `zlib` radio provoquait en plus une double compression/décompression inutile dès `comm_out` et `render_map`.

---

## 3. Projections RAM (`MapGrande01` sans zones, 10 drones, avec `--debug-video`) & comparaison des options

| Option | RAM `t=6 000` | RAM `t=10 000` | CPU / dérive `8,2 → 36,2 ms/pas` | Complexité |
|---|---:|---:|---|---|
| **`main` (`d7483a5`)** | **~15,0 Go (OOM)** | **~24,3 Go (OOM)** | Dérive linéaire $O(S)$ | — |
| **Option 1** : `zlib` local + `zlib` radio + LRU 4 + 0 crop `_rend` | ~2,05 Go | ~2,25 Go | Légère régression (`zlib` ×2 + miss LRU) | Moyenne (2 formats) |
| **Option 2** : **Zéro `zlib`** (crops serrés `read-only` partagés `L_i8×0,1 + C_u8 + H_coo + T_u16` + LRU 8–12 + 0 crop `_rend`) | ~2,15 Go | ~2,42 Go | **Gain net** (0 `zlib`, 15× plus rapide) | **La plus simple** (~60 lignes en moins) |
| **Option 2 + `RoutePlanner` allégé (`-510 Mo`)** | **~1,65 Go** | **~1,90 Go** | **Gain net** | Simple |
| **Option 2 + `RoutePlanner` + Option 3 (réduction nb sous-cartes)** | **~1,45 Go** | **~1,55 Go** | **Casse la dérive CPU** (`8,2 → 36,2 ms`) et évite la saturation `_sum=+240` sur portes | Moyenne (à valider sur `NoGps`/`MapDoors01`) |

---

## 4. Plan d'implémentation recommandé (en attente de validation)

1. **Étape A — Fix OOM + simplification sans `zlib` (prioritaire, 0 risque)** :
   - **Option 2** : un seul format compact immuable sans `zlib` (`L` en `int8` × 0,1, `cov_cls` en `uint8`, `hits` en COO `i32+u16`, `cov_t` en `uint16`, tous `writeable=False`), partagé directement par référence entre `Grid` et `slam_comm.py` (retrait complet de `zlib` et de `comm_q=0,4`).
   - `Field.clear()` à la fermeture + **cache LRU de taille 8–12** dans `Slam._get_field` (évite le thrashing de 4 ms lors des allers-retours en couloir).
   - **Suppression des crops décompressés** dans `Slam._rend` et `Slam._cov_src`.
   - **Allègement `RoutePlanner._mode["intra"]`** (`route.py:380` : retrait de `data`, `dist` `f32`, `pred` `i16`) → **−510 Mo**.
2. **Étape B — Réduction à la source du nombre de sous-cartes (Option 3, pour CPU + grandes cartes + portes)** :
   - Ne pas publier ni empiler une sous-carte finie redondante (≥ 95 % déjà identique à la carte globale sans nouveauté de couverture/ouverture), et éventuellement augmenter le pas d'ouverture (`submap_half / 6 = 75 px` → `~110 px`) + figer (*baker*) les très vieilles sous-cartes convergées.

---

## 5. Résultats mesurés (Étapes A et B, branche `plan-global-fusion-modele`)

Simulations lancées avec `SWARM_RESCUE_USE_SHADERS=false` sous `xvfb-run -a`, `--brain enchere --walltime 100000 --bb non` et mesure RSS/HWM via `/proc/self/status`.

### 5.1 `MapMedium02` (`NO_COM_ZONE NO_GPS_ZONE KILL_ZONE`, 10 drones, graines 3, 7, 11)

| Graine | Version | Score | Sauvés | Explo | Santé rendue | Vitesse | Dernier sauv. | Pas fin | `ms/pas/drone` (500 / 1000 / 1500 / 2000 / fin) | `own` / `pub` / `skip`+`loop_only` | `rem_avg` (`max`) | Pic RSS (`HWM`) |
|---:|---|---:|---:|---:|---:|---:|---:|---:|---|---|---:|---:|
| **3** | Avant (`acea0e5`) | 94,57 | 6/6 | 100,0 % | 89,2 % | 67,2 % | 1641 | 2292 | 20,0 / 20,8 / 26,1 / 31,4 / 28,6 | 421 / 421 / 0 | 344,0 (383) | **1861,9 MiB** |
| **3** | Étape A (`45aaf92`* ) | 94,49 | 6/6 | 100,0 % | 89,8 % | 65,4 % | 1727 | 2165 | 18,3 / 21,2 / 25,7 / 46,2* / 50,6* | 323 / 323 / 0 | 265,1 (302) | **647,6 MiB** |
| **3** | **Étape B** | **94,65** | 6/6 | 100,0 % | 89,0 % | **68,5 %** | **1574** | 2190 | 34,8 / 36,5 / 30,9 / 30,7 / 29,9 | 415 / 345 / 60+5 | 281,9 (314) | **619,9 MiB** |
| **7** | Avant (`acea0e5`) | 95,18 | 6/6 | 100,0 % | 89,5 % | 72,8 % | 1359 | 1929 | 19,9 / 22,9 / 26,2 / — / 29,6 | 436 / 436 / 0 | 355,4 (396) | **1876,0 MiB** |
| **7** | Étape A (`45aaf92`* ) | 94,88 | 6/6 | 100,0 % | 89,5 % | 69,8 % | 1511 | 2162 | 18,7 / 23,5 / 27,1 / 47,4* / 46,2* | 392 / 392 / 0 | 319,0 (360) | **655,5 MiB** |
| **7** | **Étape B** | **95,37** | 6/6 | 100,0 % | 89,2 % | **75,2 %** | **1240** | 1815 | 31,4 / 35,3 / 32,6 / — / 30,5 | 367 / 308 / 47+7 | 250,6 (282) | **612,5 MiB** |
| **11** | Avant (`acea0e5`) | 94,71 | 6/6 | 100,0 % | 88,2 % | 70,6 % | 1468 | 2258 | 20,0 / 25,4 / 28,3 / 31,3 / 31,5 | 389 / 389 / 0 | 316,7 (358) | **1755,6 MiB** |
| **11** | Étape A (`45aaf92`* ) | 94,53 | 6/6 | 100,0 % | 89,0 % | 67,3 % | 1633 | 2232 | 18,5 / 22,6 / 25,2 / 45,5* / 44,9* | 349 / 349 / 0 | 286,1 (323) | **649,1 MiB** |
| **11** | **Étape B** | **95,24** | 6/6 | 100,0 % | 89,8 % | **72,9 %** | **1353** | 1897 | 28,8 / 34,9 / 32,4 / — / 27,3 | 343 / 287 / 44+8 | 235,9 (267) | **610,3 MiB** |

\* *Notes de mesure* :
- **Divergence effet papillon (`comm_q=0,4 → 0,1`)** : la suppression de la quantification radio `0,4` au profit de `int8 × 0,1` exact (4× plus précis) décale légèrement les trajectoires ; les scores restent équivalents en Étape A et progressent sur les 3 graines en Étape B (+0,08 à +0,53 pt ; dernier sauvetage −67 à −119 pas vs baseline).
- **Correctif `route.py` (`float64` CSR)** : les runs M02 d'Étape A ci-dessus ont été mesurés juste avant le retour de `G.data`/`half`/`m["graph"]` en `float64` intégré au commit `45aaf92` (SciPy `dijkstra` convertissait le `float32` en `float64` à chaque appel, 2× plus lent, d'où le pic à 45–50 ms à `t=2000`). En Étape B (3 runs en parallèle sur 4 vCPU, d'où ~30–36 ms de temps mur partagé ; en solo `s=11` tourne à 20,7–27,9 ms), le pic disparaît et `ms/pas/drone` reste plat voire décroissant.
- **Filtrage Étape B sur M02** : **15,6 % à 16,5 %** des sous-cartes finies filtrées sur toute la partie (`20–24 %` sur `t=1000..1500` après la phase d'exploration), `pub` réduit de **−18 % à −29 %** vs baseline, connectivité `reliés : 100 % (pire 100 %)` sur les 3 graines, et pic RSS réduit de **−65 % à −67 %** (`+6,4 MiB` seulement entre `t=1500` et `t=2000` sur `s=3`).
- **Réglage clé de `real_open`** : un premier essai sans seuil strict gardait 95 % des sous-cartes après `t=500` à cause de pixels fantômes isolés et de sous-cartes actives à 2–3 scans (`Lg ≈ -0,68`, 1 010 buckets `_open_seen`). Exiger `L_g < -1,0` (≥ 3 scans libres, compatible avec une porte de 30 px qui laisse une composante `(4, 4, 1)`), une composante connexe 8-voisinage d'aire ≥ 4 et un plafond `_open_seen` de 2 sous-cartes par bucket de 12 px sur 600 pas a supprimé ces faux déclenchements sans perdre la détection de porte.

### 5.2 `MapGrande01` sans zones (10 drones, graine 7, solo, 2 100 pas)

| Pas | Explo | RSS (`HWM`) | `own` (`fin`) | `pub` | `skip` + `loop_only` (`%` de `fin`) | `rem_avg` (`max`) | `rend_sum` | `ms/pas/drone` (radio) |
|---:|---:|---:|---:|---:|---:|---:|---:|---|
| 300 | 22,4 % | **1002,9 MiB** | 156 (132) | 116 | 13 + 6 (**14,4 %**) | 59,4 (71) | 731 | **19,0** (1,11) |
| 600 | 35,0 % | **1114,1 MiB** | 311 (291) | 233 | 53 + 12 (**22,3 %**) | 115,2 (156) | 1398 | **18,0** (0,81) |
| 900 | 42,4 % | **1184,0 MiB** | 459 (438) | 354 | 77 + 16 (**21,2 %**) | 173,1 (215) | 2097 | **20,3** (1,31) |
| 1200 | 53,1 % | **1250,0 MiB** | 609 (588) | 456 | 111 + 26 (**23,3 %**) | 191,1 (233) | 2383 | **20,7** (1,01) |
| 1500 | 56,2 % | **1264,7 MiB** | 740 (720) | 543 | 149 + 33 (**25,3 %**) | 231,5 (285) | 2873 | **20,5** (1,20) |
| 1800 | 60,8 % | **1280,6 MiB** | 863 (841) | 642 | 169 + 36 (**24,4 %**) | 297,5 (409) | 3633 | **20,3** (1,09) |
| 2100 | 65,2 % | **1412,3 MiB**\* | 1012 (990) | 757 | 204 + 38 (**24,4 %**) | 560,5 (604) | 6375 | **30,6**\* (3,36) |

\* *Entre `t=1800` et `t=2100`, les 10 drones se retrouvent à portée radio (`carte connue moy` 62 % → 85 %, `reçus` 45 540 → 66 960, `reliés` 100 %), provoquant une rafale ponctuelle de synchronisation et d'expansion `RoutePlanner` (RSS retombe à **1307,5 MiB** en fin de simulation, score 37,62, 14/31 sauvés, 0 mort, 653 s).*

**Comparaison avec `main` (`d7483a5`)** :
- **RAM** : `main` était à **1379 Mo dès `t=300`** avec une pente de **`+2,25 Mo/pas`** (OOM vers `t=6 000` à ~15 Go). Avec les Étapes A+B, la RAM n'est qu'à **1002,9 MiB à `t=300`**, **1280,6 MiB à `t=1800`** (pente **`+0,051 MiB/pas`** sur `t=1200..1800`, **44× plus faible**) et **1307,5 MiB** (`HWM 1412,3 MiB`) à `t=2100` après synchronisation complète de l'essaim (vs ~5,4 Go projetés sur `main` à `t=2100`).
- **Sous-cartes** : malgré seulement 65 % d'exploration (drones encore en découverte active), **24,4 %** des sous-cartes finies (`242/990`) sont déjà filtrées (publiées : 757 au lieu de ~1012).
- **CPU** : `ms/pas/drone` reste **strictement plat** sur `t=300..1800` (**18,0 → 20,7 → 20,3 ms/pas/drone**, dérive nulle hors rafale radio ponctuelle de `t=2100`), contrairement à la dérive `8,2 → 36,2 ms/pas` mesurée sur `main`.
- La hausse de `submap_half / 6` n'a pas été nécessaire à ce stade ; elle pourra être réévaluée seulement si un gain supplémentaire est recherché sur de très longues parties (> 6 000 pas).

