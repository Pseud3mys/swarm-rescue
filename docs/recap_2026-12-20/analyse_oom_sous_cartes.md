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
