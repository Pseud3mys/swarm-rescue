# Récapitulatif de session — Fusion `agent_slam` × modèle réel & montée vers l'état de l'art (2026-12-20)

> **Statut** : tout le socle préparatoire (correction OOM Étapes A + B, cherry-picks P0/P1, suivi drones V2 et correctifs zones `NoCom`/`KillZone`) est **fusionné et validé sur `main`**. La prochaine session attaque directement la **fusion cerveau / modèle réel**.

---

## 1. Objectif global & cadrage retenu

- **But** : fusionner le socle d'exécution propre d'[`agent_slam/`](../../src/swarm_rescue/solutions/agent_slam/) avec un cerveau stratégique issu du modèle réel ([`perf/modele/`](../../perf/modele/)) et hissé au niveau de l'état de l'art de la recherche, capable de passer à l'échelle sur **de grandes cartes inconnues avec portes dynamiques, blessés mobiles et zones spéciales**.
- **Arbitrages fixés** :
  1. **Juge de paix** : score officiel du concours sur **grosses cartes avec portes dynamiques et zones** (les cartes finales actuelles étant déjà presque résolues par [`swarm/`](../../src/swarm_rescue/solutions/swarm/)).
  2. **Zones spéciales** : au plus **un type de zone spéciale à la fois** sur les finales (pas de superposition `NoCom + KillZone`).
  3. **Portage à deux & signes physiques** : `pair.py` reste opportuniste au niveau `Body` ; les **signes par blessé posé** seront évalués proprement dans le futur cerveau enchère.
  4. **Portes & `walltime`** : pas de la dernière porte et `walltime` (~0,2 s × pas max) fournis à l'agent ; la machine d'évaluation est plus rapide que notre VM.

---

## 2. Ce qui a été livré et fusionné sur `main`

### 2.1 Correction OOM & refonte mémoire/CPU des sous-cartes (Étapes A + B)
- **Étape A** (`c6a6212`) : suppression de `zlib` et de la quantification radio `comm_q=0,4` au profit de crops serrés en lecture seule (`writeable=False`) partagés par référence (`L` en `int8 × 0,1` exact, `hits` en COO `i32+u16`, `cov_cls` `u8`, `cov_t` `u16`), `Field.clear()` + cache LRU 8 dans `slam.py`, zéro crop dupliqué dans `_rend`/`_cov_src`, allègement de `RoutePlanner._mode["intra"]` (avec graphes CSR conservés en `float64` pour SciPy).
- **Étape B** (`4d71b34`) : filtrage anti-redondance des sous-cartes finies (`skip` / `loop_only`, composante connexe ≥ 4 et $L_g < -1{,}0$ borné par `_open_seen` pour la détection propre des portes) et indexation incrémentale en $O(S)$ dans `render_map()` / `comm_out()`.
- **Résultats mesurés** (détails complets dans [`analyse_oom_sous_cartes.md`](analyse_oom_sous_cartes.md)) :
  - **`MapMedium02`** (3 zones, graines 3, 7, 11) : pic RSS divisé par 3 (**1 862 → 610–620 MiB**, **−65 % à −67 %**), 15,6–16,5 % de sous-cartes filtrées, score en hausse sur les 3 graines (+0,08 à +0,53 pt) et dernier sauvetage plus rapide (−67 à −119 pas).
  - **`MapGrande01` sans zones** (10 drones, graine 7, 2 100 pas) : RSS contenu à **1 280,6 MiB à `t=1 800`** et **1 307,5 MiB en fin de partie** (vs ~5,4 Go projetés sur l'ancien `main` et OOM ~15 Go vers `t=6 000`), pente RAM divisée par **44×** (`+0,051 MiB/pas` vs `+2,25 Mo/pas`), CPU **strictement plat** à **18,0–20,7 ms/pas/drone** sur `t=300..1 800` (vs dérive `8,2 → 36,2 ms/pas`).

### 2.2 Cherry-picks P0/P1, suivi drones V2 & correctifs zones (`cherry-picks-p0-p1-drones-v2`)
7 commits atomiques fusionnés sur `main` :
- **`perf/slam/bb.py`** : relecture corrigée des lignes `dr` à 8 champs (boîtes noires à nouveau exploitables).
- **`world.py`** : une position de drone relayée en retard ne remplace plus une plus récente.
- **`wfusion.py` / `body.py`** : marge `GHOST_MOB_MARGIN = 6 px` pour effacer un fantôme mobile en couloir étroit.
- **`tracks.py` + `perf/slam/banc_drones/` (`SLAM_DRONES=2`)** : **Suivi des drones V2** actif par défaut (regroupement rayons sémantiques, centre face lidar, affectation globale, filtre de Kalman).
- **`zones.py` & `diffuse.py`** : témoin d'une coupure attendant de son côté de la bulle, correction du rognage de lobe `NoCom`, garde partition radio `MUTE_MAX = 2`, portée projetée dans `_silences` et vitesse Kalman (`STILL_V` / `STILL_R_V2`) dans `_wrecks`.
- **Résultats mesurés sur `MapMedium02`** (3 zones, graines 3, 7, 11) :
  - Score moyen **94,98 → 95,32 (+0,34 pt)**, santé moyenne **89,4 % → 89,9 %**, dernier sauvetage **1 446 → 1 323 (−123 pas)**, 18/18 sauvés, 100 % explo.
  - Morts en `KillZone` : **1 / 1 / 1** (≤ 1).
  - Fausses validations rouges en `NoComZone` : **3 → 0** (−100 %).
  - Disques orange sur drones vivants (×10 pas) : **374 → 39** (−90 %, **0 hors `NoComZone`**) ; sur drones vivants mobiles : **252 → 39** (−85 %).

---

## 3. Suite du plan — Prochaine session (fusion cerveau / modèle)

### Reste à faire (par ordre de priorité)
1. **Monter en gamme le cerveau stratégique (`agent_slam`)** sur une architecture hybride 3 couches (voir [`etat_art_exploration_essaim.md`](etat_art_exploration_essaim.md)) :
   - **Allocation par régions/grappes contiguës** sur `semantic_regions.py` (inspirée **RACER / C²-Explorer 2026**) + coût de tournée courte / finition locale (**FUEL / SSI / ACBBA**) pour tuer le « syndrome des derniers 5 % ».
   - **Portes dynamiques** : modéliser les portes comme arêtes temporisées avec TTL de ré-inspection basé sur `cov_t` / `wall_seen` jusqu'au pas de la dernière porte.
   - **Exploration isolée ponctuelle en `NoCom`** (voir [`exploration_isolee_nocom.md`](exploration_isolee_nocom.md)) : étendre `_leave_nocom` sur non-progrès/budget adaptatif + bail long/quota souple avant coupure + dispersion par ID / pénalité passive M5.
   - **Transport & signes** : transport direct par défaut (porteurs = mules de données) + évaluation propre des relais / signes posés sur grandes cartes (`MapGrande01`, `MapGrande02`, grandes cartes à portes).
2. **Validation multi-graines & bascule officielle** :
   - Valider sur grosses cartes (portes, mobiles, zones) et cartes finales (F01/F02/F03).
   - Nettoyer la lecture de `self.is_dead` dans `SlamDrone.define_message_for_all()` (signalée hors `PARTICIPANT_API` par `tests/test_participant_api.py`).
   - Basculer `my_drone_eval.py` de `swarm/` vers `agent_slam/`.

---

## 4. Fiches détaillées de recherche et d'audit

| # | Fiche | Sujet | Conclusion clé |
|---|---|---|---|
| 1 | [`audit_branches_zones_suivi.md`](audit_branches_zones_suivi.md) | Audit `swarm/` vs `agent_slam` vs les 10 branches distantes | Chaîne `fhmam7 ⊂ 8mdqmp ⊂ bc19dz`. Les cherry-picks P0/P1 + `DRONES_V2` sont désormais **fusionnés sur `main`** ; `SLAM_CIBLES=2`/`BEAT_ALL` volontairement écartés (incompatibles avec `pair.py` et inutiles sans superposition `NoCom+KillZone`). |
| 2 | [`etat_art_exploration_essaim.md`](etat_art_exploration_essaim.md) | Optimal carte connue (mCPP/VRP) & état de l'art 2024–2026 | L'état de l'art gagnant est un **hybride hiérarchique 3 couches** : régions topologiques (**RACER / C²-Explorer 2026**) + enchères min-max contiguës & ATSP/2-opt fin de carte (**FUEL / SSI / ACBBA**) + portes temporisées + porteurs mules de données (pas de MARL end-to-end). |
| 3 | [`exploration_isolee_nocom.md`](exploration_isolee_nocom.md) | Stratégies d'essaim avec bascule ponctuelle en `NoCom` | Combiner **sortie sur non-progrès/budget (`_leave_nocom`)** + **bail long & quota souple avant coupure** + **biais ID & pénalité M5 passive** ; éviter guetteur permanent, ILP périodique et M1/M2. |
| 4 | [`analyse_oom_sous_cartes.md`](analyse_oom_sous_cartes.md) | Diagnostic OOM (`MapGrande01`), architecture sans `zlib` & mesures A+B | **Résolu et fusionné sur `main`**. Crops serrés `read-only` partagés sans `zlib` + LRU 8 + `route.py` allégé + anti-redondance $O(S)$ → pic RSS **−67 %** sur M02, pente RAM **44× plus faible** et CPU **plat** sur G01. |

