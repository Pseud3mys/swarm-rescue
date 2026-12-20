# Récapitulatif général — Fusion `agent_slam` × modèle réel & montée vers l'état de l'art (2026-12-20)

> **Branche de travail** : `plan-global-fusion-modele` (issue de `main` @ `d7483a5`, analyse & planification seule — aucun code modifié sur cette branche à ce stade).

---

## 1. État du projet au 2026-12-20

Deux agents et un modèle rapide hors simulateur coexistent :
- **Ancien agent stable [`swarm/`](../../src/swarm_rescue/solutions/swarm/)** : toujours branché dans `my_drone_eval.py` comme référence officielle long terme (`docs/agent_essaim/README.md` : M02 `95,08`, F01 sans radio `93,68`, F02 mortelle `85,22`, F03 sans GPS `94,68`).
- **Nouvel agent [`agent_slam/`](../../src/swarm_rescue/solutions/agent_slam/)** : socle propre unifié (étapes 1 à 7 de `docs/AUDIT_UNIFICATION_AGENT_SLAM.md` terminées sur `main`), avec SLAM 3 px par sous-cartes, couverture native 6 px (`cov_cls`, `cov_t`), carte sémantique par blocs + régions fusionnées et graphe depuis la base (`semantic_regions.py`), bus convergent `net.py`, fusion blessés v2 (`wfusion.py`), zones diffusées (`diffuse.py`), `Hand` propriétaire unique, portage `auto`, portage à deux actif par défaut (`pair.py`), parking aimants (`parking.py`), et cerveau de base `EnchereBrain` sur `AuctionBase`.
- **Modèle réel [`perf/modele/`](../../perf/modele/)** : inchangé depuis le 10–12/12 (`V8` stable ; `V9mf2` meilleure piste avec relais topologique, validée aussi en mode restreint `modele_restreint.py` : dernier/oracle `1,232` vs `1,312`).

---

## 2. But global & cadrage retenu (réponses utilisateur du 2026-12-20)

- **But** : fusionner le socle d'exécution propre d'`agent_slam` avec un cerveau stratégique issu du modèle réel et hissé au niveau de l'état de l'art de la recherche, capable de passer à l'échelle sur **de grandes cartes inconnues avec portes dynamiques, blessés mobiles et zones spéciales**.
- **Arbitrages fixés** :
  1. **Priorité immédiate** : corriger proprement l'OOM (après validation de l'architecture sous-cartes sans `zlib`), puis passer directement à la **fusion cerveau / modèle**.
  2. **Juge de paix** : score officiel du concours, mais évalué sur **grosses cartes avec portes dynamiques et zones** (les cartes finales actuelles étant déjà presque résolues).
  3. **Portage à deux & signes physiques** : le portage à deux reste secondaire / opportuniste au niveau `Body` (pas besoin de l'intégrer au cerveau pour l'instant). Les **signes par blessé posé** seront évalués proprement au sein d'un cerveau enchère.
  4. **Zones spéciales** : au plus **un type de zone spéciale à la fois** sur les finales (pas de superposition `NoCom + KillZone`), et stratégie d'exploration isolée ponctuelle (`NoCom`) à trancher à partir de la fiche dédiée.
  5. **Portes & `walltime`** : pas de la dernière porte et `walltime` (~0,2 s × pas max) fournis à l'agent ; la machine d'évaluation est plus rapide que la nôtre, donc le budget CPU n'est pas bloquant à court terme (même si réduire la dérive $O(S)$ reste bénéfique sur très longues parties).
  - *Note soumission relevée au passage* : `tests/test_participant_api.py` signale que `SlamDrone.define_message_for_all()` lit `self.is_dead` (hors `PARTICIPANT_API`) — à nettoyer lors de la bascule officielle dans `my_drone_eval.py`.

---

## 3. Plan très général

1. **Corriger l'OOM et simplifier le stockage/partage des sous-cartes** (Option 2 zéro `zlib` + `Field` LRU 8–12 + allègement `RoutePlanner._mode["intra"]`, puis si besoin Option 3 anti-redondance des sous-cartes).
2. **Cherry-picks ciblés depuis les branches distantes non fusionnées** :
   - P0 : fix `perf/slam/bb.py` (`e1489d8`), fix `world.py` (`34734f5`), `GHOST_MOB_MARGIN = 6.0` (`wty3ak`).
   - P1 : **Suivi des drones V2** (`126f217` sur `8mdqmp`/`bc19dz` : doublons 22,6 % → 0,9 %, erreur p90 18,4 → 8,0 px).
   - P2 : correctifs ciblés `bc19dz` utiles sur zone seule (`d1f0d0f` témoin du bon côté, `orange_cap`, `MUTE_ORANGE`, `249e1a8`), sans activer la chaîne complète `SLAM_CIBLES=2` / `BEAT_ALL`.
3. **Monter en gamme le cerveau stratégique (fusion modèle réel → état de l'art)** :
   - Architecture hybride 3 couches (inspirée **RACER / C²-Explorer 2026 + FUEL + ACBBA/SSI**) :
     - Allocation par **régions/grappes contiguës** sur `semantic_regions.py` + coût de tournée courte + finition locale (tuer le « syndrome des derniers 5 % »).
     - Gestion des **portes dynamiques** comme arêtes temporisées avec TTL de ré-inspection basé sur `cov_t` / `wall_seen` jusqu'au pas de la dernière porte.
     - Exploration isolée ponctuelle en `NoCom` : étendre `_leave_nocom` sur non-progrès/budget adaptatif + bail long/quota souple avant coupure + dispersion par ID / pénalité passive M5.
     - Transport direct par défaut (porteurs = mules de données gratuites) + évaluation propre des relais / signes posés sur grandes cartes (`MapGrande01`, `MapGrande02`, grandes cartes à portes).
4. **Validation multi-graines & bascule officielle** : valider sur grosses cartes (avec portes, mobiles, zones) et cartes finales, nettoyer `is_dead` dans `SlamDrone`, basculer `my_drone_eval.py`.

---

## 4. Points bloquants restants (synthèse)

1. **OOM sur `MapGrande01` sans zones (~15 Go à `t=6 000`)** — **diagnostiqué à 100 %**, prêt à corriger proprement (~1,65 Go visés sans `zlib`).
2. **Dérive CPU sur parties très longues** (`8,2 → 36,2 ms/pas/drone` sur `G01` à 9 729 pas) — causée par l'empilement de 3 000–5 000 sous-cartes redondantes (traitable par Option 3).
3. **Relecture des boîtes noires cassée sur `main`** (`perf/slam/bb.py` à 8 champs) — fix déjà prêt sur `mkf67m` (`e1489d8`).
4. **Portes dynamiques & blessés mobiles perdus** — détection d'ouverture et `cov_t` existent, mais la ré-exploration périodique jusqu'à la dernière porte n'est pas encore branchée dans le cerveau.
5. **Arbitrage stratégique grande carte** — `EnchereBrain` est encore un glouton local sur frontières isolées (pas encore d'allocation par régions contiguës, ni de gestion `NoCom` bornée, ni d'évaluation sur grandes cartes à portes).

---

## 5. Fiches détaillées des 4 sous-agents

| # | Fiche | Sujet | Conclusion clé |
|---|---|---|---|
| 1 | [`audit_branches_zones_suivi.md`](audit_branches_zones_suivi.md) | Audit `swarm/` vs `agent_slam` (`main`) vs les 10 branches distantes non fusionnées | Chaîne `fhmam7 ⊂ 8mdqmp ⊂ bc19dz`. Cherry-picker `bb.py`, `world.py`, `GHOST_MOB_MARGIN` et surtout **Suivi drones V2 (`126f217`)** ; ne pas activer `SLAM_CIBLES=2`/`BEAT_ALL` par défaut (incompatible avec `pair.py` et inutile sans superposition `NoCom+KillZone`). |
| 2 | [`etat_art_exploration_essaim.md`](etat_art_exploration_essaim.md) | Optimal carte connue (mCPP/VRP), courants de pensée & état de l'art 2024–2026 | L'état de l'art pratique gagnant est un **hybride hiérarchique 3 couches** : graphe topologique/régions (**RACER / C²-Explorer 2026**) + enchères min-max avec contiguïté & ATSP/2-opt fin de carte (**FUEL / SSI / ACBBA**) + portes comme arêtes temporisées + porteurs comme mules de données (pas de MARL end-to-end). |
| 3 | [`exploration_isolee_nocom.md`](exploration_isolee_nocom.md) | Stratégies d'essaim avec bascule ponctuelle en exploration isolée (`NoCom`) | Combiner **sortie sur non-progrès/budget (`_leave_nocom`)** + **bail long & quota souple avant coupure** + **biais ID & pénalité M5 passive** ; éviter guetteur permanent, ILP périodique et M1/M2. |
| 4 | [`analyse_oom_sous_cartes.md`](analyse_oom_sous_cartes.md) | Diagnostic OOM (`MapGrande01`) & utilité de `zlib` avec radio à débit infini | OOM = `Field` jamais vidé (2,16 Mo) + crops décompressés ×9 dans `_rend` + `Grid` plein = **4,55 Mo/sous-carte** (~15 Go à `t=6000`), + `RoutePlanner._mode["intra"]` (760 Mo plafonnés). **`zlib` inutile** : passer en **crops serrés `read-only` partagés par référence** (`L` `int8`×0,1 exact, `hits` COO 4,3 ko, `cov_cls` `u8`, `cov_t` `u16`) + LRU 8 + `route.py` allégé → **~1,65 Go à `t=6 000`**, 15× plus rapide et code simplifié. |
