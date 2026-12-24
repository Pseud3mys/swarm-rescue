> **Daté (2026-12-16) ; plan terminé (2026-12-18).** Les §§ 1 à 10 sont la spécification cible : des noms qui y figurent n'ont jamais
> été codés tels quels (`WoundedRegistry` : c'est `World` ; `HandEvent` : `Hand.events` est une liste de tuples) ou ont été supprimés
> (`brains/essai.py`, `essaim.py`). Le catalogue § 3.2 ne cite pas les canaux `route`, `park`, `reg`. Taille réelle le 18/12 : 13 100
> lignes, 44 fichiers, 133 tests. Point d'entrée : `docs/README.md`.

# Document de référence — Audit & Architecture unifiée d'`agent_slam` (cerveau `enchere`)

> **Date** : 2026-12-14  
> **Périmètre** : `src/swarm_rescue/solutions/agent_slam/` (~10 200 lignes, 40 fichiers) + historique Git des 20 derniers commits.  
> **Statut** : Spécification de référence consolidée (recoupement complet des 6 sous-thèmes). Décrit pour chaque aspect **ce qui est voulu**, **ce qui est bugué/incohérent aujourd'hui**, **la mécanique cible unifiée**, et un **plan d'exécution incrémental testé unitairement (§ 10)**.
> **Avancement (vérifié le 2026-12-16 sur `main` @ `a9b7a90`)** : les 7 étapes sont faites et dans `main` (l'étape 7 finie le même jour). Ce qui reste (nettoyage), point par point : **§ 11**.

---

## 1. Constat d'ensemble & points chauds Git

Sur les **20 derniers commits** (10–14 décembre 2026), le churn se concentre sur les fichiers « colle » où se sont empilés des correctifs locaux :

| Fichier | Commits (sur 20) | Churn (`+` / `-`) | Symptôme principal |
|---|---:|---:|---|
| `body.py` | **13** | +584 / -197 (**781**) | Hub « fourre-tout » : mute directement `Hand.*`, `EnchereBrain.*`, `nav._last_plan` ; porte fantômes, coupures d'approche, faces de dépose, parking et dispatch radio. |
| `base.py` | **9** | +224 / -69 (**293**) | Empilement trafic `B/E/F/S`, poussée au repos en dur, dispatch 4 contrôleurs. |
| `route.py` | **6** | +343 / -90 (**433**) | Patches couloirs fins (`TIGHT`, `d_esc`, double `approxPolyDP`). |
| `zones.py` | **5** | +321 / -99 (**420**) | **28 constantes**, 4 régimes d'épaves, prolifération de zones orange en NoComZone (`M02`). |
| `brains/enchere.py` | **6** | +285 / -32 (**317**) | Héritage d'`EssaimBrain`, `closed` embarqué dans chaque offre, `LOCK` non libéré sur coupure. |
| `tracks.py` / `world.py` | **7 / 7** | **310 / 103** | 6 états blessés + 5 mécanismes de suppression parallèles (`vides`, `_an`, `_free_pos`, `_saved`, `posed_at`). |
| `avoid.py` / `frontiers.py` | **5 / 7** | **246 / 201** | Règles ajoutées par cas particuliers ; migration `cov_cls` (`ab5843f`) encore inachevée. |

**Contraintes simulateur & principes directeurs retenus :**
1. **Débit radio infini** (`comm_budget = 10**9`) : la taille réseau n'est pas un goulot ; les enjeux de la comm sont la **convergence logique exacte** (après coupure longue) et la **borne stricte RAM / CPU par drone**.
2. **Conversion de repère `to_mine` à la réception** : `Net.store` relaie les `Item` bruts sans les toucher ; à l'ingestion locale, la donnée est convertie dans le repère du récepteur et devient sa vue locale (toute déduction réémise part sous son propre `origin` et son propre repère).
3. **Préservation des acquis** : conserver le comportement validé de l'évitement (`avoid.py`, `motion.py`) et de la saisie/dépose (`handling.py`), ainsi que toutes les briques préparées pour le futur cerveau global (`SemanticMap`, `curve.py`, `control.py`, `Sprint`, `MODES`, `cov_t`, `wall_seen`, `nocom_bounce`).

---

## 2. Architecture unifiée d'ensemble

L'agent s'organise en **5 étages à frontières strictes**, sans mutation privée inter-modules :

```mermaid
flowchart TB
    subgraph E1["1. Perception & SLAM Local"]
        POSE["Pose 100% monde (Slam.step)"]
        GRID["Carte 3 px (L) + Couverture 6 px (cov_cls, cov_t) + Openings"]
        TRK["Tracker local (pistes confirmées uniquement)"]
    end

    subgraph E2["2. Bus de Convergence (Net : Item avec t, ttl, purge, subscribe)"]
        PATS["4 patrons formels : P1 LWW-Owner · P2 G-Set-Spatial · P3 Causal-Cancel · P4 Rank-Join"]
    end

    subgraph E3["3. Modèle du Monde Unifié (Sources de vérité uniques)"]
        WREG["Blessés : Present / Absent (2 primitives au sol + carrying sur drone)"]
        ZONES["Zones : NoComModel + Suspect (Pilier 1) + Wreck (Pilier 2) + COV_BODY"]
        TOPO["Topologie SemanticMap (CRDT blocs + zcell + portes) & Frontières"]
        META["Méta-essaim : home, secours, closed/openings"]
    end

    subgraph E4["4. Décision & Sécurité Bas Niveau"]
        BRAIN["Socle AuctionBase / EnchereBrain + EndOfGameBudget (ticks + walltime optionnel)"]
        SEC["nocom_bounce · temoin (brain.suspend) · parking go_home (non-bloquant)"]
    end

    subgraph E5["5. Exécution, Trafic & Conduite"]
        HAND["Hand (propriétaire unique saisie/portage/dépose -> HandEvent)"]
        NAV["Navigator + RoutePlanner + Pilotes + TrafficController + Safety(drone + Load)"]
    end

    E1 --> E2
    E1 --> E3
    E2 <--> E3
    E3 --> E4
    E2 <--> BRAIN
    E4 --> E5
    GRID --> NAV
    ZONES --> NAV
```

### Tableau de synthèse par aspect

| # | Aspect | État actuel | Importance d'unifier | Mécanique cible résumée |
|---|---|---|---|---|
| 1 | **Protocole de comm & convergence** | Fragmenté-patché | **Critique** | `net.py` (`t`, `ttl`, purge sans casser `ranges`, `subscribe` ordonné) + **4 patrons formels** couvrant tous les canaux. |
| 2 | **Blessés & modèle d'état** | Fragmenté-patché | **Critique** | **2 primitives au sol** (`Present` / `Absent`) + `carrying` sur le drone ; suppression des 6 états, de `sauve` et de `posed_at`. |
| 3 | **Zones spéciales & sécurité mortelle** | Fragmenté-patché | **Critique** | `NoComModel` unifié (`porte` + `zcell`) + `Suspect` + `Wreck` séparé des capsules + `COV_BODY` ; fin des zones orange en NoCom (`M02`). |
| 4 | **Couverture, frontières & topologie** | Partiellement unifié | **Haute** | Pooling 2×2 exact, `COV_SEM` sans fuite mur fin, ROI-rebuild sur boucle, `IsolatedFilter` aligné sur `COV_SEM_R`, 4-connexité `frontiers`, CRDT `SemanticMap`. |
| 5 | **Saisie/Dépose (`Hand`), `EnchereBrain` & Fin de partie** | Partiellement unifié | **Haute** | `Hand` propriétaire unique (`HandEvent` → libération immédiate `LOCK`), `AuctionBase` découplé d'`EssaimBrain`, `EndOfGameBudget` unique (ticks + walltime désactivable). |
| 6 | **Conduite, évitement, contrôleurs & SLAM local** | Fragmenté-patché | **Moyenne (prudent)** | Table physique/marges unique, `TrafficController` encapsulé + 4 fixes chirurgicaux, `Pose` 100 % monde, fast-path `to_mine`, `PoseEKF` allégé. |

---

## 3. Sous-thème 1 — Protocole de communication unifié & convergence (`net.py` + canaux)

### 3.1. Évolutions de `net.py`
1. **Format `Item` unifié** (suppression de `size` et `budget` factices) :
   ```python
   @dataclass(frozen=True)
   class Item:
       origin: int
       stream: str            # "etat" | "petit" | "carte" (ordonnancement logique)
       key: tuple
       rev: int               # strictement croissant par (origin, stream)
       t: int                 # pas de simulation global d'émission
       ttl: int | None        # None = permanent ; expiré si t_now - it.t >= it.ttl
       data: object           # immuable
   ```
2. **Purge / compaction du `store` sans casser `known` ni `ranges`** :
   * `known[s][o]` et `_rev[s]` sont **strictement monotones** (ne décroissent jamais).
   * Dans `build(t)`, si `hi_known > base`, émettre **toujours** `ranges.append((s, o, base, hi_known))` **même si `sent` est vide** (tous les items intermédiaires ont expiré ou été remplacés) → empêche tout blocage `STALL` sur reconnexion.
   * **Anti-résurrection en O(1) RAM** dans `ingest(packets, t)` : rejeter tout item tel que `it.origin == me`, ou expiré (`t - it.t >= it.ttl`), ou `it.rev <= known[s][o]`, ou `old.rev >= it.rev`.
   * Compaction périodique (`PURGE_EVERY = 20` pas) : supprime les items expirés de `store` et reconstruit `_revs`/`_rk`.
   * **Règle de sûreté** : tout anti-fait qui annule un fait permanent (`w_abs`, `opening`) a `ttl = None` dans `Net.store`.
3. **Dispatch déclaratif ordonné avec file d'attente coalescée** :
   * `net.subscribe(prefix, handler, *, ready=None, priority=10)` remplace le `if/elif` de `body.py:225-234`.
   * Si `ready()` est faux (ex. `sem.origin is None`), les items restent dans `pending[(origin, key)]` (coalescés par `rev` max → RAM bornée) et sont livrés dès que `ready()` passe vrai.
   * **Ordre de priorité fixe** : `0` `Slam` (`sub`, `pose`, `opening`) → `1` `World` / `Wounded` / `Zones` → `2` `SemanticMap` (`ready: origin is not None`) → `3` `Brain` (`cerveau`) et crochets réactifs `Body`.

### 3.2. Les 4 patrons formels de convergence et mapping complet des canaux

| Patron | Règle d'écrasement & fusion | Borne RAM / CPU |
|---|---|---|
| **P1 — `LWW-Owner`** | 1 clé par `(origin, key)` ; plus haute `rev` (ou `it.t` inter-flux) gagne. Bail optionnel `ttl`. | $O(N_{\text{drones}})$ ou purgé à expiration `ttl`. |
| **P2 — `G-Set-Spatial`** | Clé quantifiée spatialement ; union idempotente de tous les `origin` + fusion déterministe à la lecture. | $O(\text{aire} / \Delta^2)$, indépendant du temps $t$. |
| **P3 — `Causal-Cancel`** | Fait positif et anti-fait horodatés sur clés séparées ; un anti-fait $(t_a, p_a)$ annule tout fait $(t_f, p_f)$ avec $t_f \le t_a$ et $\|p_f - p_a\| < R$. | Anti-faits quantifiés par cellule (`max(t)`) ; faits annulés purgés de l'index actif. |
| **P4 — `Rank-Join`** | CRDT semilattice sur ordre total strict $\succ$ ; $\max_{\succ}$ appliqué **symétriquement** en réception et en recalcul local. | Exactement 1 valeur retenue par clé logique ($O(N_{\text{blocs}})$). |

**Table complète des canaux unifiés** *(les balises `Beacon` restent directes, hors-store, non relayées)* :

| Canal (`Item.key`) | Flux | Patron | `ttl` | Payload `data` | Consommateur(s) |
|---|---|---|---|---|---|
| `("sub", sid)` | `carte` | **P1** | `None` | `(origin_xy, box, z_L, C, (cbox, z_cov))` (`scan_t = it.t`) | `Slam` (0) |
| `("pose", sid)` | `petit` | **P1** | `None` | `(cx, cy, cth)` (réconcilié par `it.t` sans écraser `scan_t`) | `Slam` (0) |
| `("drone",)` | `etat` | **P1** | `None` | `(x, y, kind, carrying, gps_ok)` | `World` (1) |
| `("secours",)` | `etat` | **P1** | `None` | `(x, y)` (agrégation déterministe) | `World` (1) |
| `("home",)` *(nouveau)* | `etat` | **P1** | `None` | `(x, y)` (remplace la capture passive `t <= 15`) | `World` / `Body` (1) |
| `("soupcons",)` | `etat` | **P1** | `600` / `60` | `tuple[(suspect, x, y, ux, uy, t_s)]` | `Zones` (1) |
| `("cerveau", "offre")` | `etat` | **P1** | `300`/`250`/`60` | `(kind, key, x, y, score)` *(allégé sans `closed`)* | `Brain` (3) |
| `("porte", kind, gx, gy, dbin)` | `etat` | **P2** | `None` | `(x, y, ux, uy)` *(unifie `world.porte` + `semantic.zone`)* | `Zones` (1), `SemanticMap` (2) |
| `("zcell", kind, bx, by)` *(nouveau)* | `petit` | **P2** | `None` | `tuple[(gx, gy)]` *(cellules `inside==True` uniquement, pas `24 px`)* | `Zones` (1), `SemanticMap` (2) |
| `("epave", gx, gy)` | `etat` | **P2** | `None` | `(x, y, cut_x_or_None, cut_y_or_None)` *(épave physique réelle, jamais les capsules)* | `Zones` (1) |
| `("w_pres", tid)` *(simplifié)* | `etat` | **P3** | `None` | `(x, y, cat, tag)` *(pistes confirmées `n >= KEEP_N` ; `it.t = t_seen`)* | `WoundedRegistry` (1) |
| `("w_abs", gx, gy, is_hard)` *(simplifié)* | `etat` | **P3** | `None` | `(x, y, r, kind)` *(`kind ∈ {"taken","empty_far","empty_site"}`)* | `WoundedRegistry` (1), `Hand` (3) |
| `("closed", gx, gy)` *(découplé)* | `etat` | **P3** | `None` | `(x, y)` | `World` / `Brain` (1) |
| `("opening", gx, gy)` *(nouveau)* | `etat` | **P3** | `None` | `(x, y, size)` *(issu de `map_events.openings`)* | `Slam` (0), `World` (1), `SemanticMap` (2), `Brain` (3) |
| `("bloc", bx, by)` | `petit` | **P4** | `None` | `(open_t, n_known, ver, items)` | `SemanticMap` (2) |

*(Supprimés : `world.lien`, `semantic.zone`, `semantic.in` en log infini, `blesse` état `"oublie"`/`"sauve"`/`"tenu"`, `closed` dans `cerveau/offre`.)*

---

## 4. Sous-thème 2 — Blessés & modèle d'état (Local + Essaim)

### 4.1. Ce qui est voulu
* Un blessé peut être **pris, reposé ailleurs (relais), puis repris** par un autre drone sans limite de cycles.
* **Modèle minimaliste** : au sol, un blessé est soit **présent**, soit **absent/effacé** ; pendant le transport, il est uniquement porté par l'état du drone (`carrying`), jamais comme piste au sol.
* **Biais prudent sur les blessés mobiles** : mieux vaut tolérer un léger excès de candidats plutôt que l'essaim conclue trop tôt qu'il n'y a plus de blessés et rentre.

### 4.2. Bugs et incohérences actuels
1. **Dédoublonnage destructif (`tracks.py:306-329`)** : déduplique `< 20 px` dans l'ordre d'insertion sans priorité → une vieille piste `lost` peut supprimer une piste `held=True` (corrompt `Hand` et publie `"oublie"`).
2. **Effacement abusif par un porteur (`tracks.py:236-248`)** : efface la piste libre la plus proche à `< 80 px` d'un blessé porté si elle tombe entre deux rayons sémantiques.
3. **Contradiction docstring/code dans `Body._ghosts()` (`body.py:167-169` vs `205-207`)** : publie `empty_at` et supprime `w.mine` même pour un mobile.
4. **Test de vide sur 1 seul rayon lidar** (`tracks.py:293-294`, `body.py:194-195`).
5. **Relais cassés** : `body.posed_at` est local et jamais purgé ; `world.wounded()` ne filtre `vides` que sur `FREEISH` (pas `"pose"`), et les cerveaux ignorent `"pose"`.
6. **Code mort & fuite CPU dans `world.py`** : `if t > g.t:` (`world.py:271`) toujours faux après tri `(-t, src)` ; `world.saved()` utilise `q.t` (dernier pas vu) au lieu du pas de dépose ; `wounded_rx` et `vides` jamais purgés et mutés pendant la lecture (`world.py:240`).

### 4.3. Mécanique cible unifiée (`WoundedRegistry`)

* **2 primitives au sol (Patron P3 `Causal-Cancel`) + `carrying` sur le drone** :
  * **`Present`** : `("w_pres", track_id) -> (x, y, cat, tag)` avec `it.t = t_seen` (jamais `t_now`), publié uniquement pour les pistes confirmées (`n >= KEEP_N` ou `tag is not None`). `tag ∈ {None, "relais", "mur"}` est une simple métadonnée pour le cerveau, orthogonale à la réconciliation.
  * **`Absent`** : `("w_abs", gx, gy, is_hard) -> (x, y, r, kind)` avec `it.t = t_abs`.
  * **Transport** : dès la saisie, la piste est retirée de `Tracker.tracks` et `Absent(t_take, pos, R_TAKE=45, "taken")` est émis. `Hand` garde juste `carried_cat` localement en cas de pose/chute. **Plus besoin d'état `sauve`, ni de `held`/`posed`/`oublie`/`_an`/`_saved`/`posed_at`** :
    * *Livraison au centre* : rien à publier au sol (`Absent("taken")` à la saisie a déjà annulé tous les `Present` antérieurs, même après coupure radio longue).
    * *Pose en relais en `P2`* : injecte une piste locale confirmée (`t = t_pose`, `cat = carried_cat`, `tag = "relais"`) → publie `Present(t_pose, P2)` (`t_pose > t_take` l'emporte même si `P2 ≈ P1`). Reprise ultérieure en `P2` → `Absent(t_reprise, P2, 45, "taken")`.
    * *Chute accidentelle* : identique à une pose avec `tag = None`.
* **Matrice d'annulation prudente pour les mobiles** (`Present(t_p, p, cat)` annulé par `Absent(t_a, a, r, kind)` si `t_p <= t_a` et `dist(p, a) < r`) :
  * `kind == "taken"` (saisie ou vu `grasped=1` à `< 35 px` d'une piste `lost`) → annule **tous** (`fixe`, `?`, `mobile`).
  * `kind == "empty_far"` (test **multi-rayons** lidar couvrant le cône du corps `±max(atan2(10, d), 0.04)`, tous les rayons `> d + 25 px`, pendant 8 pas) → annule **`fixe` uniquement**.
  * `kind == "empty_site"` (visite sur place `< 40 px`, 0 blessé vu au sémantique à 200 px sur 360° pendant 15 pas) → annule **tous** (nettoie l'ancienne position d'un mobile parti ailleurs).
* **Priorité stricte & convergence** :
  * Dans `Tracker.update()`, trier avant dédoublonnage `< 20 px` par `(not q.lost, q.t, q.n)` ; en fusion, `"mobile"` domine `"fixe"`, `"fixe"` domine `"?"`.
  * `world.apply_absent(...)` propage en un seul point vers `world.absents` (indexé par cellule 20 px → $O(\text{nb blessés})$), `world.wounded_rx`, `Tracker.tracks`, et `Hand.notify_taken(...)`.
  * `world.wounded(tracks, t)` est **pur** (sans effet de bord) et mis en cache par `(t, _ver)`.

---

## 5. Sous-thème 3 — Zones spéciales & sécurité mortelle (`zones.py`)

### 5.1. Ce qui est voulu
* **Pilier 1 — Coupures de comm hors NoComZone connue** : détecter les silences hors NoCom pour distinguer mort vs vivant. Le **`nocom_bounce` est voulu** (le 1er drone entrant en NoCom inconnue ressort prévenir que c'est une NoComZone, pas une KillZone). Si un drone meurt et glisse sur son élan, l'absence de bounce le détecte.
* **Pilier 2 — Détection d'épaves** : un drone immobile, sans comm, hors NoComZone connue est une épave.
* **Zéro zone orange intempestive** quand plusieurs drones opèrent ensemble en NoComZone (`MapMedium02`).

### 5.2. Diagnostic exact des bugs actuels (et des zones orange sur `M02`)
1. **Cause n°1 des zones orange en NoCom (`zones.py:408`)** : `_discs` émet un disque orange `KILL_R = 90 px` dès `NOCOM_PRUD = 20` pas d'immobilité (`14` obs) en NoComZone, sans vérifier `not near_gate` ni `comm_fresh` → chaque collègue qui saisit/ralentit génère un disque orange (45 pas) qui fait freiner les autres (effet boule de neige).
2. **Géométrie fragmentaire (`near_gate` vs `near_entry`, `zones.py:176-188`)** : `near_gate` ne couvre que `275 × 160 px` par porte alors que la NoComZone de `M02` fait `414 × 254 px` → un 2e drone entrant à `> 80 px` déclenche un `Suspect` orange de 600 pas (et s'il porte, il ne bounce pas).
3. **Faux muets inexpliqués (`zones.py:214-241`)** : avec `DRONE_EVERY = 10` pas, la dernière position connue avant l'entrée NoCom est 50–70 px avant le bord, hors de `near_gate` (`-35 px`) → après 60 pas, le drone est classé muet inexpliqué (`self._mute = True`) → disques orange à tout va dès `PRUD_MIN = 3` pas.
4. **`_capsule` pollue `self.wrecks` (`zones.py:234-241` vs `306-308`)** : les disques synthétiques de capsule injectés tous les 30 px dans `self.wrecks` créent 2–3 clusters de 110 px dans `_unexplained_mute()` et bloquent la confirmation des morts suivantes.
5. **`alive_ahead()` ignore `ALIVE_NOGPS_R` (`zones.py:412-414`)** : garde 35 px au lieu de 95 px en NoGPS (chevauchement NoGPS/NoCom sur `M02`).
6. **Hystérésis cassée (`zones.py:255` vs `261`)** : appariement `< 30 px` mais reset `obs=1` dès `> 20 px`.
7. **Suppression définitive d'épave près d'une entrée NoCom (`zones.py:282-283`)** : dangereux si une KillZone borde la NoComZone.
8. **Fenêtre silence trop étroite (`zones.py:202`)** : `LEASE..LEASE+5` (5 pas seulement) rate un silence sur micro-coupure.

### 5.3. Mécanique cible unifiée
* **3 structures propres et séparées** (ramenant `zones.py` de 28 constantes à **15 constantes**) :
  1. **`NoComModel`** *(remplace `near_gate` et `near_entry`)* : alimenté par `("porte", "radio", ...)` + `("zcell", "radio", ...)` (cellules `24 px` `inside == True` partagées en Patron P2) + lobe initial `[0, 160] × [-80, 80]` derrière chaque porte. Expose `contains(xy, margin)`, `heading_into(xy, u, lookahead=75 px)` (absorbe `DRONE_EVERY * V_MAX` dans `_unexplained_mute`), et `known_entry(xy, u)` (pour décider `nocom_bounce`).
  2. **`Suspect` (Pilier 1 — `@dataclass`)** : créé si `t - tl >= LEASE` hors `nocom.heading_into(...)`. Levé si `news > s.t`, ou `alive_ahead` (utilisant `_alive_r(peer_gps)` = `ALIVE_NOGPS_R` si l'un des deux est sans GPS + consultation de `self.neigh`), ou `body_visited(s.ahead(), since_t=0)` (`cov_cls == COV_BODY`).
  3. **`Wreck` (Pilier 2 — `@dataclass`)** : stocke uniquement l'épave physique réelle (`pos`, `t_first`, `t_last`, `obs`, `had_comm`, `confirmed`, `alert`, `cut_pos`, `cut_dir`). **Les capsules de glissade sont générées à la volée dans `_discs(t)` et jamais stockées dans `self.wrecks`**.
* **Fin des zones orange en NoComZone** :
  * Suppression de la branche `NOCOM_PRUD` dans `_discs` : à l'intérieur d'une NoComZone connue, **aucun disque orange** n'est émis pour un collègue immobile ; le suivi silencieux continue et passe directement en **rouge confirmé** après `NOCOM_CONFIRM = 150` pas (`60` obs).
  * Suppression de `near_entry` (`zones.py:282-283`) : côté extérieur un drone vivant est éliminé par `alive_at` (une vraie épave reste confirmée) ; côté intérieur elle passe sur le régime lent `NOCOM_CONFIRM`.
* **Intégration `COV_BODY` asymétrique** (`body.zones.body_visited`) :
  * Pour un `Suspect` : `since_t = 0` (si un drone vivant est déjà passé physiquement devant le point de coupure, ce n'est pas une KillZone).
  * Pour un `Wreck` non confirmé : `since_t = w.t_first` (une épave peut glisser sur une case traversée *avant* sa mort, mais pas si un drone vivant la traverse *après*).
  * **Écarté le 2026-12-16 (décision d'Alexandre : `COV_BODY` sur les soupçons seulement).** Raison, en tête de `zones.py` : `cov_t` est le dernier pas *vu*, pas le pas de la traversée, donc `since_t = t_first` lèverait à tort une vraie épave regardée par un témoin.

---

## 6. Sous-thème 4 — Couverture native, frontières, ouvertures & topologie (`SemanticMap`)

### 6.1. Ce qui est voulu
* Poursuivre la couche native `cov_cls` / `cov_t` (`ab5843f`) sans fuites ni fantômes.
* Garder `SemanticMap`, `cov_t` et `wall_seen` pour le futur cerveau global : la topologie doit converger entre drones avec une RAM/CPU bornée.
* Partager `slam.openings` pour rouvrir `closed` et mettre à jour `SemanticMap`.

### 6.2. Bugs et incohérences actuels
1. **`gridmap.py:134-163`** : `cv2.resize` sur indices 3 px impairs décale `COV_LIDAR` de 3 px ; `cv2.fillPoly` plein jusqu'à 185 px et `cv2.circle(..., 24)` font traverser `COV_SEM`/`COV_BODY` à travers les murs fins ; asymétrie `CW`/`CH` dans `slam_comm.py:48-49` vs `352-353`.
2. **`slam.py:416-425, 457-523`** : `cov_cls` n'est jamais déplaqué quand `C` bouge sur fermeture de boucle ; `C_t` rajeunit artificiellement `cov_t` lors d'un simple message `"pose"`.
3. **Contradiction `IsolatedFilter` (`CHECK=140`) vs `cov_cls` (`COV_SEM_R=185`)** : obstacles vus entre 140 et 185 px couverts par `COV_SEM` (plus de frontière) mais effacés à vie en `DOUBT`.
4. **`frontiers.py`** : sondage 5×5 (`lines 140-159`) traverse les murs de 6–12 px ; ombres carrées 78×78 px (`lines 98-105`).
5. **`SemanticMap`** : log infini `("in", kind, k0)` ; doublon `("zone", ...)` vs `world.porte` ; `_window()` (`semantic.py:380-385`) écrase des blocs reçus plus renseignés (et les blocs de la dilatation 3×3) ; perte si `origin is None` ; pas de `open_t`/`ver` sur les blocs.

### 6.3. Mécanique cible unifiée
* **Couverture native exacte (`gridmap.py`, `slam.py`, `slam_comm.py`)** :
  * Pooling **2×2 OR exact** sur `patch` aligné aux bornes paires (plus de `cv2.resize`), puis dérivation géométrique directe de `COV_BODY` / `COV_SEM` / `COV_LIDAR` **uniquement sur les cases où `p_cov` est vrai** (zéro fuite à travers murs fins, moins de CPU).
  * Dans `slam.py`, stocker `g_cbox` par sous-carte ; en cas de déplacement `C` (ou `w == 0`), remettre à zéro `cov_cls`/`cov_t` uniquement sur la **ROI invalidée** et replaquer les seules sous-cartes dont la boîte AABB intersecte la ROI (`O(0)` hors boucle). Séparer `scan_t` (reçu sur `"sub"`) de `C_t` (reçu sur `"pose"`).
  * Dimensions `Submap` arrondies au multiple de `COV_SCALE` + `cbox` explicite dans le payload `"sub"`.
* **`IsolatedFilter` + `frontiers.py` unifiés** :
  * Portée sémantique unique `CHECK = COV_SEM_R` importée depuis `gridmap.py` (naissance directe en `WALL` si `d < 120 px`, `DOUBT` entre `120` et `COV_SEM_R`).
  * `IsolatedFilter.apply(..., cov_cls=self.cov_cls)` promeut automatiquement tout `DOUBT` sur `COV_BODY` (immédiat) ou `COV_SEM` (après `SEEN` pas sans corps suivi) → suppression complète de `doubts` dans `frontiers.py`.
  * `frontiers.py` en **4-connexité stricte** (`_CROSS4` + 4 voisins cardinaux au lieu de 5×5) et ombres en **disque euclidien exact `R=30 px`** restreint à la composante 4-connexe libre (`~_mocc`) pour les blessés.
* **Topologie `SemanticMap` convergente & bornée** :
  * CRDT de blocs (**Patron P4**) sur l'ordre total strict `(open_t, n_known, -origin, ver)` appliqué **symétriquement** dans `comm_in` et dans `_window()` (seuls les blocs avec `db[bx, by]` non dilaté sont candidats à redescription).
  * Suppression de `("zone", ...)` (lit `zones.known(k)`) et de `("in", ...)` (remplacé par `("zcell", kind, bx, by)` en Patron P2 : `n_in` depuis `_z_in`, `n_out = max(n_body - n_in, 0)` dérivé de `cov_cls == COV_BODY`).
  * `origin` passé dès `SemanticMap.__init__` + file d'attente `ready` dans `Net`.
  * `slam.openings` partagé (`("opening", gx, gy)`, Patron P3) : invalide `("closed", gx, gy)` si `t_open > t_closed` et `dist <= 120 px`, et incrémente `open_t` des blocs `SemanticMap` touchés.

---

## 7. Sous-thème 5 — `Hand`, `EnchereBrain`, Fin de partie & frontière `Body` / `Brain`

### 7.1. Ce qui est voulu
* **Unifier `Hand` / `Body` sans changer le comportement validé** (un seul propriétaire de la machine d'état et des timeouts).
* **`EnchereBrain`** = socle standard d'enchères réutilisable par les futurs cerveaux interchangeables.
* **Estimation fin de partie unique et non divergente** (distance réelle à vitesse moyenne sûre) : **ticks max toujours actif** + **temps réel de simulation désactivable** (pour les runs en parallèle).
* **`temoin`** (sécurité bas niveau) peut muter le cerveau proprement ; **parking (`go_home`)** ne doit jamais bloquer la prise de nouvelles missions.

### 7.2. Bugs et incohérences actuels
1. `Body.act()` mute les champs privés de `Hand` et empile 3 niveaux de timeouts (`APPROACH_MAX=900` vs `APPROACH_T=200`+`PROG_T=15` ; `DEPOSE_STALL=60` vs `DROP_STALL=80` vs `_stuck=60`).
2. `DriveIn.load` n'est jamais renseigné par `base.py:218-221` → `pilots.Load` est inactif, la sécurité porteur ignore le blessé tenu.
3. `at_end` (`handling.py:185-190`) basé sur la seule distance à `self.target` (risque de faux positif/négatif) ; `Hand._on_target()` masque tous les blessés (`tr.on_wounded`) ; bug de log dans `Hand.take()`.
4. `LOCK` non libéré immédiatement sur coupure d'approche ou échec `Hand`.
5. `EnchereBrain` hérite d'`EssaimBrain` (10 attributs morts) ; deux estimateurs fin de partie divergents (`_fits_time` vs `_late`) sans garde temps réel ; `body.py:380-382` mute `brain._publish`/`brain.task` en privé ; `_home_spots()` (`body.py:585-586`) sans vérification de bornes.

### 7.3. Mécanique cible unifiée
* **`Hand` propriétaire unique** :
  * Absorbe `line_clear`, `take_ok`, `_drop_point`, `_sees`, `_bad_drops`, `_drop_wait`, `DROP_STALL`, `PROG_T/D`, `CUT_N`, `NO_TAKE`, `APPROACH_MAX = 200` (un seul timeout par phase), et `self._load: Load | None` (synchronisé sur `nav.load` → `DriveIn.load`).
  * `Hand.step(f, rescue, neigh) -> (cmd, list[HandEvent])` avec `kind ∈ {"grasped", "saved", "posed", "no_post", "cut", "failed", "drop_blocked"}`.
  * **Livraison robuste (`_is_saved_at_release`)** : vérifie qu'aucun blessé libre n'apparaît au sémantique à `< 45 px` de `load()` (anti-faux-positif) **et** que `load()` est à `< 50 px` d'un point visible de `slam.rescue_pts` (ou fallback `target`).
  * **`_on_target()`** : masque uniquement les rayons autour de `self.track`, jamais les autres blessés suivis ni les blessés portés.
* **Socle `brains/common.py` + `brains/auction.py` + `brains/enchere.py`** :
  * `BrainBase` expose `decide`, `on_item`, `suspend(body, t, reason)` (appelé par `temoin` → publie `None` avec `force=True`) et `on_hand_event(body, ev)` (libère immédiatement `LOCK` sur `cut`/`failed`/`saved`/`posed`).
  * `AuctionBase(BrainBase)` découple complètement `EnchereBrain` d'`EssaimBrain` (hooks `generate_tasks`, `execute_task`, `is_same_task`, `rekey_remote`, `lease_for`).
  * `StartSpread` extrait en composant autonome.
  * **`EndOfGameBudget` unique** (alimenté par `Frame.wall_s = drone.elapsed_walltime` et `use_walltime: bool`, défaut `False` pour bancs parallèles) :
    * EMA anti-pic sur `s/pas` global après `WALL_WARMUP = 15` pas (`WALL_ALPHA = 0.05`, réserve `1.5 s`).
    * `remaining_steps(t) = min(t_limit - t, wall_rem / s_per_step)` (si `use_walltime`, sinon `t_limit - t`).
    * Même `est_dist(d_eucl, nav_cost)` (`min(nav_cost, max(2.2*d_eucl, d_eucl + 350))` ou `1.4 * d_eucl`) et `steps_for(d) = 1.5 * (d / 4.0) + 150` partagés entre `must_go_home()` et `fits_time()`.
  * **`Body.request_replan(t, delay=0)`** remplace tous les accès directs à `nav._last_plan`.
  * **Parking non-bloquant** : `("home",)` partagé (Patron P1) + bornage `[0, W)×[0, H)` dans `_home_spots()` ; garé en `"home"`, `decide()` reste appelé tous les `PLAN_PERIOD` pas (et réveillé immédiatement par `request_replan()` sur nouveau blessé / `opening`).

---

## 8. Sous-thème 6 — Conduite, évitement, contrôleurs & SLAM local

### 8.1. Ce qui est voulu
* **Préserver le comportement d'évitement acquis** (glissement 2 drones y compris face-à-face, anti-bouchon multi-drones, traversée du couloir fin du haut) et **conserver tous les contrôleurs branchables** (`pilotes`, `ancien`, `curve.py`, `control.py`, `Sprint`, `MODES`) pour le futur cerveau global.
* **Unifier la lisibilité** (table physique/marges unique, trafic encapsulé) et corriger les bugs francs prouvés.
* **SLAM** : démarrage avec GPS ; `Pose` homogène 100 % repère monde.

### 8.2. Bugs et incohérences actuels
1. **Constantes éclatées/divergentes** : `ACC_CARRY = 0.1833` dans `pilots.py:27` vs `0.18` dans 4 autres fichiers ; `BODY_R = 12` (blessé dans `route.py`) vs `BODY = 14` (drone) ; rayon porteur `45 px` (`base.py:234`) vs `40 px` (`base.py:277, 348`).
2. **4 bugs trafic dans `base.py`** : fall-through après `_lane_decide` (`l.342-346`) ; `out` non vérifié contre les murs en jonction T (`l.292`, timeout 500 pas) ; `_yield`/`_jam` non purgés au repos (`l.247-248`) et gelés si `others` vide ; `Porteur` en rotation (`|v| < 0.3`) qui reset `_stuck`.
3. **Bugs Pilotes & Route** : demi-tour `Rapide.want → motion.follow` à `< 40 px` (`pilots.py:495-496`) ; `seen_ahead` décalé (`path[0]` vs `L.P`) ; `d_esc = 0` en bloc entièrement étroit (`route.py:439-441`) ; double `approxPolyDP` après `_safe_revert` (`route.py:757, 823`) ; absence de clip `[-1, 1]` sur `mpc`/`courbe` (`base.py:186, 204`).
4. **SLAM local** : `Slam.step()` (`slam.py:208`) retourne `(vx, vy)` en repère local ; `offset_at`/`to_mine` reconstruit `_oc` à vide quand `xreg_per_step = 0` ; `PoseEKF` propage 3 biais AR(1) inutilisés quand `use_graph = True` et estime la vitesse deux fois ; `slam.py:82` alloue `hits` sur la grille globale.

### 8.3. Mécanique cible unifiée (à iso-comportement)
* **Table unique physique & marges** (tête de `config.py`, importée partout) :
  * Physique : `DRAG = 0.95`, `ACC = 0.55`, `ACC_CARRY = 0.18`, `V_MAX = 11.0`, `V_MAX_CARRY = 3.6`, `ROT_MAX = 0.176`.
  * Géométrie : `DRONE_R = 14.0`, `WOUNDED_R = 12.0`, `CARRIER_LEVER = 26.0`, `CARRIER_MATCH_R = 45.0`, `DRONE_SPAN = 26.0`, `SAFE_R = 18.0` (`DRONE_R + 4.0`). Marges murs conservées à leurs valeurs exactes (`14 / 15 / 16-18-22 / 18 / 22-24 / 28`) mais exprimées par rapport à `DRONE_R` / `SAFE_R`.
* **`TrafficController` encapsulé dans `avoid.py`** :
  * Rapatrie la poussée au repos (`_idle_push`) et `B/S/E/F` hors de `base.py` (délégations `nav.in_lane`, `nav.calm`, `nav.jam_n` pour compatibilité).
  * Fixes chirurgicaux : `return` immédiat dès que `_lane_decide` active S ; sondage de `out` et `target` contre `occ` et `room >= DRONE_R + 2` en jonction T ; `clear_active()` au repos + continuation des états actifs même si `others` vide ; distinction `not has_goal` (reset `_stuck`) vs `has_goal and u is None` (gèle `_stuck` sans reset pour `Porteur`).
* **Fixes chirurgicaux Pilotes & Route** :
  * `Rapide.want` passe à `motion.follow` le suffixe `L.P[L.k + 1:]` (plus de demi-tour vers `path[1]`).
  * `RoutePlanner.seen_ahead(path, pos=self.pos)` mesure directement devant `pos` (suppression de `- sp` dans `Rapide`/`Porteur`).
  * Si `not s_free.any()` dans le bloc de départ, chercher `d_esc` dans les blocs voisins construits (`route.py:439-441`).
  * `_simplify_safe` après `_safe_revert` (et pas d'`approxPolyDP` dans `_fine` si `self.lanes`).
  * Clipping unique `[-1, 1]` en sortie de `Navigator.command()` pour tous les contrôleurs.
* **SLAM local propre** :
  * `Slam.step()` tourne `(vx, vy)` par `T_gl[2]` (contrat `Pose` 100 % monde ; suppression des rotations manuelles dans `base.py`/`body.py`).
  * Fast-path `if not self.xreg:` dans `_index_offsets`, `offset_at`, `to_mine`, `dir_to_mine`.
  * `PoseEKF` : état 3D `[PX, PY, TH]` si `use_graph` (6D avec biais si `not use_graph`), vitesse unique `self.v` (en conservant la détection `odo_shock`), suppression des méthodes mortes `update_landmark`/`update_heading`.
  * `alloc_hits=False` sur la grille globale + garde `if self.hits is not None:` dans `Grid.insert`.

---

## 9. Synthèse : briques à conserver vs vrai code mort / doublon

* **À conserver (futur cerveau global & comportements validés)** :
  * `semantic.py`, `semantic_cuts.py`, `semantic_comm.py` (topologie convergente CRDT).
  * `curve.py`, `control.py`, `pilots.Sprint`, `MODES` (contrôleurs et profils branchables).
  * `cov_t`, `wall_seen` (fraîcheur couverture / revisite de portes / blessés mobiles).
  * `nocom_bounce` (distinction NoComZone vs KillZone) et règles d'évitement `B/E/F/S` + `_along_walls`.
* **Vrai code mort ou doublon avéré à retirer lors des refontes** :
  * `world.lien` / `links_rx`, `semantic.zone` (doublon de `world.porte`), `semantic.in` en log infini (remplacé par `zcell`).
  * `world._saved`, `_an`, `_free_pos`, `body.posed_at`, états blessés `oublie`/`sauve`/`tenu`/`pose`/`pris` (remplacés par `Present`/`Absent`).
  * `handling._choose_side()` (`pick=False`), `hand.target_rel`, `isolated.segments()`, `frontiers.doubts` / `DOUBT_R`, `motion.SWEEP`, `predict.update_landmark` / `update_heading`, `posegraph.Node.bgps/bcmp`, `config.sem_core_margin_cells`, `net.is_acked`.
  * `wallmap.py`, `wallmsg.py`, `handling_wall.py` (490 L inactives ; à isoler ou retirer si la piste « messages muraux » n'est pas retenue).


---

## 10. Plan d'exécution incrémental (minimal, ordonné par dépendances et testé unitairement)

**Principe** : ne pas tout réécrire d'un coup. Chaque étape est autonome, corrige des bugs francs et/ou unifie ce qui doit vraiment l'être, laisse l'agent 100 % jouable à chaque commit, et est validée par des **tests unitaires rapides (sans simulateur complet)** + un banc ciblé `perf/slam/` quand pertinent.

> **Convention de tests** : créer un dossier dédié `tests/agent_slam/` exécutable en quelques secondes via `pytest tests/agent_slam/` (tests purement unitaires sur les classes Python), complété par les bancs existants (`perf/slam/zone_bench.py`, `hand_bench.py`, `route_bench.py`, `traffic_bench.py`, `swarm_bench.py`).

### Étape 1 — Fondations à risque quasi nul (constantes, `Pose` monde, fast-path `to_mine`, `alloc_hits`)
> **État (vérifié le 2026-12-16)** : fait (`bfab593`, `162c7c9`). Points 1 à 4 dans le code, tests dans `test_foundations.py` (et `test_coverage_frontiers.py` pour l'identité sans `xreg` et la grille sans `hits`). Point 5 (`PoseEKF`) laissé de côté comme prévu. Résidus : `0.55` en dur dans `avoid.py` (c'est `ACC`), marges murs pas encore exprimées par rapport à `DRONE_R` / `SAFE_R`.

* **Fichiers touchés** : `config.py`, `slam.py`, `slam_comm.py`, `gridmap.py`, `base.py`, `pilots.py`, `motion.py`.
* **Modifications** :
  1. Centraliser les constantes physiques & géométriques (`DRAG`, `ACC`, `ACC_CARRY = 0.18`, `V_MAX`, `V_MAX_CARRY = 3.6`, `DRONE_R = 14.0`, `WOUNDED_R = 12.0`, `SAFE_R = 18.0`, `CARRIER_MATCH_R = 45.0`) dans `config.py` et aligner `pilots.py` / `route.py` / `base.py`.
  2. Tourner `(vx, vy)` par `T_gl[2]` dans `Slam.step()` (`slam.py:208`) et supprimer les rotations manuelles dans `base.py:145, 158` et `body.py:262`.
  3. Ajouter le fast-path `if not self.xreg:` dans `slam_comm.py` (`_index_offsets`, `offset_at`, `to_mine`, `dir_to_mine`).
  4. Mettre `alloc_hits=False` sur la grille globale (`slam.py:82`) avec garde `if self.hits is not None:` dans `gridmap.py:128`, et centraliser le clipping `[-1, 1]` en sortie de `Navigator.command()`.
  5. *(Non touché ici : `PoseEKF` reste tel quel tant qu'aucun gain supplémentaire n'est requis.)*
* **Tests unitaires (`tests/agent_slam/test_foundations.py`)** :
  * `Slam.step()` avec `T_gl[2] != 0` renvoie `(vx, vy)` déjà tournés (vérification de parité exacte avec l'ancienne formule de `base.py`).
  * `to_mine` / `offset_at` renvoient l'identité en `O(1)` quand `xreg` est vide.
  * `Grid.insert` fonctionne sans erreur avec `alloc_hits=False`.
  * `Navigator.command()` garantit `|fwd| <= 1` et `|lat| <= 1` pour `pilotes`, `courbe` et `mpc`.

### Étape 2 — Fixes chirurgicaux Conduite, Route & Trafic (sans réécrire l'évitement)
> **État (vérifié le 2026-12-16)** : fait (`bfab593`, règle C `b973093`). Le trafic B/E/F/S/C est sorti dans `avoid.TrafficController`. Tests dans `test_nav_fixes.py`. Pas de trace de passage de `route_bench.py` / `traffic_bench.py`. Écart à trancher : un recul E en cours s'arrête dès que l'autre drone n'est plus vu (S, F et C continuent).

* **Fichiers touchés** : `pilots.py`, `motion.py`, `route.py`, `base.py`, `avoid.py`.
* **Modifications** :
  1. `Rapide.want` (`pilots.py:495-496`) : passer `L.P[L.k+1:]` à `motion.follow` (fin du demi-tour à `< 40 px`).
  2. `RoutePlanner.seen_ahead(path, pos=self.pos)` : mesurer directement devant `pos` et retirer `- sp` dans `Rapide`/`Porteur`.
  3. `route.py:439-441` : fallback `d_esc` sur les blocs voisins construits quand `not s_free.any()` ; `_simplify_safe` après `_safe_revert` (`route.py:757`).
  4. **4 fixes trafic dans `base.py` / `avoid.py`** (sans changer la logique validée) : `return` immédiat quand `_lane_decide` active S ; vérification de `out` et `target` contre `occ`/`room` en jonction T ; purge de `_yield`/`_jam` au repos (+ poursuite des états actifs si `others` vide) ; ne pas reset `_stuck` quand `Porteur` tourne sur place (`has_goal and u is None`).
* **Tests unitaires (`tests/agent_slam/test_nav_fixes.py`) + bancs** :
  * `Rapide.want` à 25 px du but avec `path[1]` derrière le drone → composante vitesse dirigée vers le but (pas de demi-tour).
  * `RoutePlanner` démarrant dans un bloc 96×96 entièrement étroit → cible dans le bloc voisin reste atteignable (`cost_to is not None`).
  * `_lane_decide` en jonction T (mur 20 px derrière `exit_`) → `out` reste en zone libre, et `_traffic` retourne la commande S dès le pas même (pas de déclenchement E/F simultané).
  * `Porteur` en rotation (`|v| < 0.3` avec route active) → `_stuck` conservé.
  * Non-régression : `perf/slam/route_bench.py` et `perf/slam/traffic_bench.py`.

### Étape 3 — Couverture native `cov_cls` propre + `IsolatedFilter` + `frontiers.py`
> **État (vérifié le 2026-12-16)** : fait (`162c7c9`). Tests dans `test_coverage_frontiers.py`. Soupçon à vérifier en partie réelle : `IsolatedFilter.promote` ne tourne qu'à `render_map()` (environ tous les 5 pas), donc `SEEN = 15` compte des rendus et non des pas, et la condition `COV_BODY & cov_t == t + 1` demande une insertion au pas même du rendu (§ 11).

* **Fichiers touchés** : `gridmap.py`, `submap.py`, `slam.py`, `slam_comm.py`, `isolated.py`, `frontiers.py`.
* **Modifications** :
  1. `gridmap.py:134-163` : pooling 2×2 OR exact sur bornes alignées (suppression de `cv2.resize`) ; `COV_BODY`/`COV_SEM`/`COV_LIDAR` dérivés uniquement sur `p_cov == True` (zéro fuite mur fin).
  2. `submap.py` + `slam_comm.py` : parité multiple de `COV_SCALE`, `cbox` explicite dans `"sub"`, `scan_t` séparé de `C_t`.
  3. `slam.py` : stocker `g_cbox` par sous-carte et reconstruire `cov_cls`/`cov_t` sur la **ROI invalidée** uniquement quand `C` bouge (ou `w == 0`).
  4. `isolated.py` + `frontiers.py` : aligner `CHECK = COV_SEM_R`, promouvoir `DOUBT -> WALL` via `cov_cls` dans `IsolatedFilter.apply()`, supprimer `doubts` ; passer `frontiers.py` en **4-connexité stricte** (plus de sondage 5×5) et ombres en **disque euclidien `R=30 px`** bloqué par `_mocc`.
* **Tests unitaires (`tests/agent_slam/test_coverage_frontiers.py`)** :
  * Scan face à un mur fin de 1 case (3 px) à 60 px → aucune case `COV_SEM` ni `COV_BODY` derrière le mur.
  * Déplacement d'une sous-carte de 60 px (fermeture de boucle simulée) → ancienne empreinte `cov_cls` totalement effacée, nouvelle empreinte exacte.
  * Obstacle isolé à 160 px (entre 140 et 185 px) couvert par `COV_SEM` → promu `WALL` en `<= SEEN` pas.
  * Frontière séparée d'une grande poche d'inconnu par un mur de 1 case (6 px) → taille de poche `pkt == 0` (zéro fuite topologique).

### Étape 4 — Socle comm unifié (`net.py`) + `openings` / `closed` / `home` / `zcell` + `SemanticMap` convergente
> **État (vérifié le 2026-12-16)** : fait (`7a9ff12`, `9641c20`, `9417655` pour `zcell`). `body.py` n'a plus de `if/elif` de dispatch (`_wire_net`). Tests dans `test_comm_convergence.py`. Écarts à la table du § 3.2 : le cerveau passe par le gestionnaire par défaut et non `subscribe(priority=3)` ; `Slam` ne s'abonne pas à `opening` ; `soupcons` sans `ttl` (levé à la lecture par `PROV_LIFE`) ; `epave` publie aussi les points de capsule et pas la coupure ; clé `porte` en px arrondis ; `sub` / `pose` gardent `scan_t` / `C_t` dans les données (plus une valeur « taille » inutile).

* **Fichiers touchés** : `net.py`, `body.py`, `slam_comm.py`, `world.py`, `semantic_comm.py`, `semantic.py`, `brains/enchere.py`.
* **Modifications** :
  1. `net.py` : ajouter `t` et `ttl` sur `Item`, compaction `purge(t)` avec émission systématique de `ranges` même si `sent == []` (anti-`STALL`), et `subscribe(prefix, handler, ready, priority)` avec file coalescée.
  2. Partager `("opening", gx, gy)` et découpler `("closed", gx, gy)` hors de `("cerveau", "offre")` (invalidation `t_open > t_closed` dans `120 px`).
  3. Partager `("home",)` (remplace la capture `t <= 15`) et rendre `world.rescue()` déterministe ; supprimer `world.lien`.
  4. Unifier les zones côté topo : supprimer `semantic.zone` (lire `zones.known(k)`) et `("in", kind, k0)` (remplacé par `("zcell", kind, bx, by)` cellules `24 px` `inside == True` + `n_out` dérivé de `COV_BODY`).
  5. Appliquer l'ordre total `(open_t, n_known, -origin, ver)` symétriquement dans `semantic_comm.py` et `semantic.py:_window()` (blocs candidats `db` non dilatés) + initialiser `sem.origin` dès `t = 0`.
* **Tests unitaires (`tests/agent_slam/test_comm_convergence.py`)** :
  * 2 instances `Net` déconnectées 500 pas avec offres expirées purgées + `closed` + `opening` → reconnexion en 1 paquet, `known` converge sans `STALL`, aucune offre expirée ne ressuscite, `closed` annulé par `opening` plus récent.
  * `SemanticMap` : un bloc reçu plus complet (`n=200`) n'est pas écrasé par un recalcul local partiel (`n=80`) ; une ouverture (`open_t=500`) bat l'ancien bloc (`open_t=0`) ; 1 000 allers-retours en NoComZone ne font pas croître le nombre de clés `zcell`.

### Étape 5 — Unification `zones.py` (élimination des zones orange en NoCom `M02`)
> **État (vérifié le 2026-12-16)** : fait, adapté (`d672382`, `afd805f`, `b3df750`, `9417655`, `88f7ab9`). Tests dans `test_zones.py`. Écarts voulus : `Suspect` en `NamedTuple` ; lobe `[-35, 240] × [-80, 80]` ; `NOCOM_CONFIRM = 400` ; branche `NOCOM_PRUD` gardée mais sautée pour une épave dans la zone connue (`w.inside`) ; `COV_BODY` sur les soupçons seulement. Pas fait : réduction à ~15 constantes (34 aujourd'hui) et retrait de `near_gate` (plus appelé) ; `F03` pas rejoué avec `zone_bench.py`.

* **Dépendances** : `COV_BODY` propre (Étape 3) et `("zcell", ...)` partagé (Étape 4).
* **Fichiers touchés** : `zones.py`, `world.py`, `body.py`, `perf/slam/zone_bench.py`.
* **Modifications** :
  1. Remplacer `near_gate` / `near_entry` par `NoComModel` (`porte` + `zcell` + lobe initial `[0, 160]×[-80, 80]`, `heading_into(..., lookahead=75 px)`).
  2. Typage `Suspect` et `Wreck` en `@dataclass` ; générer les capsules à la volée dans `_discs(t)` (jamais dans `self.wrecks`).
  3. Supprimer la branche `NOCOM_PRUD` dans `_discs` (zéro zone orange en NoComZone) et supprimer `zones.py:282` (`near_entry` qui effaçait les épaves).
  4. Unifier `ALIVE_NOGPS_R` dans `alive_ahead` (+ `self.neigh`), brancher `body_visited` (`COV_BODY` asymétrique : `since_t=0` pour `Suspect`, `since_t=w.t_first` pour `Wreck`), corriger l'hystérésis `30 / 25 px` dans `_wrecks`, réduire à ~15 constantes.
* **Tests unitaires (`tests/agent_slam/test_zones.py`) + bancs** :
  * 3 drones co-présents 100 pas dans une NoComZone `414×254` (avec arrêts de 30 pas) → **0 disque orange**.
  * Mort en KillZone avec glissade de 200 px → `len(wrecks) == 1`, capsule rouge générée, et une 2e mort distincte est bien confirmée par `_unexplained_mute`.
  * Zone NoGPS : drone vivant à 70 px du point devant un soupçon → soupçon levé (`alive_ahead == True`).
  * Épave immobile à 40 px devant une entrée NoCom → non supprimée, confirmée en rouge.
  * Validation simulateur : `perf/slam/zone_bench.py` + `swarm_bench.py` sur `MapMedium02` et `MapFinal_2025_26_03`.

### Étape 6 — Modèle Blessés unifié (`Present` / `Absent`)
> **Fait le 2026-12-16** (branche `claude/project-thread-4bpbao`, entièrement dans `main` via la fusion `fbd9bd6`, vérifié le 2026-12-16) ; écarts voulus et validation : `docs/BUGS_OUVERTS.md`, § 1 A bis.

* **Dépendances** : `net.py` (`t`, `subscribe`, Étape 4).
* **Fichiers touchés** : `tracks.py`, `world.py`, `body.py`, `handling.py`, `brains/enchere.py`.
* **Modifications** :
  1. Remplacer `("blesse", id)` (6 états) + `vides` + `_an` + `_saved` + `_free_pos` + `posed_at` par `("w_pres", tid)` (`it.t = t_seen`, `tag`) et `("w_abs", gx, gy, is_hard)` (`taken` / `empty_far` / `empty_site`).
  2. Dédoublonnage prioritaire `(not q.lost, q.t, q.n)` dans `tracks.py` ; retrait de la piste locale dès la saisie (plus d'attributs `held`/`saved`/`posed`) ; effacement par porteur restreint à `< 35 px` sur piste `lost`.
  3. Test de vide multi-rayons partagé (`lidar_sees_empty`) ; cache pur dans `world.wounded()` ; propagation unique `world.apply_absent(...)`.
* **Tests unitaires (`tests/agent_slam/test_wounded_model.py`)** :
  * 2 drones voient W en `P1` ; A saisit en NoComZone (`t=120`) et livre (`t=250`) ; reconnexion à `t=400` → 0 blessé fantôme chez A et B.
  * Relais complet : saisie en `P1` → pose en `P2` (`tag="relais"`) → reprise en `P2` par B → `P1` et `P2` vides, aucun état bloquant.
  * Blessé `mobile` : `Absent("empty_far")` ne l'efface **pas** ; `Absent("empty_site")` nettoie l'ancienne position.
  * Dédoublonnage `< 20 px` : une piste `lost` plus ancienne ne supprime jamais une piste active fraîche.

### Étape 7 — Frontière `Hand` / `Body` / `EnchereBrain` + `EndOfGameBudget` unique
* **État (2026-12-16, fini)** : première partie sur `c8q0i6` (fusionnée par `fbd9bd6`) : `brains/common.py`
  (`BrainBase` avec `suspend` / `on_hand_event`, `EndOfGameBudget` ticks + temps réel désactivable `SLAM_WALLTIME=1`,
  `StartSpread`) ; LOCK rendu au même pas sur `cut` / `failed` / fin de main ; témoin via `brain.suspend` ;
  `request_replan[_at]` (maintenant sur `Navigator`, plus d'écriture de `nav._last_plan` hors de `base.py`) ;
  `_home_spots` borné ; parking non bloquant et toujours dans la zone (BUGS_OUVERTS F) ; dépose qui change de face
  (BUGS_OUVERTS G) ; `Frame.in_return`, `Frame.wall_s`. Fin de l'étape (branche `claude/project-thread-zq93r2`) :
  - **`Hand` seul maître** (`handling.py`) : surveillance de l'approche (`line_clear`, `take_ok`, `CUT_N`, `PROG_T/D`,
    `NO_TAKE`, pris par un autre via `Hand.forget`), un seul délai par phase (`APPROACH_MAX = 200`, `TAKE_MAX = 160`),
    face et place de dépose (`_drop_point`, `_watch_drop`), **une seule règle de dépose bloquée** (`_ban_face` : place
    atteinte sans voir le centre, ou face poussée sans avancer ; mise de côté `DROP_BAN`, comptée, points de surface
    effacés seulement si l'on a poussé contre). `Body` ne lit ni n'écrit plus l'intérieur de `Hand`.
  - **`Hand.step(f, rescue, neigh) -> (cmd, events)`** : `grasped`, `no_post`, `cut`, `failed`, `saved`, `posed`,
    `drop_blocked`. `Body._on_hand` tient le journal et la mémoire partagée (Absent « taken » à la saisie), puis passe
    l'événement au cerveau.
  - **Livrer ou poser : choisi par le cerveau.** À `grasped` (et `no_post`), le cerveau donne l'ordre `body.deliver()`
    ou `body.drop_at(point, mur)` ; sans ordre, l'agent livre. `Body.plan_drop` est supprimé (les bancs `wall_bench` /
    `video --mur` passent par le cerveau). Une pose au mur sans poste ne republie plus un Absent « taken ».
  - **`brains/auction.py` (`AuctionBase`)** : toute mission est une tâche mise aux enchères. À vide :
    `generate_tasks` / `execute_task` ; blessé en main : `carry_tasks` (« d » livrer, « p » poser en relais) /
    `execute_carry`. Le socle porte l'enchère (offres, bail, rabais HOLD, ACT_WAIT, LOCK, canal radio). `EnchereBrain`
    n'y ajoute que ses tâches et ses offres ; il livre toujours (comportement inchangé). `SoloBrain` hérite de
    `BrainBase`. `essai.py` et `essaim.py` supprimés (accord d'Alexandre).
  - **`_saved_at_release`** : livré = à portée de la cible (comme avant) ou d'un point de surface du centre, ET aucun
    blessé libre *nouveau* vu à moins de 45 px de la charge. Écart voulu au plan (« et » sur les deux distances) :
    dans le doute on dit livré, car un faux « raté » remettrait au sol une piste fantôme ; un blessé déjà suivi là
    (muré dans le centre, F02) ne compte pas.
  - **`_on_target`** : ne masque plus que les rayons de mon blessé (les autres restent des obstacles).
  - **`DriveIn.load`** : `pilots.Load` posé à la saisie, passé au pilote porteur. Même cap qu'avant (`pivot_off` = le
    côté mesuré à la saisie) tant que `Porteur.AIM_PIVOT` est faux.
  - `Body.t` (pas courant, posé en tête de `sense`) remplace `hand._t` ; `Body.take(piste)` pour les cerveaux.
  - Tests : `test_hand_brain.py` (+6 : portage par défaut, relais choisi par un cerveau, lâché devant le centre → raté,
    `_on_target`, une règle de dépose bloquée, approche coupée). Validation M02 : `docs/BUGS_OUVERTS.md`, § 2 bis.
* **Dépendances** : modèle blessés (Étape 6) et `("home",)` / `("opening",)` (Étape 4).
* **Fichiers touchés** : `handling.py`, `body.py`, `base.py`, `drone.py`, `brains/common.py`, `brains/auction.py`, `brains/enchere.py`.
* **Modifications** :
  1. Rapatrier la supervision d'approche et de dépose (`line_clear`, `take_ok`, `_drop_point`, `DROP_STALL`, `_bad_drops`, `PROG_T/D`, `APPROACH_MAX = 200`, `_load`) dans `Hand`, qui retourne `(cmd, list[HandEvent])` ; corriger `_is_saved_at_release`, `_on_target` (masquer seulement `self.track`) et passer `DriveIn.load` depuis `base.py`.
  2. Créer `brains/common.py` (`BrainBase`, `StartSpread`, `EndOfGameBudget` combinant ticks max toujours actif + `elapsed_walltime` désactivable) et `brains/auction.py` (`AuctionBase` découplé d'`EssaimBrain`, `suspend()` pour `temoin`, `on_hand_event()` libérant immédiatement le `LOCK`).
  3. Ajouter `body.request_replan()` (fin des écritures directes sur `nav._last_plan`), borner `_home_spots()`, et garder le parking `"home"` non-bloquant (reprise immédiate sur nouvelle mission).
* **Tests unitaires (`tests/agent_slam/test_hand_brain.py`) + validation globale** :
  * Coupure d'approche `HandEvent("cut")` → `EnchereBrain` publie `None` avec `force=True` au même pas (libération immédiate du `LOCK`).
  * Lâcher accidentel à 60 px du centre avec blessé réapparaissant au sémantique → `HandEvent("failed")`, **pas** `saved`.
  * `EndOfGameBudget` : complémentarité exacte `must_go_home` / `fits_time`, test `use_walltime=False` (ticks seuls) vs `use_walltime=True` (déclenchement sur temps mur simulé).
  * Drone garé en `"home"` qui reçoit un nouveau `w_pres` ou `opening` → quitte immédiatement le parking.
  * Non-régression finale : `perf/slam/hand_bench.py` + `perf/slam/swarm_bench.py` sur `MapMedium02`, `MapFinal_2025_26_01..03` et `MapGrande01`.

---

## 11. Bilan au 2026-12-16 et reste à faire

Vérifié sur `main` @ `a9b7a90`, en relisant le code étape par étape. La branche de l'étape 6
(`claude/project-thread-4bpbao`) est entièrement dans `main` : aucun de ses commits ne manque. Tests
`tests/agent_slam` : **81/81**. `MapMedium02` (zones NO_COM, NO_GPS, KILL, `--brain enchere --walltime 100000
--steps 0`, sans shader ni GPU) rejoué à l'identique des chiffres de `docs/replays_2026-12-16_etapes6-7/` :
graine 7 **95,51** (6/6, dernier sauvetage 1246, arrêt au pas 1865), graine 11 **94,80** (6/6, dernier 1574, arrêt au
pas 2300). Les parties sont reproductibles.

| Étape | État | Reste |
|---|---|---|
| 1 Fondations | Fait | `PoseEKF` allégé (reporté exprès) ; cosmétique (`0.55` dans `avoid.py`, marges en `DRONE_R`) |
| 2 Conduite, route, trafic | Fait | Lancer `route_bench` / `traffic_bench` une fois ; trancher le recul E sans drone vu |
| 3 Couverture, frontières | Fait | Vérifier en partie réelle la promotion des doutes (soupçon, ci-dessous) |
| 4 Socle comm | Fait, quelques écarts à la table § 3.2 | Mineurs, ci-dessous |
| 5 Zones | Fait, adapté | Constantes (34 → ~15), `near_gate` mort, orange possible en zone connue non couverte (soupçon) |
| 6 Blessés Present / Absent | Fait | Rien dans le plan ; fantôme tant qu'un porteur est seul (limite radio) |
| 7 Hand / Body / Brain | **Fait** (voir l'état de l'étape 7) | Rien dans le plan |

*Mise à jour (2026-12-16, fin de journée) : l'étape 7 est finie (point 1 ci-dessous fait, `essai` / `essaim` retirés). Le
plan est donc fini ; reste le nettoyage des points 2 à 5.*

Le plan n'était donc **pas fini** : il restait le gros du point 1 de l'étape 7, puis du nettoyage. Ce qu'il faut faire,
dans l'ordre conseillé :

1. ~~**Étape 7, `Hand` propriétaire unique**~~ : **fait** (le choix `auction.py` : créé, à la demande d'Alexandre).
   - Déplacer de `body.py` vers `handling.py` : `line_clear`, `take_ok`, `CUT_N`, `PROG_T/PROG_D`, `NO_TAKE`,
     `APPROACH_T` (qui doit remplacer `APPROACH_MAX = 900` de `handling.py` : un seul délai par phase),
     `_drop_point`, `_drop_wait`, `DROP_STALL`, `_bad_drops`, `_drop_blocked`. Aujourd'hui `Body.act()`
     (`body.py` ~l. 340-400) écrit encore `h.target`, `h.stand` et lit `h.t0`.
   - `Hand.step(f, ...) -> (cmd, list[HandEvent])` à la place de la liste `Hand.events` que `Body` vide (seul
     `drop_blocked` y passe aujourd'hui) ; y mettre `grasped`, `saved`, `posed`, `cut`, `failed`.
   - `_is_saved_at_release` : aujourd'hui `fini` = « lâché à moins de 65/90 px de la cible » (`handling.py`
     ~l. 205-209). Ajouter : aucun blessé libre vu au sémantique à moins de 45 px de `load()`, et `load()` à
     moins de 50 px d'un point de `slam.rescue_pts`. Test du plan : lâcher à 60 px avec blessé revu → `failed`.
   - `_on_target` : ne plus faire `m |= tr.on_wounded` (masque tous les blessés suivis), seulement les rayons du
     blessé visé.
   - `DriveIn.load` : `pilots.py` sait s'en servir (`AIM_PIVOT`) mais `base.py` ne le passe pas (seulement
     `load_off`). Le passer depuis `Hand` via `nav.load`. Changement de conduite du porteur : à valider sur M02.
   - `brains/auction.py` (`AuctionBase`) : `EnchereBrain` hérite directement de `BrainBase`. Soit extraire les
     hooks d'enchère (`generate_tasks`, `execute_task`, `is_same_task`, `rekey_remote`, `lease_for`) pour les
     futurs cerveaux, soit acter que `BrainBase` suffit. **Choix à faire par Alexandre.**
2. **Doc et canaux (petits écarts de l'étape 4)** : à corriger ou à acter. `soupcons` avec `ttl` 600 ;
   `epave` publiée seule avec sa coupure (le receveur dessine la capsule) ; cerveau abonné par
   `subscribe(("cerveau",), priority=3)` ; retirer la valeur « taille » de `slam_comm.py` ; mettre à jour le format
   des clés en tête de `world.py`.
3. **Nettoyage du § 9** (sans risque, rien ne les lit) : `motion.SWEEP`, `posegraph.Node.bgps/bcmp`,
   `config.sem_core_margin_cells`, `predict.update_landmark/update_heading`, `hand.target_rel` (et son écriture
   dans `body._sense_wounded`), `zones.near_gate`. À garder : `isolated.segments` (secours quand il n'y a pas de
   scan). À décider : `handling._choose_side` + option `pick` (utilisée seulement par `hand_bench.py` et
   `video.py`), et `wallmap.py` / `wallmsg.py` / `handling_wall.py`.
4. **Constantes de `zones.py`** : 34 aujourd'hui, cible ~15 (au moins les trois `NOCOM_PRUD*` et les seuils
   `OBS` / `SEEN` redondants).
5. **Bancs non rejoués** : `route_bench.py`, `traffic_bench.py`, `zone_bench.py` sur `MapFinal_2025_26_03`,
   `MapBouchon01` après les étapes 6-7. Pas de multi-graines sur les grandes cartes.

Soupçons relevés en relisant, non prouvés en partie (à vérifier dans une boîte noire avant de corriger) :
- **Promotion des doutes lente** (`isolated.py`, certitude moyenne) : voir l'état de l'étape 3.
- **Orange en zone sans radio connue mais pas encore parcourue** (`zones.py:_discs`, certitude moyenne) :
  `w.inside` n'est vrai que dans le lobe (240 × 160) ou à moins de 30 px d'une cellule `zcell`. La zone de M02
  (414 × 254) dépasse le lobe, donc un collègue arrêté dans une partie jamais parcourue reprend la branche
  `NOCOM_PRUD`. Le test `test_zones.py` pré-remplit toute la zone et ne voit pas ce cas.
- **Recul E abandonné** quand l'autre drone sort de la vue (`avoid.TrafficController.step`, certitude haute sur
  le code, effet probablement faible).
- **Dernière rangée de couverture** perdue si la grille globale a un côté impair (`slam.py`, effet mineur).

Bugs de comportement encore ouverts (parties trop longues, témoin inutile) : `docs/BUGS_OUVERTS.md`, § 1 A et § 2.
