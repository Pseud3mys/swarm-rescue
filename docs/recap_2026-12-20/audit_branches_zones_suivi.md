# Audit : Zones spéciales, suivi/fusion des cibles et branches distantes non fusionnées

*Fiche issue du sous-agent d'audit du 2026-12-20. Base de référence : `origin/main` @ `d7483a5` (portage à deux `SLAM_PAIR` actif par défaut, règles de bouchon B/E/F/S/C retirées). Retour au [récapitulatif général](README.md).*

> **Filiation clé** : les trois branches cibles/zones forment une chaîne linéaire stricte :
> `fhmam7` ⊂ `8mdqmp` ⊂ `bc19dz`
> (`bc19dz` contient 100 % des commits de `fhmam7` et `8mdqmp`, plus 26 commits récents jusqu'au 20/12 et un merge de `main` à `29d4dd7`).

---

## 1. Synthèse comparative : `swarm/` vs `agent_slam` (`main`) vs branches non fusionnées

| Sujet | Ancien agent `swarm/` | `agent_slam` (`origin/main`) | Branches non fusionnées (`bc19dz` = superset `fhmam7`+`8mdqmp` ; + `wty3ak`) |
|---|---|---|---|
| **Modèle NoComZone** | `swarm/zones.py` + `brain_zones.py` : passages orientés (`gate_mem`), liens entrée↔sortie, région bulle+couloir (`nocom_room`). **Compte les drones dedans/en route (`count_drones`) et plafonne (`nocom_cap=5`).** | `zones.py` (`NoComModel`) + `diffuse.py` (`ZoneField.nocom`, actif par défaut) : **forme en pixels 6 px** par flood-fill depuis `zcell` (24 px) + lobes derrière passages, coupée aux murs, `gate_cut` et `COV_BODY`. **Pas de `nocom_cap` ni de comptage d'entrants.** | Identique à `main`. |
| **Découverte / rebond NoCom** | `_probe` en 2 phases : `"out"` **puis `"tell"`** (retour vers la base si personne à portée radio). | `nocom_bounce` : demi-tour 45 px sur entrée inconnue, attend 5 pas après retour radio. **Pas de phase `"tell"` vers la base.** Sortie `_leave_nocom` si IDLE sans radio. | Identique à `main`. |
| **Soupçons / Oranges (KillZone)** | Coupure radio < 200 px (`_watch_silences`) → disque provisoire + **tâche explicite de vérification `("v", o)`** ; ralentissement `_unclaimed`. | `zones.py` V1 : soupçon radio < 200 px hors `nocom.heading_into`, levé par nouvelle, `alive_ahead`, `COV_BODY`, entrée NoCom ou épave confirmée. Épave possible → orange si alerte + `PRUD_MIN` (3 pas) ou immobile hors NoCom (`NOCOM_PRUD=20`). **Pas de ralentissement spécifique devant un orange.** | **`bc19dz`** (`zones.py` V2, `SLAM_CIBLES=2` coupé par défaut) : `cibles.VieDrones` (glissade `0.95^k` ou arrêt), **orange « muet inexpliqué »** (`MUTE_ORANGE=1` après 25 pas), **ralentissement devant les oranges** (`base.py: orange_cap`, `SLAM_ORANGE_SLOW=1`, V_MAX → 3 px/pas sur 120 px). Partage radio des oranges coupé (`SLAM_SHARE_ORANGE=0`, régression sur `MapKill04`). |
| **Confirmation Rouge (KillZone)** | Épave immobile `kill_confirm` pas rattachée au muet ; masque goutte d'eau `kill_mask` rogné par traces sûres. | V1 : avec radio fraîche `OBS_SEEN=6` dans bulle ou `KILL_CONFIRM=40`/`OBS_KILL=15` si muet atteignable ; en NoCom régime lent `NOCOM_CONFIRM=400`/`NOCOM_OBS_CONFIRM=160`. | **`bc19dz`** (`SLAM_CIBLES=2`) : rouge sur glissade (`50` obs) ou immobilité + ancre `8 px` (`45` obs sans radio, `40` avec radio+muet) + **battement de vie** (`body.py: _beat_step`, `BEAT_ALL=1`, décalage de 22 px toutes les 25 pas). |
| **Témoin d'épave / coupure** | S'arrête sur place dès 20 pas ; vérificateur dédié sur soupçon. | `zones._watch` : attend 60 px **derrière** la coupure (risque de traverser la KillZone, vu sur M02 g11). | **`bc19dz` (`d1f0d0f`)** : attend **de son propre côté** de la bulle ; se range à droite (`WATCH_SIDE=45 px`). |
| **Suivi des drones** | `swarm/tracker.py` : fusionne rayons sémantiques (35 px) + gisement lidar, filtre α-β. | `tracks.py` V1 pour drones : **1 détection par rayon sémantique** (2 à 6 rayons/drone → doublons 22,6 %, sauts 15 px), filtre α-β fixe. | **`8mdqmp` & `bc19dz` (`tracks.py` V2, `SLAM_DRONES=2` actif par défaut)** : `drone_objects()` regroupe les rayons par drone (`SAME_HIT=23`, split `OBJ_MAX=28`), impacts lidar hors murs, `center_from_face`, **affectation globale Mahalanobis** + **Kalman 4D `(x, y, vx, vy)`**. Façade `cibles.py`. |
| **Suivi & fusion des blessés** | `swarm/perception.py` + `fusion.py` : Kalman 2D, fusion multi-drones par somme d'informations, pierre tombale `TAKEN`. | `tracks.py` + `wfusion.py` V2 + `world.py` (P3 `Present`/`Absent`) : centre de face hors murs, Mahalanobis, test de vitesse réversible, porte dynamique mobile (`MERGE_MAX=100`). **Plus avancé que `swarm/`.** | **`bc19dz` (`34734f5`)** : fix `world.py` (un relais `drone` en retard n'écrase plus une position plus récente).<br>**`wty3ak` (`8842218`)** : `wfusion.GHOST_MOB_MARGIN = 6.0` px pour couloirs étroits de 45 px (F01 g11). |

### Ce qui existe encore dans `swarm/` et manque dans `agent_slam` (`main`)
1. Regroupement des rayons sémantiques sur les drones (corrigé beaucoup mieux par `SLAM_DRONES=2` sur `8mdqmp`/`bc19dz`).
2. Comptage et plafonnement des drones en `NoComZone` (`count_drones` + `nocom_cap`).
3. Phase `"tell"` du rebond `NoCom` (revenir vers la base si personne à portée radio).
4. Tâche explicite de vérification d'un soupçon (`("v", o)`).
5. Ralentissement devant une zone orange (réintroduit dans `bc19dz` via `orange_cap`).

---

## 2. Inventaire des 10 branches distantes non fusionnées dans `origin/main`

| Branche | Commits vs `main` | Contenu & résultats clés | Statut |
|---|---:|---|---|
| **`origin/claude/project-thread-mkf67m`** | 1 (`e1489d8`) | Fix `perf/slam/bb.py` : relit les lignes `dr` à 8 champs (sinon `resume`/`chocs`/`video` plantent sur `main`). | **À fusionner immédiatement (P0)** |
| **`origin/claude/project-thread-8mdqmp`** | 23 (`fhmam7` + 5) | Introduit **Suivi drones V2 (`126f217`, `SLAM_DRONES=2`)** : sur M02 g11 hors ligne, doublons **22,6 % → 0,9 %**, changements de cible **12 % → 0,15 %**, saut p90 **15,5 → 2,1 px**, erreur p90 **18,4 → 8,0 px**. Englobée par `bc19dz`. | **Cherry-pick `126f217` (P1)** |
| **`origin/claude/project-thread-bc19dz`** | 49 (superset `fhmam7`+`8mdqmp` + 26) | Zones V2 (`SLAM_CIBLES=2` coupé par défaut), `orange_cap` (`SLAM_ORANGE_SLOW=1`), `MUTE_ORANGE=1`, témoin du bon côté (`d1f0d0f`), fix `world.py` (`34734f5`), battement de vie (`BEAT_ALL=1`), fix `bb.py`. Attention : contient ~23 Mo de `.mp4`/`.bb.jsonl.gz` dans `docs/replays_2026-12-18_cibles/`. | **Cherry-pick sélectif (P1/P2)** — ne pas merger en bloc |
| **`origin/claude/project-thread-fhmam7`** | 18 | Phase initiale `cibles.py` + `MapKill04` (`90,03` vs `88,43`, 3 morts vs 4). Englobée par `8mdqmp`/`bc19dz`. | **Englobée** |
| **`origin/claude/project-thread-wty3ak`** | 7 | Ancien parking (supplanté par `parking.py`), **mais** contient `wfusion.GHOST_MOB_MARGIN = 6.0` (`8842218`, évite fantôme 3400 pas sur F01 g11) + `door_push` / `HOME_QUEUE = 250`. | **Cherry-pick `GHOST_MOB_MARGIN` (P1)** |
| **`origin/claude/project-thread-cpaqiu`** | 1 (`ab0e6f1`) | Blessés connus dans la route (`SLAM_SOFT`), règle porteur prioritaire dans `avoid.py` (code `avoid.py` obsolète depuis `1c7d8da`). | **Basse priorité / à ne pas merger tel quel** |
| **`origin/claude/project-thread-6dvmx6`** | 3 | Essai d'intégration avec `cpaqiu` : régression mesurée (M02 `92,99` vs `94,34`, F01 `92,30` vs `93,68`) + ~100 Mo de replays. | **Abandonnée** |
| **`origin/claude/project-thread-9qtetq`** | 2 | Docs (`OUTILS.md`, `REGLAGES_SLAM.md`) + mise à jour massive `codegraph/` (+27k/-12k lignes générées). Aucun code agent. | **À trier (doc seule)** |
| **`origin/claude/project-thread-c8q0i6`** | 1 | 3 lignes de doc historique dans `AUDIT_UNIFICATION_AGENT_SLAM.md`. | **Obsolète** |
| **`origin/graphe-agent`** | 104 | Historique séparé basé sur l'ancien agent `swarm/` (sans ancêtre commun). | **Obsolète** |

---

## 3. Recommandations concrètes (contexte : 1 type de zone max par carte finale)

1. **Priorité 1 (sûr, gain immédiat)** :
   - Cherry-pick `e1489d8` (`mkf67m`) : fix `perf/slam/bb.py` (ne pas appliquer aussi `4f43373`).
   - Cherry-pick `34734f5` (`bc19dz`) : fix `world.py` (relais `drone` en retard).
   - Cherry-pick `GHOST_MOB_MARGIN = 6.0` (`8842218` sur `wty3ak`) : mobiles dans couloirs étroits.
2. **Priorité 2 (fort gain transversal)** :
   - Extraire **Suivi des drones V2** (`126f217` sur `8mdqmp`/`bc19dz` : `tracks.py`, `test_drones_v2.py`, `perf/slam/banc_drones/`). Bénéficie à l'évitement, au parking aimants, au portage à deux et à la détection d'épaves V1.
3. **Priorité 3 (éléments ciblés Zones V2 utiles même sans superposition NoCom + KillZone)** :
   - Prendre : témoin du bon côté (`d1f0d0f`), ralentissement devant les oranges (`orange_cap`), orange « muet inexpliqué » (`MUTE_ORANGE`, jamais rouge), et fix `249e1a8` (`SEEN_ALIVE_LIFTS=0`).
   - **Ne pas activer par défaut** : la chaîne complète `SLAM_CIBLES=2` + `RED_BY_STILL` + `BEAT_ALL=1` (pensée pour `NoCom + KillZone` superposées ; risque de faux rouges en `NoCom` seule sur F01, et **incompatibilité identifiée** entre `_beat_step` et `pair.helping` qui n'existait pas encore dans `bc19dz`).
   - **Ne pas merger** les binaires `.mp4`/`.bb.jsonl.gz` (23 Mo) de `bc19dz`.
   - *Conflits vérifiés* : un merge direct de `bc19dz` ne touche en conflit que 3 fichiers (`avoid.py`, `base.py`, `test_nav_fixes.py`, dus au retrait de B/E/F/S/C sur `main`).
