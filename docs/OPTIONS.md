# Options de l'agent

**À tenir à jour** quand on ajoute, retire ou change une option. Source : `src/swarm_rescue/solutions/swarm/config.py` (un commentaire par paramètre).
Contrôle : `python perf/options.py` (interrupteurs absents d'ici, valeurs fausses, options citées qui n'existent plus).
Essayer une valeur sans toucher au code : `python perf/record_debug.py ... --set option=valeur`.

Mis à jour le 2026-12-02. 241 paramètres, dont 12 interrupteurs vrai / faux. Les autres sont des réglages de valeur.

## 1. Interrupteurs

« Avis » : **Garder** (réglage utile), **Essai** (pas validé), **Retirer** (ne sert plus, à enlever du code).

### Répartition du travail

| Option | Valeur | Ce qu'elle active | Avis |
|---|---|---|---|
| `alloc_mode` | `"tasks"` | `"plan"` = plan d'équipe, gardé comme référence | Garder pour l'instant |
| `plan_wounded_first` | faux | (mode plan) blessés attribués avant les voies d'exploration | Essai |
| `nocom_cap` | 5 | plafond de drones par zone sans radio (0 = aucun) | Garder ; comptage à refaire avec les postes (paquet A) |
| `opp_cost` | faux | coût d'opportunité d'un blessé (retour à ma zone) | Essai : radio infinie, F02, 2 graines : -37 à -42 % d'exploration, débuts plus lents, fins plus rapides, un blessé jamais pris sur g11 ; correction proposée (`docs/paquet_A.md`, § 4.3) |
| `info_cost` | faux | préférence pour revenir à portée radio selon les cases non transmises | À refaire : seulement en zone sans radio (paquet A) |
| `leg_drop` | faux | dépose par tronçons à l'entrée d'un passage | À décider avec les postes |
| `search_idle` | faux | sans tâche, revoir les blocs vus il y a longtemps | Retirer quand le rôle « chercheur » existe |
| `unk_min_cells` | 0 | poche d'inconnu trop petite = pas de frontière | Retirer |
| `trail_gain` | 0 | une zone près des traces des autres vaut moins | Retirer (remplacé par la couverture supposée du paquet A) |
| `burgard_gain` | 0 | recouvrement avec les zones des autres explorateurs | Retirer (même remplacement) |

### Blessés et porteurs

| Option | Valeur | Ce qu'elle active | Avis |
|---|---|---|---|
| `wounded_cost` | 10 | (+ `wounded_avoid`) coût des routes autour des blessés libres ; 0 = désactivé | Essai : M02 g7 moins bien (95,41 → 94,72), d'autres graines à jouer |
| `wounded_shift` | vrai | explorateur bloqué par un blessé : il le pose à côté et continue (`shift_*`) | Essai : bon sur `MapBlesse01` (3 graines), jamais déclenché sur les grandes cartes jouées |
| `park_make_way` | vrai | les drones garés s'écartent devant les porteurs (tasks et plan) | Garder |
| `carrier_lanes` | faux | surcoût dans les passages qu'empruntent les porteurs | Retirer |

### Déplacement

| Option | Valeur | Ce qu'elle active | Avis |
|---|---|---|---|
| `prio_explore_first` | vrai | l'explorateur passe avant le va-chercher | Garder |
| `route_agent_cost` | faux | surcoût des autres drones dans le tracé des routes | Retirer (les routes se poursuivaient) |
| `route_avoid_radius` | 0 | limite le surcoût des autres drones aux drones proches | Retirer (0 = tous, jamais changé) |
| `inflate_cells_tight` | 0 | repli : gonflage des murs en cases quand le but est injoignable | Garder (réglage, pas une option désactivée) |

### Carte et pose

| Option | Valeur | Ce qu'elle active | Avis |
|---|---|---|---|
| `contested_k` / `contested_wall` | 2 / 8 | murs disputés : barrière pour les frontières ; `contested_k` 0 = désactivé | Garder |
| `contested_sure` / `contested_n` | 12 / 2 | mur certain chez 2 drones : toujours une barrière | Garder |
| `sm_enabled` | vrai | recalage scan → carte | Garder |
| `lm_use_with_gps` | faux | recalage sur les coins même avec GPS | Retirer (double comptage) |
| `map_margin_k` | 0 | marge des rayons libres selon l'erreur de pose | Retirer |

## 2. Codé en dur (options retirées le 2026-12-02)

Toujours actif, sans interrupteur. Mode tasks, M02 g7, 700 pas : identique au bit près après chaque étape.

- Zones : `kill_detect` (épaves → zones mortelles), `nocom_probe` (demi-tour sur une zone sans radio nouvelle).
- Déplacement : `carry_unblock` (le porteur bloqué dégage sa route), `anon_carrier_follow` (sans radio, le porteur le plus loin du centre suit l'autre ; rien à voir avec les anciens suiveurs), `yield_eta_tiebreak`, `traffic_rule` (chacun roule à droite).
- Pose et carte : `mask_own_carry`, `odo_th_coupling`.

Retiré du code, avec ce que ça activait :

- `semantic_cover` (couverture par rayons lidar) : le disque plein reste.
- `relay_hold`, `cut_penalty` (relais émergent, points d'articulation du réseau).
- `conn_tasks`, `conn_pref` (tâches de connectivité), `plan_relays` et les `relay_*` du plan (chaîne de relais), suiveurs (`follow_dist`, `pair_max`, `follow_replan`, mission `FOLLOW`), `standby_ring` (anneau) : essayés sans succès seuls.
- `wounded_lm_gap` et la classe de blessé « fixe ».

## 3. Réglages souvent touchés

| Réglage | Valeur | Rôle |
|---|---|---|
| `verify_bonus` / `verify_delay` / `verify_back` | 80 / 30 / 20 | vérifier un voisin tu : préférence, pas d'attente, recul du poste |
| `kill_radius` / `kill_confirm` | 75 / 40 | zone bloquée autour d'une épave ; pas d'observation avant de confirmer |
| `lease` / `claim_margin` | 10 / 40 | durée d'une réservation sans nouvelles ; écart à battre pour prendre une tâche |
| `prudence` | 0,5 | curseur global : 0 = rapide, 1 = prudent |
| `drop_half` / `drop_give_up` | 20 / 150 | place de dépose : demi-largeur libre exigée ; pas avant d'en changer |
| `drop_off` / `drop_gap` / `drop_reach` / `drop_wait` | 34 / 100 / 22 / 170 | géométrie des places de dépose |
| `unknown_cost` | 2,5 | coût de l'inconnu (sauf porteur : interdit, dernier repli seulement) |
| `frontier_wall_px` / `frontier_min_cells` | 16 / 3 | ce qui vaut la peine d'être exploré |
| Fusion des blessés (`world.ASSOC`, constante du code) | 30 px | moins de 30 px = le même blessé ; jamais au-delà de 45 px |

## 4. Réglages lus seulement par le mode plan

`switch_gain`, `comp_fresh`, `comp_link`, `max_lanes`, `lane_share`, `explore_switch_penalty`, `plan_wounded_first`, `claim_radius`, `claim_penalty`, `lane_region_bonus`, `lane_sticky_radius`, `lane_sticky_bonus`, `sticky_radius`, `sticky_gain`, `sticky_bonus`, `drop_offset`, `small_net`, `small_net_wounded_cost`, `topo_period`, `explore_take_dist`, `wounded_claim_time`.

Si le mode plan est retiré, ils partent avec `teamplan.py`, `brain_plan.py` et `missions.candidates`.

## 5. Variables d'environnement

| Variable | Défaut | Rôle |
|---|---|---|
| `SWARM_DEBUG` | 0 | `1` : fenêtre de debug Qt et trace debug_export/ (coupé par défaut pour la soumission) |
| `SWARM_MONITOR` | – | journal des missions |
