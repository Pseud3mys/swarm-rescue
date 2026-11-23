# Mécanismes codés « à la main » (règles spéciales au-dessus des algorithmes de base)

> Vérifié contre le CODE le 2026-11-23 (noms de fonctions, paramètres de `config.py`, seuils en dur). La documentation
> est dispersée (`README.md` de ce dossier, `perf/README.md`, docstrings) et le `README.md` peut avoir des sections en
> retard (résultats chiffrés, réglages) : en cas de doute, le code et `config.py` font foi. Mettre à jour ce fichier
> quand on ajoute / retire une règle spéciale.

Inventaire pour explorer le code vite et savoir où regarder quand un comportement surprend. Algorithmes de base :
EKF (`estimator.py`), recalage scan → carte (`scanmatch.py`), grille log-odds (`perception.py`, `gridmap.py`),
gossip (`comms.py`), Dijkstra / frontières (`pathing.py`), topologie (`topo.py`), allocation d'équipe (`teamplan.py`),
suivi de route (`controller.py`). Tout ce qui suit est une règle ajoutée par-dessus, avec des seuils réglés à la main.

Colonne « piste » : ce qui pourrait la remplacer par un mécanisme général (voir `perf/README.md` pour mesurer).
Diagnostic des décisions : `python perf/trace_replans.py --steps 600 --quiet` (raisons des replans, conflits,
cohérence des plans entre drones, voies en double, sauvetages).

## Coordination entre drones (qui fait quoi)

| Mécanisme | Où | Ce qu'il fait | Piste |
|---|---|---|---|
| Doublons sur un blessé / un meneur suivi | `brain._resolve_conflicts` | le plus proche à vol d'oiseau (puis plus petit id) garde la tâche, SAUF si mon plan d'équipe me la donne face à un drone de mon réseau (exception : un mur faussait la distance) | enchères sur le chemin restant (essai CBAA du 2026-11-23 : pas de gain mesuré, retiré ; les plans divergents sont la vraie cause) |
| Voies d'exploration « réservées » | `brain._refresh_explore` (`claim_penalty` si une frontière est à < `frontier_spacing` de la cible d'un autre meneur) | pénalité **symétrique** : deux meneurs sur la même voie la quittent ensemble puis reviennent | enchères au niveau du plan (essai direct : conflits x4, sauvetages retardés) |
| Frontières d'autres réseaux | `teamplan._frontier_points` (`claim_penalty`, `claim_radius`) | surcoût des frontières visées par des drones hors de mon réseau | annuaire des tâches (réservations à bail) |
| Hystérésis de voie / binôme / tâche | `teamplan.plan` (`lane_sticky_*`, `sticky_gain/bonus`, `keep` des voies), `brain._refresh_explore` (`switch_gain`) | garder sa tâche si l'autre n'est pas nettement meilleure | normal dans une enchère (marge du tenant) |
| Réseau connexe deviné | `network.py`, `teamplan.component` (`comp_fresh` 30 pas, `comp_link` 240 px) | équipe du plan = états reçus récents + liens entendus / prévus par la distance | mesuré faux dans 2/3 des plans ; appartenance par accusés de réception |
| Plan d'équipe recalculé par chaque drone | `brain._replan` → `teamplan.plan` | même algorithme sur des vues différentes → 13-17 % de rôles divergents | plan = proposition de postes + enchères |
| Réserve pour blessés, drone posté à la base | `teamplan.plan` (`reserve_w`, `n_base`, `team_min_for_base`) | un nouveau blessé change le budget de rôles → redistribution (`wounded-change`) | allocation incrémentale |
| Petit réseau | `teamplan.plan` (`small_net`, `small_net_wounded_cost`) | isolé / binôme : pas de dépose, réserve seulement pour un blessé proche | |
| Explorateur prioritaire sur relais | `teamplan.plan` (`relay_budget`) | les relais ne sont pris que parmi les non-explorateurs | |
| Suiveur | `teamplan.plan` étape 4, `brain._refresh_follow`, `_no_follow` | drone libre le plus proche du meneur ; un autre suiveur plus proche → je laisse 60 pas | |
| Meneur attend son suiveur | `brain._control` | ralentit si le suiveur décroche (radio) | |
| Priorité de passage | `brain._yield_dir`, `_prio` | porteur > receveur > va-chercher > explorateur/suiveur > relais, puis id ; on s'écarte de la route annoncée d'un plus prioritaire ; attente bornée | |

| Allocation par enchères (option `alloc_mode = "bids"`, défaut `"plan"`) | `brain._choose_slot`, `_bid`, `_resolve_conflicts` (étape de consensus), `teamplan.plan` (`my_costs`, `leader_of`, `cut`) | le plan PROPOSE les créneaux ; chacun enchérit avec son coût de chemin ; tenu par un autre (bail `lease`) = à battre de `claim_margin` ; battu = replan immédiat | état 2026-11-23 : exploration grande carte 87 → 97 %, mais conflits / allers-retours x3 : `_refresh_explore` déplace les cibles hors enchères (à faire passer par l'enchère) |
| Point d'articulation du réseau radio | `network.articulation_points`, `teamplan.component` (liens `heard` des états < `lease` pas), `cut_penalty` | (mode enchères) un drone dont le départ coupe le réseau paie un surcoût pour partir au-delà de `comp_link` : relais émergent | |

## Blessés

| Mécanisme | Où | Ce qu'il fait |
|---|---|---|
| Meneur qui prend un blessé proche | `brain._take_nearby_wounded` (`explore_take_dist`) | évite qu'il explore l'ombre lidar du blessé en gênant celui qui vient le chercher |
| Dépose devant la porte | `teamplan.drop_task`, `_drop_point`, `_at_door` | un meneur qui quitte une pièce finie y dépose d'abord le blessé, un autre le ramène |
| Passage de relais (handoff) | `brain._handoff_logic` (`handoff_*`) | **désactivé** (`handoff_enabled = False`) : donneur et receveur se bloquaient |
| Tourner autour du porteur | `brain._control` | blessé caché derrière le porteur (sémantique arrêtée au 1er drone) : orbite à ~50 px |
| Approche finale | `brain._approach` | droit dessus, rayons vers lui ignorés (répulsion), vitesse jamais nulle |
| Saisie ratée, cible vide | `brain._control` | on réessaie ; arrivé sans rien voir 25 pas → oubli + bannissement 600 pas ; injoignable → bannissement 300 pas |
| Dépose au centre de secours | `brain._control` | pince fermée, blessé tourné VERS le centre, on fonce à vue ; collé longtemps sans sauvetage → rotation sur place (le blessé balaie le centre) |
| Cap du porteur | `brain._control` | blessé DERRIÈRE dans le sens de la marche, DEVANT à l'approche du centre ; rotation bornée |
| Verdict de dépose | `brain.step` (`drop_check_steps`) | sauvé jusqu'à preuve du contraire ; revu → non sauvé |
| Contrôle négatif (blessé parti) | `brain._check_vanished` | tous les rayons passent plus loin que lui + rien vu → 4 constats → retiré |
| Doublons à la saisie | `brain` (saisie) | blessés connus à < 80 px non vus = doublons du blessé saisi |
| Classe fixe / mobile, pierres tombales | `world.motion_class`, `world.mark_gone` | mobile dès 20 px ; « pris » masque les pistes des autres |
| Blessé fixe = amer sans GPS | `brain._wounded_landmarks` | recalage EKF sur un blessé immobile |

## Déplacement

| Mécanisme | Où | Ce qu'il fait |
|---|---|---|
| Répulsion lidar, plafond de vitesse par dégagement, freinage | `controller._repulsion`, `_clearance_cap`, `command` | évitement local |
| Coût de proximité des murs, gonflage, repli serré | `pathing.PlanGrid` (`wall_cost_cells`, `inflate_cells*`), `brain._replan` (`inflates`) | rester au milieu des couloirs ; gonflage réduit si injoignable ; plus de marge en portant |
| Coût autour des autres drones | `pathing.extra_cost_from_agents` | routes annoncées des autres pénalisées |
| Blocage → manœuvre de dégagement | `brain._control`, `_start_recovery` | presque immobile 60 pas → recul à l'opposé de l'obstacle, ±40° alterné |
| Route bloquée | `brain._route_blocked` | les 150 px suivants traversent un mur connu → replan |
| Retour en fin de partie | `brain._time_to_go_home` (`home_window`, `home_margin`) | rentrer quand le temps restant ≈ trajet + marge |
| Amas suspects | `pathing.frontiers` (`blob_*`), `brain._mark_near` | petit tas « mur » de la taille d'un blessé = frontière tant qu'aucun drone n'est passé près |

## Estimation et carte

| Mécanisme | Où | Ce qu'il fait |
|---|---|---|
| Choc en rotation, odomètre seul en portant | `estimator.predict` (`rot_shock_deg`, `rot_model_sigma_carry`) | le modèle de commande ne vaut plus |
| Rotation subie en contact | `estimator.predict` (`rot_drift_*`, `contact_range`) | cumul de la rotation ignorée, réinjectée au-delà de 5° ; piste : état de perturbation ω_ext |
| Choix des références de recalage | `brain.step`, `scanmatch.py`, `landmarks.py` | pose sur les murs des AUTRES ; cap sur ma carte seulement si très incertain ; coins « essaim moins moi » |
| Règles anti-effacement de murs | `perception.ScanIntegrator` | marge / sin(incidence), cellules certaines, rayons fiables, impacts lointains poids 1, corps mobiles masqués |
| Intégration conditionnée au mouvement | `brain._moved_since_scan` | 6 px / 4° / au plus tard 10 pas |
| Impacts fantômes des blessés | `brain._clear_phantoms` | effacer de ma couche les impacts gravés avant reconnaissance |
