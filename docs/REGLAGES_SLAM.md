# Réglages de `agent_slam` : variables d'environnement et interrupteurs

Relevé du 2026-12-24 sur `main` (a4336d0) (code lu : `grep environ src/swarm_rescue/solutions/agent_slam`). Une variable se donne devant
la commande : `SLAM_PAIR=0 python perf/slam/swarm_bench.py ...`. **Le défaut est ce qui joue au concours** (`my_drone_eval.py` joue `agent_slam` depuis le 24/12). Les ~140 champs numériques de `Params` (`config.py`) se lisent
dans leurs commentaires de ligne ; il n'y en a pas de tableau.

La fusion des blessés n'a plus de variable : la v2 (`wfusion.py`, `docs/FUSION_BLESSES.md`) est le seul comportement.

## Variables `SLAM_*`

| Variable | Défaut | Rôle | Code |
|---|---|---|---|
| `SLAM_BRAIN` | `enchere` | cerveau : `enchere` (production) ou `solo` (bancs à un drone) | `drone.py`, `brains/__init__.py` |
| `SLAM_CTL` | `pilotes` | contrôleur de conduite : `pilotes` (production), `courbe`, `mpc`, `ancien` (bancs). Attention : `Navigator()` instancié à la main a `ancien` par défaut | `body.py`, `base.py` |
| `SLAM_PILOT` | vide | impose un pilote sans blessé (bancs et vidéos) | `base.py`, `pilots.py` |
| `SLAM_WALLTIME` | selon `MyDroneEval` | temps réel de la carte compté dans le retour à la base ; `0` le coupe (plusieurs parties en parallèle) ; `swarm_bench.py` : sans `--walltime`, aucune limite | `brains/common.py`, `drone.py` |
| `SLAM_PAIR` | `1` | portage à deux (`pair.py`) : une aide au repos pousse le blessé d'un porteur ; `0` le coupe (il demande `SLAM_CARRY_SIDE=auto`) | `config.py` |
| `SLAM_CARRY_SIDE` | `auto` | côté du blessé porté : `auto`, `devant`, `derriere` (bancs) | `config.py`, `carry_side.py` |
| `SLAM_FLIP_WIDTH`, `_LEN`, `_CROWD_R`, `_CROWD`, `_RELAX`, `_AT` | `70`, `100`, `80`, `1`, `350`, `0` | bascule en marche remorque -> poussée (largeur de couloir, route droite devant, drones autour, route restante) | `config.py` |
| `SLAM_GRASP_ALIGN` | `0.2` rad | la pince ne se ferme que nez face au blessé | `handling.py` |
| `SLAM_DRONES` | `2` | suivi des drones v2 (`tracks.py`, Kalman) ; autre valeur : ancien suivi | `tracks.py` |
| `SLAM_ZDIFF` | `1` | zones mortelles et sans radio diffusées en « goutte d'eau » (`diffuse.py`) ; `0` : disques | `diffuse.py` |
| `SLAM_NOCOM_PIX` | `1` | `zones.py` lit la forme diffusée de la zone sans radio (et non les lobes) ; `0` : lobes | `diffuse.py` |
| `SLAM_AVOID` | `1` | glisser à droite devant un drone (`avoid.give_way`) ; `0` : coupé | `base.py` |
| `SLAM_FILE` | `1` | file d'attente `Q` derrière un drone lent ; `0` : coupée | `base.py` |
| `SLAM_GW_CARRIED` | `1` | `give_way` voit aussi les blessés portés | `base.py` |
| `SLAM_STOP_MEM` | `300` | pas : un drone arrêté depuis plus que ça n'est plus une tête de file | `avoid.py` |
| `SLAM_BEHIND_D` | `12` | px : distance minimale derrière un drone avant de le dépasser | `avoid.py` |
| `SLAM_LEAD_V` | `0.3` | px/pas : vitesse de tête, porteur coincé qui tourne (0,8 essayé) | `avoid.py` |
| `SLAM_GW_NARROW` | `0` | **essai** : pas de dépassement dans un passage à un drone | `avoid.py` |
| `PILOT_DBG` | coupé | trace du pilote tous les 10 pas (sans préfixe `SLAM_`) | `base.py` |
| `SWARM_DEBUG`, `SWARM_RESCUE_ALLOW_TRUE_STATE` | `0` | réservés à l'agent `swarm` et aux bancs (`swarm_bench.py` les fixe) | `solutions/drone.py` |

Retirées : `SLAM_FUSION` (fusion v2 seule, 18/12), `SLAM_GAP`, `SLAM_GAP_MIN`, `SLAM_JAM_F` (règles de bouchon B, E, F, S, C
supprimées, `CHANGELOG.md`).

## Interrupteurs dans le code (pas de variable)

| Interrupteur | Défaut | Ce qui est éteint | Où |
|---|---|---|---|
| `Body.read_walls` | `False` | lecteur de messages muraux (`wallmap.py`, `wallmsg.py`, `handling_wall.py`), actif seulement dans les bancs | `body.py` |
| `Params.use_graph` | `True` | `False` = étape 1 du SLAM (sans graphe de poses), gardée pour comparer | `config.py` |
| `Params.global_insert` | `False` | carte globale tenue à chaque scan (sinon rendue à la demande) | `config.py` |
| `Params.xreg_per_step` | `0` | recalage croisé entre drones (`SlamComm.cross_register`) : appelé seulement par `perf/slam/multi_bench.py` | `config.py` |
| `Params.xd_on` | `True` | `False` = sans GPS, plus de recalage de ma pose sur la carte des autres (`SlamComm.cross_link`) | `config.py` |
| `Navigator.fast` | `False` | pilote `sprint` (jamais mis à `True` en production) | `base.py` |

À chaque ajout d'un interrupteur : une ligne ici, et une ligne dans `CHANGELOG.md`.
