# Réglages de `agent_slam` : variables d'environnement et interrupteurs

Relevé du 2026-12-18 sur `main` (code lu : `grep environ src/swarm_rescue/solutions/agent_slam`). Une variable se donne devant
la commande : `SLAM_GAP=1 python perf/slam/swarm_bench.py ...`. **Le défaut est ce qui joue au concours** (avec ce que
`my_drone_eval.py` branche, voir `docs/README.md`). Les ~140 champs numériques de `Params` (`config.py`) se lisent
dans leurs commentaires de ligne ; il n'y en a pas de tableau.

La fusion des blessés n'a plus de variable : la v2 (`wfusion.py`, `docs/FUSION_BLESSES.md`) est le seul comportement.

## Variables `SLAM_*`

| Variable | Défaut | Rôle | Code |
|---|---|---|---|
| `SLAM_BRAIN` | `enchere` | cerveau : `enchere` (production) ou `solo` (bancs à un drone) | `drone.py`, `brains/__init__.py` |
| `SLAM_CTL` | `pilotes` | contrôleur de conduite : `pilotes` (production), `courbe`, `mpc`, `ancien` (bancs). Attention : `Navigator()` instancié à la main a `ancien` par défaut | `body.py`, `base.py` |
| `SLAM_PILOT` | vide | impose un pilote sans blessé (`rapide` par défaut, `sprint` jamais choisi sinon ; bancs et vidéos) | `base.py`, `pilots.py` |
| `SLAM_WALLTIME` | coupé | toute valeur non vide et non `0` : le temps réel de la carte est compté dans le retour à la base. Les bancs mettent `--walltime 100000` pour l'éteindre | `brains/common.py` |
| `SLAM_ZDIFF` | `1` | zones mortelles et sans radio diffusées en « goutte d'eau » (`diffuse.py`) ; `0` : ancien tracé | `diffuse.py` |
| `SLAM_NOCOM_PIX` | `1` | `zones.py` lit la forme diffusée de la zone sans radio (et non les lobes) ; `0` : lobes | `diffuse.py`, `body.py` |
| `SLAM_AVOID` | `1` | glisser à droite devant un drone (`avoid.give_way`) ; `0` : coupé | `base.py` |
| `SLAM_FILE` | `1` | file d'attente `Q` derrière un drone lent ; `0` : coupée | `base.py` |
| `SLAM_GW_CARRIED` | `1` | `give_way` voit aussi les blessés portés ; `0` : non | `base.py` |
| `SLAM_JAM_F` | `1` | règle F (bouchon : un des deux drones se dégage) ; `0` : coupée | `avoid.py` |
| `SLAM_GAP` | `0` | `1` rallume les anciennes règles de trafic B, E, S, C (~235 lignes de `avoid.py`) | `base.py`, `avoid.py` |
| `SLAM_GAP_MIN` | `0` | avec `SLAM_GAP=1` : seulement avec au moins N autres drones à moins de 100 px | `base.py` |
| `SLAM_GW_NARROW` | `0` | **essai** : pas de dépassement dans un passage à un drone | `avoid.py` |
| `SLAM_BEHIND_D` | `0` | **essai** (12 px testés) : distance minimale derrière un drone avant de dépasser | `avoid.py` |
| `SLAM_LEAD_V` | `0.3` | **essai** (0,8 testé) : vitesse de tête, porteur coincé qui tourne | `avoid.py` |
| `PILOT_DBG` | coupé | trace du pilote tous les 10 pas (sans préfixe `SLAM_`) | `base.py` |
| `SWARM_DEBUG`, `SWARM_RESCUE_ALLOW_TRUE_STATE` | `0` | réservés à l'agent `swarm` et aux bancs (`swarm_bench.py` les fixe) | `solutions/drone.py` |

## Interrupteurs dans le code (pas de variable)

| Interrupteur | Défaut | Ce qui est éteint | Où |
|---|---|---|---|
| `Body.read_walls` | `False` | lecteur de messages muraux (`wallmap.py`, `wallmsg.py`, `handling_wall.py`, ~490 lignes), actif seulement dans les bancs | `body.py:88` |
| `Params.use_graph` | `True` | `False` = étape 1 du SLAM (sans graphe de poses), gardée pour comparer | `config.py:147` |
| `Params.global_insert` | `False` | carte globale tenue à chaque scan (sinon rendue à la demande) | `config.py:150` |
| `Params.xreg_per_step` | `0` | recalage croisé entre drones (`SlamComm.cross_register`) : appelé seulement par `perf/slam/multi_bench.py` | `config.py:102` |
| `Navigator.fast` | `False` | pilote `sprint` (jamais mis à `True` en production) | `base.py` |

À chaque ajout d'un interrupteur : une ligne ici, et une ligne dans `CHANGELOG.md`.
