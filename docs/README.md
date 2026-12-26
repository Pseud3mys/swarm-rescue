# Essaim de sauvetage : point d'entrée du projet

Revu le 2026-12-18. Le `README.md` de la racine est la documentation du simulateur (dépôt d'origine, en anglais :
règles, capteurs, API, calcul du score). **Cette page dit où est quoi dans notre travail** : deux agents, des modèles, des
outils, et quelles docs lire dans quel ordre.

## 1. Le but

10 drones sauvent des blessés sur une carte inconnue (lidar, capteur sémantique, radio à 250 px, zones sans radio, sans GPS ou
mortelles). Score officiel sur 100 : 50 × part des blessés sauvés, 20 × exploration, 20 × santé des drones rentrés dans la
zone de retour, 10 × vitesse (seulement si tout est sauvé et l'exploration dépasse 97 %). Limite de temps réel : 0,2 s par pas.
Ordres de grandeur des points (ce que pèche un choc, un blessé oublié, un drone hors de la zone de retour) : [`ESSAIM_ETAT.md`](ESSAIM_ETAT.md), § 1.

## 2. Quel agent, quel modèle : la carte des familles

| Nom dans la doc | Où | Ce que c'est | Statut |
|---|---|---|---|
| **agent `agent_slam`** | `src/swarm_rescue/solutions/agent_slam/` | agent réécrit : SLAM à graphe de poses (carte 3 px), carte sémantique, route en deux passes, pilotes rapides, trafic, enchères, zones diffusées, fiche par drone, fusion des blessés v2, portage à deux, parking, retour de fin de partie. Lancé par `my_drone_eval.py` (`SlamDrone`, `agent_slam/drone.py`) et par `perf/slam/swarm_bench.py` | **agent soumis depuis le 2026-12-24** ; en développement actif |
| **agent `swarm`**, « l'ancien essaim », « agent réel » dans les vieilles notes | `src/swarm_rescue/solutions/swarm/` + `solutions/drone.py` (`SwarmDrone`) | premier agent, complet. Série de référence : `a846c3b`, 02/12. Pour le resoumettre : `MyDroneEval` hérite de `SwarmDrone` (`my_drone_eval.py`) | **gelé, à garder** : repli et référence de comparaison (demande d'Alexandre, 24/12) |
| **modèle réel** (et V0 à V8) | `perf/modele/`, `perf/modele_ref.py` | simulation hors simulateur : trajectoires parfaites, mêmes portées de capteurs, radio 250, carte inconnue. Sert à tester des règles de coordination en une minute | instrument de mesure (stable : V8) |
| **modèle oracle** | `perf/reference.py` (`borne`) | tout connu au pas 0, allers-retours parfaits : le plus vite possible | instrument de mesure |
| **agent oracle** | `perf/oracle_run.py` | l'agent `swarm` avec carte et blessés injectés, radio infinie | instrument de mesure |

> **Seul l'agent qui joue le concours compte.** Les modèles et les oracles trouvent ce qui pèche ; les optimiser pour eux-mêmes ne
> rapporte aucun point. Les quatre façons de jouer une carte (modèle ou agent, oracle ou réel) et ce que mesure chaque écart :
> [`ESSAIM_ETAT.md`](ESSAIM_ETAT.md), § 1.

### Où en est `agent_slam` contre `swarm` (score officiel, moyenne de graines)

| Carte | `swarm` (`e9db78b`, 04/12, une graine) | `agent_slam` main du 24/12 (graines 1 à 3, toutes zones, code corrigé) | Maximum théorique |
|---|---:|---:|---:|
| M02 | 95,08 | 95,28 | 96,32 |
| F01 | 93,68 (sans radio seule, g11) | 95,34 | 96,48 |
| F02 | 85,22 (g7) | 85,35 | 85,50 |
| F03 | 94,68 (sans GPS seul, g7) | 95,37 | 96,85 |

Les deux colonnes ne jouent pas les mêmes zones ni les mêmes graines pour F01 et F03 : lecture indicative. Détail et suite des
chiffres : [`eval_main_2026-12-24/RAPPORT.md`](eval_main_2026-12-24/RAPPORT.md) (relayé par le fil d'évaluation, ne pas y toucher à la main),
[`eval_main_2026-12-20/RAPPORT.md`](eval_main_2026-12-20/RAPPORT.md).

Historique des mesures d'`agent_slam` : [`serie_f314194_2026-12-14.md`](serie_f314194_2026-12-14.md), `replays_2026-12-16/`, [`FUSION_BLESSES.md`](FUSION_BLESSES.md). L'évaluation complète de l'ancien agent (scores par carte,
boîtes noires, vidéos, script qui la rejoue) : [`agent_essaim/README.md`](agent_essaim/README.md) et
[`agent_essaim/baseline_stable_swarm_e9db78b_2026-12-04/`](agent_essaim/baseline_stable_swarm_e9db78b_2026-12-04/COMPARAISON_challenge.md)
(comparaison avec les autres équipes du challenge et avec le maximum possible).

## 3. Par où commencer

| Je veux... | Lire |
|---|---|
| comprendre `agent_slam` (architecture, pourquoi) | [`agent_slam/README.md`](../src/swarm_rescue/solutions/agent_slam/README.md) : conception, §§ 5 à 10 par mécanisme, § 12 état des étapes (daté du 10/12, voir son bandeau) |
| ce qui reste à faire sur `agent_slam` | [`BUGS_OUVERTS.md`](BUGS_OUVERTS.md) (comportement), [`AUDIT_UNIFICATION_AGENT_SLAM.md`](AUDIT_UNIFICATION_AGENT_SLAM.md) § 11 (plan d'unification, terminé) |
| régler `agent_slam` (variables `SLAM_*`) | [`REGLAGES_SLAM.md`](REGLAGES_SLAM.md) |
| lancer une partie, voir la vidéo de debug, lire la boîte noire, trouver le script utile | [`OUTILS.md`](OUTILS.md) |
| comparer des réglages sur beaucoup de graines, sans affichage | [`BANC_RAPIDE.md`](BANC_RAPIDE.md) |
| voir le code d'`agent_slam` en graphe (une fonction = un nœud, quatre flux) | [`carte_agent/LISEZMOI.md`](carte_agent/LISEZMOI.md) (`graphe_agent.html` à ouvrir dans un navigateur) |
| la fin de partie (retour à temps, limite de pas et temps réel), le parking | [`fin_de_partie.md`](fin_de_partie.md), [`parking.md`](parking.md) |
| comprendre l'ancien agent `swarm` | `solutions/swarm/README.md` (architecture), `MECANISMES.md` (règles à la main), `ZONES.md`, [`OPTIONS.md`](OPTIONS.md) |
| l'état du travail sur l'ancien agent, pistes ouvertes, nommage modèle / oracle | [`ESSAIM_ETAT.md`](ESSAIM_ETAT.md) |
| comparer à l'ancien agent | [`agent_essaim/README.md`](agent_essaim/README.md), [`comparaison.md`](comparaison.md), [`serie_e9db78b_2026-12-04.md`](serie_e9db78b_2026-12-04.md) |
| la radio du simulateur | [`radio.md`](radio.md) (piège : l'ordre des appels dans un pas) |
| voir le code en graphe, savoir qui appelle quoi | `codegraph/README.md`, `python -m codegraph.query overview` (voir [`OUTILS.md`](OUTILS.md), § 3) |
| ce qui a changé | [`../CHANGELOG.md`](../CHANGELOG.md) (peu complet : préférer `git log`) |

## 4. Carte des documents

Statut : **à jour** (à tenir), **daté** (vrai à sa date, pas tenu), **archive** (ne plus s'y fier, gardé pour l'histoire).

### `agent_slam`
| Document | Contenu | Statut |
|---|---|---|
| `solutions/agent_slam/README.md` | conception par mécanisme, portage à deux (§ 8) | daté (10/12, mis à jour pour le portage) ; §§ 5-8 fiables, §§ 9.2, 10.4, 12 périmés (bandeaux) |
| `solutions/agent_slam/PLAN_CERVEAU.md` | plan du cerveau d'essaim, étapes 0 à 8 | archive (fait) |
| `solutions/agent_slam/PLAN_NUIT.md` | plan de codage de la base (10/12) | archive |
| `docs/AUDIT_UNIFICATION_AGENT_SLAM.md` | spécification cible + bilan § 11 | daté (16/12) ; plan terminé ; des noms cités n'ont jamais existé (`WoundedRegistry`, `HandEvent`) |
| `docs/BUGS_OUVERTS.md` | bugs ouverts, chantiers | **à tenir** |
| `docs/FUSION_BLESSES.md` | fusion des blessés v2 (par défaut depuis le 18/12) | **à jour** |
| `docs/arrivee_base.md` | départ de la dépose au centre, angle du blessé tenu | à jour |
| `docs/preference_direction.md` | préférence de direction par drone en exploration : essayée, sans effet mesuré, retirée le 26/12 | archive (en pause) |
| `docs/routes_base.md`, `docs/parking.md`, `docs/fin_de_partie.md` | routes annoncées, parking « aimants », retour de fin de partie | à jour |
| `docs/carte_agent/` | graphe de l'agent généré (sous-systèmes, 664 fonctions) ; se refait par `sh docs/carte_agent/outil/generer.sh` | à tenir à la main (`outil/desc.py`) |
| `docs/eval_main_2026-12-20/`, `docs/eval_main_2026-12-24/`, `docs/recap_2026-12-20/` | évaluations de `main` (rapports, parties, vidéos), récapitulatif de la session du 20/12 | datés (par série) |
| `docs/REGLAGES_SLAM.md`, `docs/OUTILS.md` | variables, interrupteurs, outils | **à jour, à tenir** |
| `perf/slam/RESULTATS.md` | bilan chiffré de chaque étape et essais ratés | daté |
| `docs/serie_f314194_2026-12-14.md`, `docs/replays_*/` (dont `replays_2026-12-17_fusion/README.md`) | séries de validation, boîtes noires, vidéos | datés (par série) |

### Ancien agent `swarm`, modèles
| Document | Contenu | Statut |
|---|---|---|
| `docs/ESSAIM_ETAT.md` | état, nommage modèle / agent, pistes ouvertes (ancien point d'entrée) | **daté (07/12)** : toujours juste pour `swarm` et les modèles |
| `solutions/swarm/README.md`, `MECANISMES.md`, `ZONES.md`, `docs/OPTIONS.md` | architecture et règles de l'ancien agent | à jour (gelé) |
| `docs/comparaison.md`, `docs/serie_e9db78b_2026-12-04.md`, `docs/agent_essaim/` | référence stable de `swarm` | référence |
| `perf/modele/ETAT.md`, `perf/README.md`, `perf/COMPETITION.md`, `perf/portage2/` | modèle, outils, autres équipes, portage à deux | à jour |
| `docs/paquet_A.md`, `com_postes.md`, `com_sans_radio.md`, `probleme_petits_restes.md` | propositions et problèmes de l'ancien agent, jamais codés pour la plupart | archive (bandeaux) |
| `docs/HISTORIQUE.md`, `docs/releases/` | étapes 1 à 5 (tags git) | archive |
| `docs/SHADER_CONFIG.md`, `docs/radio.md` | simulateur | stable |

## 5. Tenir la doc à jour

Un changement dans `agent_slam` : une ligne dans `CHANGELOG.md` ; un interrupteur ou une variable ajoutée ou retirée :
`REGLAGES_SLAM.md` ; un bug résolu ou trouvé : `BUGS_OUVERTS.md` ; une série de parties : un dossier `docs/replays_<date>/` avec
un `README.md` et une ligne dans le tableau du § 2. Un changement dans `swarm` : voir `ESSAIM_ETAT.md`, § 7. Après tout cela :
`python -m codegraph.build` puis `python -m codegraph.query check` (références mortes, docs orphelines).
