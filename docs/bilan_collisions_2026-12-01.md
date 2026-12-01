# Bilan du travail sur les collisions (30/11 10 h → 01/12 4 h)

Jalons git :
- `etape-4-passages-zones-mortelles` = `a08cfdb` (29/11, 21 h 40), le code de la nuit du 29/11 (AVANT) ;
- `etape-5-maj-collisions`, le code final de la mise à jour collisions (APRÈS) ; historique complet par étape et thème : `docs/HISTORIQUE.md`.

Entre les deux : 39 commits, `src/` +3 400 / −1 400 lignes, environ 70 paramètres ajoutés (une partie déjà retirée).

Résultats : `debug_export/ref_avant_collision__nuit_2026-11-29_finales` contre `debug_export/ref_apres_collision__nuit_2026-12-01`. Tableaux : `perf/compare_refs.py` et `perf/compare_deep.py`.

## 1. Ce qui a été ajouté et reste en place

**Outils**
- Score officiel et temps par pas dans les journaux.
- Boîte noire par drone et par pas (`--bb`), minutage en 14 sections, vidéo rejouée (`replay_bb`).
- Arrêt automatique d'une partie qui ne progresse plus.
- Analyses des chocs : `hits_context`, `collision_why`, `carrier_passage`, `compare_refs`, `compare_deep`.
- Graphe de l'agent.
- Carte de bouchon `MapBouchon01` : deux couloirs de 88 px, l'un en créneaux sans GPS, l'autre sans radio ; 14 blessés, 2 000 pas.

**Structure**
- `brain.py` découpé par sujet : monde, tâches, zones, mouvement, évitement, plan, débogage.
- Passage de relais entre porteurs retiré.

**Contrôleur** (`controller.py`)
- Freinage rayon par rayon vers chaque obstacle vu au lidar, selon la distance d'arrêt (τv + v²/2a). Il remplace la répulsion et le garde-fou fixe.
- Glissement le long de l'obstacle quand le freinage enlève presque toute la vitesse voulue.
- Point visé proportionnel à la vitesse prévue.
- Porteur : cap qui suit la marche en continu, déplacement surtout dans l'axe du blessé (~60°, seulement quand le cap est proche).

**Évitement** (`brain_avoid.py`)
- Prévision : son chemin restant, à sa vitesse normale.
- En face, ou un plus prioritaire qui me rattrape : les deux serrent à droite.
- Place à rejoindre seulement si se croiser est impossible (largeur lue sur la carte des murs), ou dans la file de dépose (`drop_queue_place`, par défaut).
- De côté : le moins prioritaire ralentit.
- Drone garé ou immobile sur mon chemin : contourné par la droite.
- File : régulateur de distance, seulement derrière un drone qui va dans mon sens.
- Priorités : porteur > dépose > retour de fin de partie > explorateur > va-chercher > relais.
- Taille réelle du drone : rayon 14 px.
- Curseur global `prudence`.

**Routes** (`pathing.py`)
- Voies tirées de la géométrie seule : ligne à droite du milieu dans chaque couloir, arêtes orientées.
- Simplification Douglas-Peucker.
- Diffusion de la partie de route encore à venir.
- Deux grilles : celle du choix des tâches compte le coût des autres drones, celle du tracé de route ne le compte pas.

**Exploration**
- Frontières : on ignore les bandes d'inconnu collées aux murs, on vise le centre.
- Zones sans radio partagées (`zones.py`) : portes regroupées, drones comptés, plafond de 5, surcoût.

**Zones mortelles**
- Elles ne peuvent que rétrécir, et seulement par le passage d'un drone vivant.
- Couloirs sûrs continus.
- Aucune frontière à explorer dedans ; un drone qui s'y retrouve en sort par sa trace.
- Les zones orange (épave possible) sont levées par une preuve de vie ou par une porte sans radio connue.

**Carte topologique unifiée** : une seule carte par drone (`topo.py`).

**Base**
- Places des drones garés choisies d'avance, hors des axes d'arrivée des porteurs.
- Places synchronisées par radio entre drones.
- En fin de partie, la place reste dans la zone de retour.
- Durée du retour calculée sur une grille de distances.

**Suivi des drones sans radio**
- 3 à 4 fois plus rapide.
- Suivi précis (par défaut depuis le 01/12) : direction prise au lidar, filtre plus doux.

**Désactivés mais encore dans le code** (à supprimer ou à réessayer) :
- `carrier_lanes` / `_lane_cost` ;
- `semantic_cover` ;
- `info_cost`, `opp_cost`, `leg_drop` ;
- `search_idle` ;
- `route_agent_cost` pour le tracé de route.

**Patchs encore actifs, dont l'utilité n'est pas remesurée depuis le serrage à droite** :
- `carry_unblock` ;
- `anon_carrier_follow` ;
- `prio_stuck_*` ;
- `yield_hold` ;
- `yield_eta_*`.

## 2. Où le temps a été perdu

Heures des commits (30/11 → 01/12).

| Phase | Heures | Durée | Bilan |
|---|---|---|---|
| Outils (score, boîte noire, découpage, minutage) | 10 h 30 → 12 h 20 | ~2 h | Utile, c'est ce qui a permis tout le diagnostic. |
| Évitement v3 « on cède en allant à une place », puis rustines | 12 h 47 → 18 h 05 | ~5 h, 7 commits | Presque tout retiré le 01/12 à 2 h 47 (`0f6ef70`). |
| Départage sans radio (4 variantes) | 17 h 08 → 18 h 40 | ~1 h 30 | Les 4 variantes retirées. Une série perdue (`v3n` : 161 pv). |
| Quatre changements dans un seul commit, puis série complète | 18 h 14 → 20 h 32 | ~2 h | Régression : changements de cible ×2, exploration d'îlots. Deux retours en arrière. |
| Série « lot final » | 18 h 05 → 18 h 40 | ~40 min | Arrêtée (blocages sans radio, routes instables). Pas une référence. |
| Analyse avant / après, déblocage des porteurs A–D | 20 h 32 → 00 h 27 | ~4 h | Analyse utile. Rustines A–D en partie retirées. |
| Carte de bouchon, puis serrage à droite comme base | 00 h → 03 h 51 | ~4 h | La convergence : 14/14, 6 à 13 pv au lieu de 70 pour l'ancien code. |

### Les causes, par ordre de coût

1. **Une hypothèse de départ jamais confrontée à l'ancien code.**
   - Le principe de la v3 : « un seul cède et va attendre à une place ». L'ancien code se croisait en serrant à droite localement, sans attendre.
   - Le 30/11 à 20 h 25, la mesure était déjà là : les drones étaient « rangés » (arrêtés à une place) 13,4 % du temps, contre 0 % avant.
   - Pourtant l'ancien code n'a été rejoué sur une carte ciblée qu'à 1 h 40. Une heure après, le serrage à droite devenait la réponse de base.
   - Environ 12 h passées à corriger le « qui cède et où » au lieu de remettre en cause le « céder ».
2. **Chercher une règle asymétrique à un problème symétrique.**
   - Sans radio, deux drones sans identité voient la même chose. Tous les départages (« celui qui va en haut à droite cède », « par les positions », détection de boucles) ont échoué ou ajouté des chocs.
   - La réponse symétrique (les deux serrent à droite) règle le problème sans départage.
3. **Plusieurs changements testés ensemble sur de grandes parties.**
   - Le 30/11 à 18 h 40 sont partis ensemble : couverture sémantique, détection de boucles, routes stables (`route_agent_cost` et `carrier_lanes` coupés) et topologie.
   - Il a fallu ~2 h d'analyse pour attribuer la régression : îlots revisités d'un côté, cibles d'exploration ×2 de l'autre.
4. **Une boucle de test trop lente.**
   - Chaque essai sur les grandes cartes durait 25 à 55 min, trois à la fois. Il y a eu trois séries complètes, dont une arrêtée.
   - La carte de bouchon (8 min, rejouable au pas près) n'est arrivée qu'à minuit. C'est elle qui a fait avancer vite : une cause visible dans les journaux en quelques minutes, une correction, un test.
5. **Des rustines empilées au lieu d'une règle.**
   - Corrections A–D, attentes bornées, `prio_stuck`, `yield_hold`, détection de boucles, plusieurs `anon_*`. Chacune répondait à un symptôme vu sur une partie.
   - Une partie a été retirée en bloc avec le code mort. D'autres restent actives sans mesure récente (liste au § 1).
6. **Un capteur non mesuré avant de régler ce qui en dépend.**
   - Le suivi des drones sans radio avait une erreur de vitesse p90 de 4 px/pas, autant que la vitesse d'un drone. Il avait aussi un biais radial de +6 px.
   - Les départages sans radio et la file de porteurs ont été réglés par-dessus. La mesure hors ligne a pris 15 min (le 01/12 à 3 h 45).
7. **Des pistes gardées trop longtemps.**
   - `carrier_lanes` et `route_agent_cost` (routes qui se poursuivaient) : ~6 h actives.
   - `semantic_cover` (îlots jamais couverts) : ~1 h 40, mais repéré seulement par une série complète.
   - L'évitement v3 : ~12 h.

Ce qui a bien marché :
- les journaux et la boîte noire, avec des outils d'analyse ciblés : `collision_why`, des traces rejouées d'une fonction sur une fenêtre de pas ;
- comparer à l'ancien code sur la même carte ;
- la carte de test ciblée ;
- retirer franchement le code mort une fois la nouvelle règle validée.

## 3. À retenir pour la suite

- Une nouvelle mécanique se teste d'abord sur une carte ciblée courte, **contre l'ancien code**. On ne lance la série complète qu'après.
- Un seul changement de comportement par essai, ou une option pour le comparer.
- Mesurer le capteur, ou l'entrée de la décision, avant de régler la décision.
- Chercher une règle générale (symétrique si le problème l'est) avant d'ajouter un cas particulier.
- Revoir régulièrement les rustines encore actives (§ 1) : les mesurer, sinon les retirer.
