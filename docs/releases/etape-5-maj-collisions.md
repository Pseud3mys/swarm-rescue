## Étape 5 : mise à jour collisions (30 novembre - 1er décembre 2026)  ·  APRÈS

**Ce qui a été fait depuis l'étape 4** (71 commits, détail par thème dans `docs/HISTORIQUE.md`, analyse dans `git show f50a90f:docs/bilan_collisions_2026-12-01.md`) :
- **Évitement** : serrer à droite (les deux drones, tous rôles) comme réponse de base, place à rejoindre seulement si se croiser est impossible, taille réelle des drones, marges selon la vitesse, curseur de prudence ; un drone vivant n'est jamais un obstacle à attendre.
- **Contrôleur** : freinage par obstacle selon la distance d'arrêt, glissement le long de l'obstacle, murs longés non freinés, marge réelle dans un passage étroit, cap du porteur continu.
- **Routes** : voies de circulation à droite du milieu (aucune voie dans un passage d'un seul drone, qui faisait zigzaguer la route), grilles séparées pour le choix des tâches et le tracé.
- **Base** : **places de dépose** (plusieurs porteurs déposent en même temps, chacun à sa place le long des faces du centre vues par le capteur sémantique, réservées par radio), stationnement des drones dans la zone de retour, fin de partie.
- **Exploration** : frontières jugées sur la région inconnue derrière (le couloir étroit du haut de la carte 01, jamais exploré, l'est maintenant), cible au milieu de la frontière.
- **Zones** : zones sans radio partagées, plafond de drones, zones mortelles et orange corrigées (la zone rouge ne disparaît plus, plus de fausse zone).
- **Partage de carte** : deux bugs du protocole corrigés (pièce reçue hors séquence, lien qui clignote), test hors ligne `perf/gossip_offline.py`.
- **Outils** : score officiel et boîte noire dans les journaux, rejeu vidéo, journal des décisions de zones, tests hors ligne (`perf/brake_offline.py`, `perf/corridor_route.py`, `perf/gossip_offline.py`), arrêt automatique des parties.

**État de l'agent** : voir `src/swarm_rescue/solutions/swarm/MECANISMES.md` et le graphe `docs/agent_graph.html`. Mesures en simulation (une graine par carte, à comparer à l'étape 4) : carte de bouchon 14/14 sauvés avec 6 points de vie perdus (70 avec le code d'avant) ; F01 sans radio g11 79,8 à 82,8 (131 points de vie perdus avant, 26 à 49 après) ; F02 toutes zones g7 85,2 (60 avant, 5 après) ; F03 toutes zones g7 94,7 (56 avant, 9 après) ; M02 94,4 à 94,5 ; carte 01 sans zone g7 92,8 avec les 14 blessés, dont ceux du couloir du haut.
La série finale (nuit du 01/12 : M02, F01 / F02 / F03 aux graines de comparaison et à une graine nouvelle) est dans `debug_export/ref_apres_collision__final_2026-12-01`.

Commits : `git log --oneline etape-4-passages-zones-mortelles..etape-5-maj-collisions`. Avant : `etape-4-passages-zones-mortelles`.
