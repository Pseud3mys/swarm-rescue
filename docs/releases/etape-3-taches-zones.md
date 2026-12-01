## Étape 3 : mode tâches, suivi des drones, premières zones (23-24 novembre 2026)

**Ce qui a été fait depuis l'étape 2** (24 commits) :
- **Allocation** : enchères, puis **tâches à un seul élu** (identité stable, règle d'arbitrage unique, consensus sans replanification, engagement sur la tâche, zone atteinte écartée, stationnement à la base) ; points d'articulation du réseau radio.
- **Perception** : **suivi des drones voisins** par le capteur sémantique et le lidar, évitement sans radio.
- **Zones** : détection des **zones sans radio** (demi-tour, points d'entrée et de sortie orientés, voisins tus = suspects diffusés, tâche de vérification) et des **zones mortelles** (une épave vue = un mort, prudence immédiate, ralentissement réactif).
- **Estimation** : incertitude honnête (recalage sur la carte des autres drones, plancher de 4 px).
- **Outils** : mesure de performances, diagnostic des décisions, captures de cartes, carte mieux recalée.
- Hors agent : TP GraphSLAM (TD SLAM).

**État de l'agent à la fin de l'étape** : mode « tâches » par défaut, sans plan global : chaque drone choisit sa tâche (blessé, zone à explorer, vérification) et la réserve par radio ; les zones sans radio et mortelles sont détectées et partagées.

Commits : `git log --oneline etape-2-estimation-blesses-mobiles..etape-3-taches-zones`. Historique par thème : `docs/HISTORIQUE.md`.
