## Étape 2 : estimation de position, blessés mobiles, v6.0.0 (16-23 octobre 2026)

**Ce qui a été fait depuis l'étape 1** (13 commits) :
- **Estimation** : fusion de la carte et des amers avec covariance, correction du filtre de position (EKF) et recalage sur amers ; un blessé immobile sert d'amer.
- **Blessés** : gestion des blessés mobiles et de leur suppression, classification (fixe / mobile).
- **Missions** : modification de l'attribution, correction de l'attribution excessive de relais, hystérésis.
- **Livraison** : version `v6.0.0`, compatibilité du lanceur.

**État de l'agent à la fin de l'étape** : la position estimée est fiable même sans GPS grâce aux amers et à la carte partagée ; les blessés mobiles sont suivis ; le plan d'équipe global attribue encore les missions.

Commits : `git log --oneline etape-1-navigation-planification..etape-2-estimation-blesses-mobiles`. Historique par thème : `docs/HISTORIQUE.md`.
