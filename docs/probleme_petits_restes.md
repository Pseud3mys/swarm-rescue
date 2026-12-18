# Problème : le drone repart explorer pour presque rien après la dépose

État au 2026-12-08 : **analysé, pas corrigé**. Carte `MapIntermediate01`, 1 drone.

## Ce qu'on voit

Le comportement voulu est celui de la graine 2 : le drone explore les recoins en passant, dépose le blessé, se gare et
ne repart plus. Les autres graines repartent en exploration.

| Partie | Dépose | Garé pour de bon | Sorties après dépose | Exploration finale |
|---|---|---|---|---|
| sans zones, 0 | 767 | 964 | 1 | 97,8 % |
| sans zones, 1 | 778 | 2189 | 1, puis 4 sursauts | 98,3 % |
| **sans zones, 2** | 825 | **871** | **0** | 97,1 % |
| sans zones, 3 | 826 | 1035 | 1 | 98,3 % |
| sans zones, 4 | 795 | 1012 | 1 | 98,0 % |
| sans GPS, 0 | 780 | 1008 | 1 | 99,1 % |
| sans GPS, 1 | 793 | 959 | 1 | 98,6 % |
| **sans GPS, 2** | 768 | **807** | **0** | 97,0 % |
| sans GPS, 3 | 764 | 941 | 1 | 99,5 % |
| sans GPS, 4 | 798 | 995 | 1 | 98,5 % |

Les rôles se suivent ainsi : `EXPLORE` > `GOTO_WOUNDED` > `CARRY` > `EXPLORE` (en trop) > `IDLE` > `RETURN`.
Avec la graine 2, le second `EXPLORE` n'existe pas.

## Problème 1 : un coin de mur pris pour un possible blessé

- Cible : coin bas droit, vers (372, -222).
- Il ne reste là **aucune zone inconnue utile**.
- La frontière vient de la règle des « amas suspects » (`pathing.frontiers`) : un petit tas isolé de cases « mur », de
  la taille d'un blessé, devient une frontière tant qu'aucun drone ne s'en est approché.
- Ici le tas fait **2 ou 3 cases**, en (388, -246), soit l'angle même de la carte.
- La graine 2 n'a pas ce tas : la frontière disparaît dès la première passe.
- Vérifié en rejouant les graines 0 et 2 sans zones.

La frontière existe dès la première passe. Le drone ne la prend pas, trouve le blessé, puis y retourne après la dépose.
En route elle disparaît et il fait demi-tour.

## Problème 2 : l'ombre du bord gauche du centre de secours

- Cibles : vers (196, 186) à (196, 218).
- Quelques cases inconnues restent au bord du centre, que le lidar ne traverse pas. Elles passent la règle « au moins
  3 cases à plus de 16 px d'un mur ».
- Effet : des aller-retours entre cette cible et le coin, et sur la graine 1 un sursaut tous les 410 pas environ.
- Le contenu de la frontière est vérifié ; la cause de l'ombre est supposée.

L'utilisateur signale la même chose sur les ombres de certaines autres pièces (pas mesuré).

## Pourquoi le corriger quand même

- Sur `MapIntermediate01`, c'est **accepté pour le score** : la vitesse se calcule au pas du dernier blessé déposé
  (`gui_sr.py`, `_full_rescue_timestep`) et la partie va jusqu'à sa limite même si tout le monde est garé.
- Ce serait **quand même plus efficace** de finir ces restes en passant.
- Ailleurs, des **zones d'ombre oubliées font parfois perdre des points**. Observé par l'utilisateur, pas encore mesuré :
  - F02 : un blessé loupé ;
  - F03 : beaucoup de petites pièces gardent de fines lignes d'ombre.

Notes liées, déjà écrites (elles ne prouvent pas que l'ombre en soit la cause) :
- `docs/comparaison.md`, § 4 : le dernier blessé est découvert plus tard que dans le modèle (F02 +1300 pas,
  F03 +530) ; « c'est la fin de l'exploration qui traîne » ;
- `docs/ESSAIM_ETAT.md`, § 5, piste 4 « Pièces oubliées » (vu dans le modèle sur F01, à vérifier sur l'agent) ;
- `docs/ESSAIM_ETAT.md`, § 5, piste 10 : F02 graine 11, un blessé **connu** jamais repris (autre problème a priori : option
  `opp_cost`, près d'un drone mort ; cause non établie) ;
- `src/swarm_rescue/solutions/swarm/MECANISMES.md`, « Frontières : région qui vaut d'être explorée » : la règle qui
  décide quels restes comptent.

## Attention avant de corriger

- Sur cette carte, ces sorties **ne coûtent rien au score** : le sauvetage est déjà fait et le drone rentre à temps.
- Elles **rapportent même de l'exploration**. Sans elles (graine 2), on est à 97,0 et 97,1 %, juste au-dessus du seuil
  des 97 % qui conditionne la vitesse (environ 7 points).
- Corriger seul ces sorties peut donc faire baisser le score. Il faut traiter en même temps la règle des 200 px : le
  lidar voit à 300 px, le score ne compte qu'à 200 px du trajet (question à poser aux organisateurs).
- **Le risque ne vient que de la règle des 200 px.** Avec une règle qui compterait la vue du lidar (300 px, arrêtée
  par les murs), les deux parties de la graine 2 sont à **100 %** (calculé sur la vraie trajectoire et les vrais murs).
  Si les organisateurs changent la règle ainsi, ces sorties peuvent être supprimées sans risque.
- Avec 10 drones, ces sorties occupent des drones garés (effet non mesuré).

## Pistes à étudier (rien de décidé)

- Amas suspects : ignorer ceux qui touchent un mur ou un angle connu.
- Amas et ombres : les régler en passant, quand le drone est proche, plutôt qu'en fin de partie.
- Ombres : ne pas compter l'inconnu collé au centre de secours.

## Revoir les parties

- Vidéos, journaux et boîtes noires : `debug_export/intermediaire1_explo_2026-12-08/`
- Trous au sens du score : `python perf/explo_trous.py MapIntermediate01 "debug_export/intermediaire1_explo_2026-12-08/bb_*.npz"`
- Scores officiels : `perf/COMPETITION.md`
