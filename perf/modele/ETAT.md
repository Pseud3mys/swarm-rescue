# Modèle de référence : où on en est

Note de travail, complétée à chaque commit. Lancement : `python perf/modele_ref.py compare|cherche|video|log` (aide : `-h`).

## En place
- Modèle hors simulateur découpé dans `perf/modele/` : monde, partie, transport, exploration, prediction, navette,
  decision, dessin, cli, reglages.
- Réglages communs aux 4 cartes : `debug_export/reference/ref_reglage.json` (trouvés par `cherche`).
- `--drones 10 8 6 4` : nombre de drones ; la borne (transport seul) est recalculée pour le même nombre.
- Mesures : temps de chaque blessé = découverte + latence d'information + attente + aller + retour (moyenne et
  dernier sauvé) ; cohésion : groupe radio moyen, drones seuls, âge de l'info, blessés sus tard, portés par leur trouveur.
  Aussi lues par `perf/compare_runs.py` (comparaison large de deux parties ou séries, vrai agent ou modèle).

## Essais terminés (radio 250, 4 cartes)
- Rien à intégrer : `pmin=0`, navette (`nav=1`), prédiction (`pred=1`, `pred=2`), prise de branche (`own`), `lost`.
  Tous égaux ou moins bons que la référence (8 graines pour les derniers).

## Diagnostic (références 10 / 8 / 6 / 4 drones)
- Radio 250 : le goulot est la DÉCOUVERTE ; 71 à 84 % des blessés sont portés par leur trouveur, l'exploration s'arrête.
- Radio infinie : le goulot est l'ATTENTE d'un porteur ; avec peu de drones, le transport affame l'exploration.

## En cours
- `tb=1` (transport.py) : chemin critique, fin des blessés connus contre fin des blessés pas encore trouvés, à la place
  de la pénalité `opp`. Premier essai : mieux en radio 250 et avec 6 drones, moins bien en radio infinie à 10 drones.
  Nouveau goulot : le blessé laissé est su tard (rien n'apporte l'information aux absents).
- Série complète `tb=1` (4 cartes, 3 graines), dernier / borne : 10 drones radio 250 1,301 -> 1,297 ; radio infinie
  1,178 -> 1,213 ; 6 drones radio 250 1,435 -> 1,413 ; radio infinie 1,363 -> 1,286.
- Messager (dans `tb=1`) : un absent devient un porteur disponible à la rencontre d'un messager du groupe avec sa
  trajectoire prédite. Moins bon (F01 + F02, 10 drones, radio 250 : 1,31 -> 1,49). Les rencontres réussissent ; le défaut
  est la « patate chaude » : prévenu, l'absent refait son calcul et laisse à son tour (un blessé laissé 103 fois par 4
  groupes). On partage des faits, pas des décisions.
- Suite proposée : une décision partagée (le blessé laissé part avec son affectation ; le groupe qui le laisse en reste
  responsable tant que personne ne l'a pris), dans l'esprit des enchères à consensus (CBBA) et du passage de jeton.

## Outils
- `perf/graphe_temporel.py` : graphe temporel des communications d'une partie (boîte noire : journal du modèle ou du
  vrai simulateur) ; contacts avec début, fin et positions ; groupes ; propagation de l'information ; latence
  trouveur -> porteur ; plus petits détours et meilleurs postes de relais (rejeu de la propagation).
  `--f02 --ouvrir` : modèle de référence (radio 250) contre le dernier journal F02 du vrai agent, côte à côte.

## Versions (2026-12-04) : `compare --versions V0 V0-sans-profondeur V1 V2 V3 V3-sans-filtre`
Un seul enchaînement de décision (decision.py) ; une version = un jeu de réglages (reglages.VERSIONS).
Dernier / borne, 4 cartes, 3 graines (`debug_export/reference/versions.txt`) :

| version | 10 dr. radio 250 | 10 dr. radio inf | 6 dr. radio 250 | 6 dr. radio inf |
|---|---|---|---|---|
| V0 référence | 1,301 | 1,178 | 1,435 | 1,363 |
| V0 sans profondeur | 1,331 | 1,161 | 1,409 | 1,314 |
| V1 chemin critique | 1,297 | 1,213 | 1,413 | 1,286 |
| V2 + plan partagé | 1,574 | 1,213 | 1,587 | 1,286 |
| V3 + suiveurs | 1,464 | **1,157** | 1,618 | **1,276** |
| V3 sans filtre | 1,366 | 1,157 | 1,474 | 1,276 |

- Biais de profondeur : utile seulement à 10 drones en radio 250 (là où il a été réglé) ; neutre ou nuisible ailleurs.
- Plan partagé (V2) : la latence d'information n'était pas le goulot de V0 (12 pas) ; messagers, mises à jour et
  « rejoindre » prennent des drones à l'exploration. Le filtre des frontières prévues couvertes coûte le plus.
- Suiveurs (V3) : meilleurs en radio infinie (10 et 6 drones) ; en radio 250, noyés par le reste de V2.
- 6 drones radio 250 : V2 et V3 ne sauvent pas toujours tout dans le temps imparti.
