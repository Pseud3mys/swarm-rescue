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
- Suite prévue : faire porter l'information dans le même objectif ; graphe temporel des communications (arêtes radio
  avec début et fin, positions) pour chercher les petits détours ou postes qui auraient le plus aidé.
