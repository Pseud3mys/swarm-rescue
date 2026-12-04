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

## En cours (historique : tb=1 a donné V1, voir Versions)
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
- `perf/tableau_points.py` : points du score officiel par poste, versions du modèle contre le vrai agent.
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

## Versions V4 à V6, mesures corrigées (2026-12-04, suite)
Nouvelles versions (reglages.VERSIONS) :
- V4 : tout en pas (frontières notées par l'inconnu à portée que personne n'aura vu, `info=1`), contact naturel prévu
  sans messager, engagements, suiveurs. Moins bon (F01 + F02 : 1,44 contre 1,31) : des poches restent, le dernier
  blessé est trouvé tard.
- V5 : V1 + suiveurs + relais (`relais=1` : l'explorateur qui porte confie son blessé au premier drone libre à portée
  radio et retourne explorer). Bug corrigé au passage : « blessé pris » fusionné par un OU rendait le blessé déposé
  « pris » pour tout le groupe (abandonné) ; il porte maintenant une version (la plus récente l'emporte).
  4 cartes x 3 graines, radio 250 : dernier / borne 1,307 contre V1 1,297 (égal). Le relais se déclenche peu (pas de
  drone libre près des explorateurs sur F02 et F03).
- V6 : V1 + loin d'abord (`loin=1` : une frontière coûte loin x sa distance à la base de moins). Ce n'est pas le biais
  de profondeur (`dfs`, relatif à la position du drone). Dernier / borne : `loin` 0 / 0,25 / 0,5 / 1 -> 1,297 / 1,292 /
  1,313 / 1,269 ; seul gain net : F02 (dernier 4563 -> 4183) ; ailleurs, dans le bruit.

Essais sans suite :
- `wm` (poids du sauvetage moyen) 0 ou 0,2, pour laisser les blessés proches aux drones qui attendent : moins bon,
  même sur le dernier (les blessés reportés s'accumulent, les explorateurs les prennent quand même à la fin).
- `carte_parfaite=1` (contrôle : toutes les cartes et les ronds vus partagés à chaque pas) : V1 1,297 -> 1,290,
  V5 1,307 -> 1,270. La réexploration (faux fronts 12 à 20 % du temps en radio 250) coûte peu au dernier sauvé :
  pas une priorité.

Mesures corrigées :
- « dernier / borne » ignorait les blessés non sauvés : un non sauvé compte maintenant 1,2 x la limite (comme la note).
  La ligne de moyenne donne aussi le nombre de non sauvés et le score officiel estimé.
- La « note » (moitié sauvetage moyen) n'est pas le score officiel : seul le dernier ramené compte (10 points de
  vitesse, seulement si tous sauvés et exploration > 97 %). Juger sur le dernier, en radio 250 (radio infinie : aide).
- Score par poste (`monde.points`). Les blessés inatteignables du modèle comptent comme non sauvés : F02 n° 6
  (-778, 496), à 92 px de toute case praticable, donc 19 / 20 au mieux et 0 point de vitesse sur F02, pour tout le monde.

## Points du score officiel : `python perf/tableau_points.py --versions V0 V1 V5 V6`
Modèle radio 250, 10 drones, 3 graines, contre le dernier passage du vrai agent (run_e9db78b_2026-12-04) ; détail par
carte dans `debug_export/reference/points.md`. Moyenne des 4 cartes (écart au vrai agent) :

| qui | sauvés /50 | explo /20 | santé /20 | vitesse /10 | total |
|---|---|---|---|---|---|
| V0, V1, V6 | 49,4 (+0,0) | 20,0 (+0,1) | 19,0 (+0,4) | 4,9 (+0,6) | **93,3** (+1,1) |
| V5 | 49,4 (+0,0) | 20,0 (+0,1) | 19,0 (+0,4) | 4,8 (+0,5) | 93,2 (+1,0) |
| vrai agent | 49,4 | 19,9 | 18,6 | 4,3 | **92,2** |

- Le vrai agent est à 1,1 point du modèle. L'écart est surtout la vitesse (dernier ramené 300 à 700 pas plus tard) et un
  peu la santé (le modèle ne compte ni dégâts ni zone de retour : il est optimiste).
- Entre versions du modèle : 0,1 point au plus. Gagner 3 % sur le dernier sauvé vaut 0,1 à 0,2 point.
- F02 : 85,5 au mieux (blessé inatteignable, pas de vitesse) ; le vrai agent y est à 85,2.
- Limite : colonne « sauvés » du modèle sur F02 affichée 19 / 19 (les points comptent bien 20).

## 6 drones (2026-12-04) : `python perf/tableau_points.py --drones 6 --versions V0 V1 V5 V6 --var V1:lpt=1 V6:lpt=1`
Modèle seul, radio 250, 3 graines ; détail dans `debug_export/reference/points_6dr.md`. Vidéos (graine 0) V1 et V6 :
`debug_export/modele_optimal/videos/6_drones/`.

| version | total (points) | dernier sauvé moyen (pas) |
|---|---|---|
| V0 | 91,6 | 4132 |
| V1 | 91,7 | 4045 |
| V5 | 91,7 | 4073 |
| V6 (loin d'abord) | **91,8** | **3932** |
| V1 + lpt | 91,4 | 4301 (F02 : un blessé non sauvé, limite atteinte) |
| V6 + lpt | 91,7 | 3936 |

- Loin d'abord (V6) est la meilleure version à 6 drones comme à 10 (dernier sauvé -113 pas contre V1), surtout F02 et F01.
- `lpt` (porteur : le plus lointain d'abord) : moins bon. Le dernier ramené d'un porteur ne dépend pas de l'ordre de ses
  courses (somme des courses) ; partir vers le plus lointain fait perdre le blessé « sur le chemin » (aller-retour complet
  plus tard). Et le dernier sauvé n'attend pas de porteur (attente 0) : il dépend de sa découverte, pas du transport.
  Loin d'abord sert à l'exploration, pas au transport. Option gardée (`lpt=0`).
- F02 à 6 drones : dernier sauvé 6200 à 6700 pour une limite de 7200 ; peu de marge.
