# Modèle de référence : où on en est

Note de travail, complétée à chaque commit. Lancement : `python perf/modele_ref.py compare|cherche|video|log` (aide : `-h`).

## Pour reprendre (état au 2026-12-07)

> **Seul l'agent réel compte** : c'est lui qui joue le concours. Le modèle réel et les deux oracles sont des
> instruments de mesure pour trouver ce qui pèche chez lui et tester des idées vite. Les optimiser pour eux-mêmes ne
> rapporte aucun point : une règle ne vaut que si elle peut passer dans l'agent réel et y gagner, mesuré dans le
> simulateur.

**2026-12-10 : mode restreint** (`perf/modele_restreint.py`, `VERSIONS.md`). Ce que le vrai agent saura seulement : le
relais V9mf2 tient (dernier 1,232 contre 1,312 pour V8), mais pas sur la note. V9mf3 y est à égalité
avec V9mf2.

À lire d'abord. Le détail des essais est dans les sections datées plus bas, de la plus ancienne à la plus récente ;
elles gardent les noms de leur époque. Noms (`docs/ESSAIM_ETAT.md`, § 1) : **modèle / agent** (hors simulateur ou
simulateur) x **oracle / réel** (carte connue au pas 0 ou à chercher). Ce fichier traite du **modèle réel** ; le
**modèle oracle** est l'ancienne « borne », « transport seul ». Série de l'agent réel stable : `docs/serie_e9db78b_2026-12-04.md`.

**Version stable du modèle réel : V8** (`reglages.STABLE`) = V1 (chemin critique) + loin d'abord + petites frontières.

### Ce que le modèle réel a montré
1. **V8 contre l'agent réel stable** (`python perf/tableau_points.py --versions V6 V8`, 10 drones, 3 graines, radio 250,
   agent dans la même configuration de zones que le modèle : F01 et F03 sans zones, F02 et M02 avec ; une graine) :

   | | sauvés /50 | explo /20 | santé /20 | vitesse /10 | total | dernier sauvé moyen (pas) |
   |---|---|---|---|---|---|---|
   | modèle réel V8 | 49,4 | 20,0 | 19,0 | 5,0 | **93,4** | 2757 |
   | modèle réel V6 | 49,4 | 20,0 | 19,0 | 4,9 | 93,3 | 2800 |
   | agent réel (`a846c3b`) | 49,4 | 19,8 | 18,5 | 4,1 | **91,8** | 3618 |
   | écart V8 - agent | 0 | +0,2 | +0,5 | +0,8 | **+1,5** | -861 |
   | écart V8 - V6 | 0 | 0 | 0 | +0,1 | +0,1 | -43 (6 drones : -68) |

   Détail par carte : `debug_export/reference/points.md`. La santé du modèle est optimiste (ni dégâts ni zone de
   retour). (Les notes d'avant le 2026-12-07 donnaient « agent 92,2, écart +1,1 » : journaux de configurations de zones
   mélangées ; corrigé.)
2. **Entre versions de coordination, 0,1 point au plus.** V6 (loin d'abord) gagne surtout sur F02, qui ne donne pas de
   points de vitesse (blessé n° 6 inatteignable) ; V8 gagne sur F01 (pièce du haut, voir 4).
3. **Ce qui n'a rien donné** (options gardées, à 0) : plan partagé (V2), suiveurs (V3), tout en pas (V4), relais (V5),
   messager, `wm`, `lpt` (porteur : le plus loin d'abord), `poche` (finir la pièce, V7), navette, prédiction.
   Raison commune : le dernier sauvé dépend de sa **découverte**, pas du transport ni de la vitesse de l'information.
   Nuance (2026-12-09) : en radio infinie, V8 trouve le dernier blessé 300 à 400 pas plus tôt sur F01, F02 et F03
   (dernier ramené 160 à 430 pas plus tôt). La vitesse de l'information compte donc pour la découverte ; aucune règle
   de partage essayée en radio 250 n'a su en tirer ce gain.
4. **Défaut du modèle corrigé le 2026-12-07 : les petites frontières** (`fmin=20`, dans V8). Le modèle ignorait les
   frontières de 1 ou 2 cases tant qu'il en restait une plus grande ; l'entrée d'une pièce vue en biais en fait une. Sur
   F01, la pièce du haut (2 blessés) restait ignorée de 900 à 2500 pas. Corrigé comme l'agent réel (frontière jugée
   sur l'inconnu derrière) : F01 dernier sauvé -273 pas à 6 drones, -172 à 10 drones ; autres cartes identiques.
   V0 à V7 gardent l'ancienne règle (`fmin=0`), pour rester ce qui a été mesuré.
5. **Partager les cartes : pas de gain démontré.** Le contrôle `carte_parfaite` donnait +0,2 point en moyenne et +0,5
   sur F01 avec l'ancienne règle ; ce gain venait du défaut des petites frontières. Avec la correction, il ne gagne plus
   rien (6 drones : 3864 -> 4133 pas en moyenne, F01 3605 -> 4607 ; cause de cette perte non cherchée : le contrôle
   n'est pas un mode réaliste).
6. **Agent contre modèle : l'exécution avec tout connu, la découverte en partie réelle.** Même vitesse de drone des deux côtés
   (`SPEED["mesuree"]` = 3,3 / 3,4 / 2,4 px/pas, mesurée sur l'agent). F02, dernier blessé ramené (pas) :

   | | oracle | réel | recherche (réel - oracle) |
   |---|---|---|---|
   | modèle | 2971 | 4183 | 1212 |
   | agent | 4330 | 5392 | 1062 |
   | **exécution (agent - modèle)** | 1359 | 1209 | |

   Avec tout connu, l'agent est 1359 pas plus lent que le modèle (exécution). Mais partie réelle contre partie réelle,
   son retard sur le modèle réel vient surtout de la **découverte du dernier blessé** (F02 +1300 pas, F03 +530, M02 +350),
   sauf sur F01 (après la découverte : +1050) : `docs/comparaison.md`, § 4. (Écrit d'abord ici « l'agent perd en
   exécution, pas en recherche » : vrai seulement pour les oracles.) Une graine pour l'agent.
7. **Exploration d'abord (V9, 2026-12-09)** : relayer les blessés de croisement en croisement fait trouver le dernier
   blessé bien plus tôt (V9mf, radio 250 : F02 -706 pas), mais le dernier ramené reste au niveau de V8 (1,244 contre
   1,252) : le retour devient le goulot. Section « Exploration d'abord » en bas.

### Commits
`70eb3f3` (série e9db78b de l'autre chat, `perf/oracle_run.py`, paquet A), `e203cf1` (option `poche`, V7). V8 (petites
frontières), les noms modèle / agent x oracle / réel et la revue de la doc du 2026-12-07 : commit suivant (`git log`).

### Ce qui peut se combiner (pistes, rien de décidé)
Par ordre de points en jeu. Tout changement de comportement du vrai agent se décide avant d'être codé.
1. **Santé sur F01 : environ 0,75 point**, plus que toute version du modèle réel. 15 des 23 points de vie perdus sur F01
   sans radio le sont dans le couloir de droite (série e9db78b, § 7.1), surtout des drones sans mission qui rentrent à
   contresens. Le modèle ne compte pas les chocs : il ne peut pas aider ici, sauf à tester une route de retour.
2. **Pièces oubliées chez l'agent réel, sur F01** : le défaut des petites frontières du modèle n'existe pas dans
   l'agent (`pathing.frontiers` juge la région derrière, depuis le 01/12), mais rien ne dit qu'aucune pièce n'y attend
   longtemps pour une autre raison. À vérifier sur ses journaux (`perf/explo_fin.py`, instant de découverte de chaque
   blessé contre le premier passage près de lui), et en jouant l'agent oracle sur F01 (série e9db78b, à faire n° 3) :
   la fin de partie y est longue (§ 7.4) et la graine 11 a dérivé (§ 7.2).
3. **Comprendre les 1359 pas entre l'agent oracle et le modèle oracle sur F02** (série e9db78b, § 6) : comparer le
   journal `oracle_F02` au journal du modèle réel V8 sur F02 (`perf/compare_runs.py`, `perf/graphe_temporel.py`) blessé par
   blessé : attente, aller, retour. C'est là que sont les points de vitesse des autres cartes.
4. **Loin d'abord dans l'agent réel** : coût d'une frontière moins `loin` x sa distance à la base (`exploration.py`).
   Petit gain attendu (dernier sauvé -1 à -3 %, environ 0,1 point hors F02). À ne faire qu'après 1 à 3.
5. ~~Fin de partie : regrouper les cartes~~ : abandonné, le partage parfait des cartes ne gagne rien une fois les
   petites frontières corrigées.

### Grande carte (dessinée le 2026-12-10, jouée par le modèle seulement)
`MapGrande01` (`src/swarm_rescue/maps/map_grande_01.py`) : 3400 x 2200 px, 10 drones, 31 blessés, 15 000 pas. Trois
grandes zones (nord : halls ; sud : 16 pièces dont une rangée en enfilade ; est : au bout d'un couloir de 1600 px),
chacune reliée à la base par un seul passage. Zones spéciales en option. But : voir si l'essaim finit une zone avant
la suivante, ramène en explorant, se sépare en groupes. Vérifié par `reference.Arena` : tous les blessés atteignables,
chemin au centre 281 à 4641 px (moyenne 2223). `perf/reference.py MapGrande01` est trop lent tel quel (plus de 5 min).
Images : `map_data/screenshots/MapGrande01.png` (toutes zones) et `MapGrande01_sans_zones.png`.
Sans zones, graine 0 : modèle oracle, dernier sauvé au pas 5075 (score estimé 96,62) ; V9mf radio 250, dernier 7370
(95,09), 97 % exploré au pas 5205, 49 blessés déposés en route par le relais topologique. Le modèle garde les blessés
mobiles à leur départ. Journaux (format record_debug) et vidéos : `debug_export/grande_2026-12-10/` ; journal du modèle
oracle : `perf/modele_essaim.py transport <carte> --log <fichier>`.
Vidéos du modèle (`dessin.blesses`) : blessé à sa vraie place (déposes comprises), jaune = su de 2 drones ou plus,
orange = d'un seul, gris = de personne ; pâle = cru là où il n'est plus ; chiffre = plusieurs blessés au même endroit.

### Commandes utiles
- `python perf/tableau_points.py [--versions V6 V8] [--drones 6] [--var V8:poche=1]` : points officiels par poste
  (défaut : V8 contre l'agent réel) ;
  écrit `debug_export/reference/points.md` (ou `points_6dr.md`).
- `python perf/modele_ref.py compare --versions V6 V8 --drones 10 6 --sans-ancien` : dernier / oracle et
  décomposition par blessé.
- `python perf/modele_ref.py video MapFinal_2025_26_01 --versions V8 --drones 6 --out <fichier.mp4>` : une vidéo
  (une carte, graine `--seed`, 0 par défaut).
- Vidéos : `debug_export/modele/videos/10_drones/` et `6_drones/` (V1, V6 et V8, graine 0 ; F01 en V1 et V6 avec
  l'ancienne règle des frontières).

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

## Historique : chemin critique (tb=1, devenu V1) et messager (2026-12-04)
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
`debug_export/modele/videos/6_drones/`.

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

## Fin de partie et « finir la pièce » (2026-12-07)
- F01, 6 drones, graine 0 : à 1300 pas il ne reste que 95 cases jamais vues (une poche avec les 2 derniers blessés),
  mais chaque drone croit qu'il en reste 2800 à 12600 (cartes pas à jour, drones seuls 48 % du temps) ; 40 % des pas
  d'exploration vont vers des faux fronts ; la poche n'est vue qu'à 2690 (V1), 3345 (V6).
- `carte_parfaite=1` à 6 drones (contrôle, 4 cartes x 3 graines) : dernier sauvé V1 4045 -> 3918, V6 3932 -> 3855
  (+0,2 point au plus) ; F01 V6 3878 -> 3495 (+0,5 point). Le partage des cartes ne vaut que ces 0,2 point en moyenne.
- `poche=1` (V7 = V6 + finir la pièce) : calcul d'ombre sur la carte du groupe (murs connus = bords des cases vues),
  inconnu découpé en morceaux ; une frontière dont le morceau fait au plus `pmax` cases passe en priorité (`pb` px) pour
  le drone à moins de `prange` px. Se déclenche rarement (4 % des frontières sur F03). Pas mieux :

| | 10 dr. total | 10 dr. dernier | 6 dr. total | 6 dr. dernier |
|---|---|---|---|---|
| V6 | 93,3 | 2800 | 91,8 | 3932 |
| V7 | 93,4 | 2835 | 91,7 | 4030 |
| V7 pmax=100 | 93,4 | 2831 | 91,6 | 4023 |

  (le +0,1 à 10 drones : un drone de moins mort sur M02, pas l'exploration). Option gardée à 0.
  **Diagnostic écrit ici d'abord, faux** (« la poche de F01 n'est fermée que dans la carte réelle ») : voir la section
  suivante. La poche est fermée dans la carte des drones dès le pas 800 ; elle n'était pas visée parce que son entrée
  est une frontière d'une case.
- Vidéos à jour : `debug_export/modele/videos/10_drones/` et `6_drones/` (V1 et V6, graine 0) ; anciennes
  vidéos du modèle dans `debug_export/modele/anciennes/`.

## Petites frontières : la pièce du haut de F01 (2026-12-07, suite)
Question de départ (utilisateur) : l'explorateur qui passe près de la pièce du haut de F01 la rate « faute de l'avoir
finie ». Traces (scripts jetables, F01, 6 drones, graine 0, V6) :
- Blessés n° 0 et 1, (-246, 522) et (-286, 522), trouvés aux pas 3400 et 3385. Un explorateur passe à 600 px de
  chemin au pas 420, puis trouve un autre blessé et le porte. Aucun drone à moins de 200 px avant 3365.
- La poche (inconnu d'un seul tenant autour d'eux) fait 556 cases dès le pas 800, dont 95 praticables, dans la carte
  réelle ET dans celle du drone qui passe (D5), puis chez tous les drones au pas 1500.
- Les seules frontières qui la touchent font 1 case chacune. `frontieres()` ne gardait les groupes de 1 ou 2 cases que
  s'il n'y en avait pas de plus grand : la pièce n'était proposée à personne avant le pas 2500 environ.
- V7 ne pouvait donc pas s'y déclencher (la frontière est retirée avant le calcul d'ombre). Même avec des seuils à la
  taille d'une pièce, V7 seule ne gagne rien (`pmax=600,prange=900` : 6 drones 4137 pas contre 3932 ; 10 drones 2777
  contre 2800).

Correction (`fmin`) : un groupe de 1 ou 2 cases compte s'il ouvre sur au moins `fmin` cases d'inconnu d'un seul tenant
(même calcul d'ombre que `poche`). Même partie : blessés du haut trouvés aux pas 980 et 990, dernier sauvé 4125 -> 3575.
4 cartes x 3 graines (`tableau_points.py --sans-vrai`), dernier sauvé moyen :

| | 6 dr. F01 | 6 dr. moyenne | 10 dr. F01 | 10 dr. moyenne | points (10 dr.) |
|---|---|---|---|---|---|
| V6 (ancienne règle) | 3878 | 3932 | 3210 | 2800 | 93,3 |
| V6 `fmin` 10, 20 ou 40 (identiques) | 3605 | 3864 | 3038 | 2757 | 93,4 |
| V1 `fmin=20` | 3548 | 3944 | 2928 | 2825 | 93,4 |
| V7 `fmin=20,pmax=600,prange=900` | 3672 | 3952 | 2967 | 2738 | 93,4 |

- Seule F01 bouge ; F02, F03 et M02 sont identiques au pas près.
- `fmin=20` devient la version **V8** = V6 + `fmin=20`, version stable du modèle réel (V0 à V7 gardent `fmin=0`).
  « Finir la pièce » (V7) par-dessus : sans effet net (mieux à 10
  drones, moins bien à 6), gardé à 0.
- Contrôle `carte_parfaite` refait avec `fmin=20` (6 drones) : 3864 -> 4133 pas en moyenne (F01 3605 -> 4607). Le gain
  mesuré avant venait du défaut ; partager les cartes n'a pas de gain démontré.
- Le vrai agent n'a pas ce défaut (`pathing.frontiers` juge la région inconnue derrière la frontière, depuis le 01/12).

## Exploration d'abord : relais topologique (V9, 2026-12-09)
Demande de l'utilisateur : « explorer d'abord (en restant un peu groupés pour ne pas perdre la radio) ; au bout d'une
branche, ramener en relais les blessés au croisement le plus proche pas fini ; une zone fermée finie, ses blessés à son
entrée ; tout fini, à la base ». Puis : « c'est en quittant la zone que le drone doit bouger le blessé, pour ne plus y
revenir », « le blessé posé sert de message : branche finie », « ils doivent finir les pièces avant d'en sortir ».
Code : `perf/modele/relais.py` ; options `rt`, `coh`, `rprox`, `rmsg`, `finir` et versions V9 à V9mf :
`perf/modele/reglages.py`.

**Versions** (toutes = V8 + `rt=1`) : V9g = + rester groupés (`coh`) ; V9m = + c'est le drone sur place qui emporte
(`rprox=400`) + message (`rmsg`) + `coh` ; V9f / V9mf = V9 / V9m + finir les pièces (`finir`).

**Défaut trouvé dans V9, corrigé par `finir`** (F02, graine 0, radio 250, vidéo V9) : le blessé n° 13 est trouvé au
pas 3825 (V8 : 1835). Au pas 1490 un drone est à 120 px de lui ; il ne reste au groupe que 15 cases inconnues, le coin
du blessé. Règle de V9 : moins de 30 cases inconnues = exploration finie, phase finale ; le drone part porter un autre
blessé. Avec `finir` : fini = plus aucune frontière (garde-fou : moins de 30 cases sans changement depuis 300 pas), et
un explorateur à moins de 300 px d'une frontière n'est pas pris pour un relais. Même partie : blessé trouvé à 1560,
dernier sauvé 5345 -> 3620. (Le seuil de 30 cases existe aussi dans `chemin_critique`, donc dans V8 ; pas touché.)

**Résultats** (4 cartes x 3 graines, 10 drones) : tout trouvé -> dernier ramené, en pas (moyennes).

| Radio 250 | V8 | V9 | V9f | V9m | V9mf |
|---|---|---|---|---|---|
| M02 | 470 -> 972 | 497 -> 983 | 482 -> 993 | 517 -> 1025 | 508 -> 1043 |
| F01 | 1437 -> 3038 | 2567 -> 4058 | 2452 -> 3962 | 1092 -> 2793 | 1093 -> 2792 |
| F02 | 2843 -> 4183 | 3173 -> 6460 | 1612 -> 5322 | 2327 -> 4192 | 2137 -> 3862 |
| F03 | 1897 -> 2833 | 2592 -> 3488 | 2287 -> 3115 | 1668 -> 2882 | 1570 -> 3037 |
| dernier / oracle | **1,252** | 1,620 (1 non sauvé) | 1,476 (1 non sauvé) | 1,250 | **1,244** |

| Radio infinie | V8 | V9 | V9f | V9m | V9mf |
|---|---|---|---|---|---|
| M02 | 527 -> 1048 | 558 -> 1072 | 503 -> 1035 | 558 -> 1072 | 513 -> 1003 |
| F01 | 1128 -> 2657 | 1155 -> 2657 | 1855 -> 3352 | 1130 -> 4623 | 1130 -> 2657 |
| F02 | 2438 -> 3750 | 1663 -> 3790 | 1937 -> 3728 | 1628 -> 3702 | 2882 -> 4340 |
| F03 | 1492 -> 2675 | 2543 -> 3333 | 2135 -> 2993 | 1945 -> 2863 | 1973 -> 2997 |
| dernier / oracle | **1,183** | 1,266 | 1,281 | 1,401 (1 non sauvé) | 1,255 |

- **On trouve plus tôt** : en radio 250, V9mf trouve le dernier blessé avant V8 sur les 3 grandes cartes (F01 -344,
  F02 -706, F03 -327 pas).
- **On ne ramène pas plus tôt** : dernier ramené au niveau de V8 (1,244 contre 1,252). Le retour devient le goulot :
  sur F02, 1725 pas entre « tout trouvé » et « tout ramené » (V8 : 1340). Les blessés attendent aux croisements et tout
  repart d'un coup en phase finale.
- `finir` seul (V9f) ne suffit pas : sans `coh` ni `rprox`, les relais tirent les explorateurs loin.
- Non expliqué : V9mf en radio infinie sur F02 trouve tard (2882 contre 1628 pour V9m) ; 3 graines, peut-être du bruit.
- Variantes de V9bg (V9 + `coh` + `rlib`), radio 250 : limiter les relais à 2 ou 4 à la fois est pire (1,56) ; ne
  relayer que si le croisement est à plus de 300 px aide un peu (1,347 contre 1,368).
- Messages (`rmsg`), vidéo V9mf : 16 blessés posés comme message, 4 lus par un drone qui passait.

**Pour l'agent** (rien de codé) : le message doit se lire sans radio. Un blessé au milieu d'un passage ne dit rien (il y
en a naturellement) ; le signe proposé par l'utilisateur : un ou plusieurs blessés posés vraiment contre un mur =
« cette branche est finie ».

**Suite** (demande de l'utilisateur, 2026-12-09, pas commencée) :
1. Évoluer vers quelque chose de dynamique : ramener plus tôt les blessés (par exemple ceux dont le croisement est déjà
   près de la base) au lieu d'attendre la phase finale, décidé par une mesure de coût global bien calibrée. Ça doit
   servir aussi pour des cartes plus grandes.
2. Juger en radio 250. Rester groupés (`coh`) aide ; la radio infinie ne sert qu'à voir s'il y a un problème de radio
   avec le premier explorateur.
3. Regarder l'anomalie de V9mf en radio infinie sur F02.

Vidéos (F02, radio 250, graine 0) : `debug_export/modele/videos/V9_F02_r250_seed0.mp4`, `V9bg_...`, `V9mf_...`, avec
leurs chiffres dans le `.txt` du même nom. Dernier sauvé : V9 5310, V9bg 5060, V9mf 3540 (V8 : 4170).
