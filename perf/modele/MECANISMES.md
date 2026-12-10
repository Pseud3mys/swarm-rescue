# Mécanismes, options et scores du modèle

> Relu dans le code le 2026-12-10 (version de référence **V9mf2**). En cas de doute, le code et `reglages.py` font foi.
> À mettre à jour quand on ajoute ou retire une règle. Pendant côté agent :
> `src/swarm_rescue/solutions/swarm/MECANISMES.md` et `docs/OPTIONS.md`. Résultats des versions : `VERSIONS.md`.

## 0. À savoir avant de lire

- **Le chemin critique (`tb`) ne joue pas dans V9 à V11.** Avec le relais (`rt`), le transport n'est appelé qu'une fois
  tout exploré : il n'y a plus d'inconnu, donc `chemin_critique` rend « rien » (vérifié : 0 valeur sur 299 appels). Le
  « coût global » de V1 à V8 n'existe donc plus dans V9mf2.
- **La prédiction des absents est calculée pour rien** dans V1 à V9mf2 : `tb=1` la déclenche (`decision.py`), personne
  ne lit le résultat (`abs`, `pred`, `info`, `nav` éteints). Coût de calcul seulement.
- **`opp`, `lq`, `r0`, `rw` sont sans effet dans V9mf2** pour les mêmes raisons.
- **Tous les réglages sont dans `reglages.py`** (`P0` puis `VERSIONS`). Jusqu'au 2026-12-10, un fichier hors dépôt
  (`ref_reglage.json`) en remplaçait six ; ses valeurs sont maintenant dans `P0`, à l'identique.

## 1. Le monde du modèle (hypothèses)

| Mécanisme | Où | Ce qu'il fait |
|---|---|---|
| Carte, murs, chemins | `reference.Arena`, `monde.arena` | cases de 8 px ; distances de chemin sur un réseau de 32 px ; **la vraie carte** sert aux chemins, à l'arbre depuis la base et aux salles |
| Capteurs | `Partie.capter` | lidar 300 px (carte), sémantique 130 px (blessé confirmé) ; blessé vu au lidar = « rond » à confirmer |
| Radio | `Partie.groups`, `mettre_en_commun` | groupes reliés de proche en proche (250 px) ; tout est partagé d'un coup, sans perte |
| Mémoire | `Partie.seen / stat / wpos / gver / last` | chaque drone a SA carte, SES blessés (et où il les croit) et la dernière mission connue des autres |
| Vitesses | `reference.SPEED["mesuree"]` | explorer 3,3 px/pas, aller 3,4, porter 2,4 ; ± 4 % par drone (graine) |
| Saisie, dépose | `HAND` = 10 pas | pas de temps de 5 pas |
| Zone mortelle | `Partie.bouger`, `mourir` | inconnue jusqu'au premier mort, puis contournée par tous |
| Absent du modèle | – | collisions entre drones, zones sans radio, zones sans GPS, erreurs de position |

## 2. Une décision de groupe (`decision.decide`)

Prise à chaque changement de groupe radio, blessé vu, cible atteinte, ou tous les 25 pas.

| Ordre | Étape | Active dans V9mf2 |
|---|---|---|
| 0 | navettes revenues (`navette.revenues`) | vide |
| 1 | prédiction des absents (`prediction.predire`) | calculée, non lue |
| 2 | blessés : relais (`relais.relais`) ou transport (`transport.transport`) | relais |
| 3 | exploration (`exploration.explorer`) | oui |
| 4 | drones libres ramènent (`relais.libres_a_la_base`) | oui (`rlib`) |
| 5 | navettes (`nav`), suiveurs (`suiv`), postes | postes seulement |
| 6 | le reste rentre (`IDLE` vers sa place de départ) | oui |

## 3. Scores : ce qui décide

### 3.1 Choisir une frontière (`explorer`, affectation hongroise : le plus petit coût total)

```
coût = trajet
     + dfs x remontée        remontée = max(0, (profondeur(moi) - profondeur(frontière) + trajet) / 2)
     - gs x min(cases, 30)   taille de la frontière            (rond à confirmer : - conf)
     - keep                  si c'était déjà ma cible (à 60 px)
     - loin x profondeur     « le plus loin de la base d'abord »
     + coh x excès           frontière à plus de 0,8 x portée radio de tout coéquipier
     - pb                    petite poche proche (`poche`)       éteint
     - fpb                   même salle (V10)                    éteint
     + sortie                quitter sa branche (`fbr`)          éteint
```

« profondeur » = distance de chemin à la base. « Ne pas explorer » coûte `xc` = 1e9 : on explore toujours s'il y a une
frontière.

| Poids | Valeur | Rôle réel |
|---|---|---|
| `dfs` | 0,86 | pénalise le retour vers la base |
| `loin` | 1,0 | pousse au fond ; c'est lui qui fait laisser les petits coins |
| `coh` | 1,0 | rester à portée radio ; sans effet en radio infinie |
| `keep` | 60 px | évite de changer pour un rien |
| `conf` | 300 px | bonus d'un rond à confirmer |
| `gs` | 0,13 | quasi nul (4 px au plus) |
| `sp` | 128 px | deux frontières plus proches que ça n'en font qu'une |

### 3.2 Choisir qui porte (`transport.ordonnancer`)

```
objectif = fin du dernier + wm x fin moyenne          wm = 0,51
         = max(fin des connus, Cu + somme des D / E)  avec Cu (chemin critique) : jamais dans V9mf2
```

- Durée d'une course : trajet à vide + retour en portant + 2 x 10 pas, moins `keep` pour le blessé en cours.
- Répartition : les plus longs d'abord, puis déplacements et échanges tant que l'objectif baisse (4 passes).
- Ordre d'un porteur : `lpt` = le blessé en cours puis les plus lointains ; sinon le plus rentable puis les plus courts.
- Cu = maintenant + cases inconnues / (r x explorateurs) + retour du quantile `lq` = 0,8 des distances.

### 3.3 Les autres choix

| Choix | Règle | Réglages |
|---|---|---|
| Relais (qui prend quoi) | le couple drone-blessé le plus proche d'abord | `rprox` 400, `rmin` 100, `rmax` 99 |
| Libres vers la base | idem, sans limite de distance | – |
| Postes | places sur les chemins explorateurs → base : gain de trajet, + `link` si le poste prolonge la radio | `link` 150, `pmin` 450 |
| Navette (V2, V3) | gain = `ww` x blessés ignorés + `wc` x trajet inutile évité - 2 x détour > `nmin` | 600 / 1 / 100 |

### 3.4 Juger une partie

| Mesure | Calcul | Où |
|---|---|---|
| **Dernier / oracle** (le critère suivi) | pas du dernier sauvé / modèle oracle (tout connu au pas 0) | `cli.compare` |
| Note | 0,5 x dernier + 0,5 x moyen, rapportés à l'oracle ; non sauvé = 1,2 x limite | `monde.cost` |
| Score officiel estimé | 50 x sauvés + 20 x exploré + 20 x drones vivants + 10 x temps restant (si tout sauvé et 97 %) | `monde.points` |
| Temps par blessé | découverte, latence, attente, aller, retour | `Partie.temps_blesses` |
| Cohésion | taille du groupe radio, part seule, âge de l'info | `Partie.mesurer_cohesion` |

## 4. Règles ajoutées à la main

### 4.1 Exploration

| Mécanisme | Où | Ce qu'il fait |
|---|---|---|
| Petites frontières (`fmin` 20) | `frontieres` | 1-2 cases comptées si elles ouvrent sur 20 cases d'inconnu |
| Groupes de 1-2 cases | `frontieres` | comptés s'il n'y a rien de plus grand |
| Ronds à confirmer | `taches` | vus au lidar, ajoutés comme tâches avec bonus `conf` |
| Absent perdu de vue (`lost`) | `taches` | éteint (0) |
| Finir les pièces (`finir`) | `relais` | exploration finie = plus de frontière ni de rond ; garde-fou : moins de 30 cases et rien de neuf depuis 300 pas |
| Explorateur retenu (`rfin` 300) | `relais` | à moins de 300 px d'une frontière : pas pris pour un relais |

### 4.2 Blessés et relais

| Mécanisme | Où | Ce qu'il fait |
|---|---|---|
| Croisement (`rt`) | `relais.croisement` | blessé d'une branche finie : posé au premier ancêtre dont la branche a encore `umin` = 20 cases non vues |
| Porte de la base | `relais` | croisement à moins de `rmin` de la base = la base |
| Au moins `rmin` | `relais` | pas de relais pour moins de 100 px |
| Qui relaie (`rprox` 400) | `relais` | seulement un drone proche (celui qui sort) |
| Message (`rmsg`) | `relais.message`, `Partie.capter` | le blessé posé porte « ma branche est finie » ; lu à 130 px, ajouté à la carte |
| Phase finale | `relais` | tout exploré : transport vers la base, un porteur sur la route repart directement |
| Libres ramènent (`rlib`) | `libres_a_la_base` | sans frontière : ramener sans attendre la fin. Ne s'est jamais déclenché sur la grande carte |
| Porteur absent | `relais`, `transport` | un blessé annoncé pris par un absent est ignoré 1000 pas |
| Blessé « parti » | `Partie.bouger` | marqué disparu seulement si je le croyais encore là |
| Dépose | `Partie.deposer` | le blessé redevient libre ; la nouvelle la plus récente l'emporte (`gver`) |

## 5. Options

« Avis » : **Garder** (dans V9mf2), **Essai** (pas tranché), **Retirer** (testé sans gain ou remplacé).

| Option | Version | Ce qu'elle active | Mesuré | Avis |
|---|---|---|---|---|
| `tb` | V1+ | chemin critique | V0 1,301 → V1 1,297 : à peine | Garder pour V8 ; sans effet avec `rt` |
| `loin` | V6+ | loin d'abord | 1,297 → 1,269 | Garder (à revoir : laisse des coins) |
| `fmin` | V8+ | petites frontières | 1,269 → 1,252 | Garder |
| `rt` | V9+ | relais aux croisements | base de V9mf (1,216) | Garder |
| `coh` | V9g+ | rester groupés | dans V9mf | Garder |
| `rprox`, `rmsg` | V9m+ | relais par celui qui sort, message | dans V9mf | Garder |
| `finir` | V9f+ | finir les pièces | dans V9mf | Garder |
| `lpt`, `rlib` | V9mf2 | plus long d'abord, libres ramènent | 1,216 → 1,190 | Garder |
| `rdiv` | V9mf3 | dépose où les routes se séparent | petites 1,193 ; grande 7170 contre 7335 | Essai (avec les idées de pose) |
| `cdon` | V11b | cible donnée à un absent pas reprise | grande 7387 contre 7072 | Essai ; simplification connue |
| `fbr` 1 ou 2 | V11a, V11c | finir sa branche ou sa salle | grande 11460 / 7825 contre 6835 | Retirer |
| `salles`, `fpb` | V10 | salles fermées, retour par coût global | 1,281 | Retirer (`salles()` reste utile) |
| `poche` | V7 | finir la pièce | jugé avant `fmin`, sans gain | Retirer |
| `pred` 1 / 2 | V2 | frontières couvertes par des absents | moins bon | Retirer |
| `abs`, `eng`, `msg`, `nav` | V2-V4 | porteurs absents, messager, navette | sans gain en radio 250 | Retirer |
| `suiv` | V3-V5 | suiveurs | mieux en radio infinie (1,157), pas en radio 250 | Retirer (radio 250 = cible) |
| `relais` | V5 | confier son blessé au premier drone libre | 1,307 contre 1,297 : égal | Retirer |
| `info` | V4 | frontières notées en temps | V4 moins bon (F01+F02 : 1,44 contre 1,31) | Retirer |
| `own` | – | prise de branche | moins bon | Retirer |
| `carte_parfaite` | contrôle | cartes partagées par tous | +0,2 point à 6 drones | Garder comme contrôle |
| `logcu` | contrôle | journal de la fin prévue | – | Retirer avec V10 |

Verdicts « Retirer » : propositions, rien n'a été enlevé du code. Retirer `abs`, `pred`, `nav`, `suiv` supprimerait
`prediction.py` et `navette.py` (V2 à V5 ne seraient plus jouables).
