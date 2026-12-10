# Blessé collé = message : postes, pose, lecture

Pour le chat qui s'occupe du modèle (et plus tard de l'agent). Rien n'est branché : ce document dit quoi brancher, où.

## Idée

Un blessé posé **en contact** avec un repère du décor porte un message. Le sens vient de l'endroit exact où il touche.
Aucun blessé naturel n'est à moins de 14,5 px d'un mur (centre), mais quelques-uns sont à 15-20 px (0 à 4 par carte) :
ils pourraient être pris pour un message.

## Le code dépend du contexte

| Contexte | Classes | Noms | Repère (comment les deux drones parlent de la même chose) |
|---|---|---|---|
| porte | 2 à 10 | jambage gauche / droit ; puis face des bouts : gauche / droit x côté base / fond x près / loin | vu en venant du côté base |
| entrée de couloir | 2 à 4 | mur gauche / droit x près / loin | vu en entrant |
| fin de mur | 2 à 5 | gauche, droite, bout ; gauche loin, droite loin | vu depuis l'au-delà du bout, face au mur |
| angle intérieur / extérieur | 2 à 4 | face gauche / droite x près / loin | vu depuis l'espace ouvert, face à l'angle |
| petit ou moyen carré | 2 à 4 | haut, bas, gauche, droite | axes de la carte |

Le nombre de classes change d'un site à l'autre : 1 à 3 bits. Un site n'est gardé que s'il a au moins 2 positions où :
le contact tient malgré ±15 px d'erreur de pose, le drone a la place de venir (60 px), la base est à plus de 120 px,
aucun poste d'un autre site n'est à moins de 40 px.

## Outils (`perf/signaux/`)

- `postes.py` : `detect(carte, base_xy)` → liste de sites `{contexte, x, y, classes: [{nom, x, y, nx, ny}]}`.
  `(x, y)` = où doit être le centre du blessé, `(nx, ny)` = normale : le donneur pousse dans le sens `-n`.
  `depuis_grille(view, res, half)` construit la carte depuis la grille de l'agent.
- `audit_sites.py` : listes (json) et cartes annotées dans `cartes_spots/` (2025-26, Medium, Intermediate, Grande).
- `essai_postes_reel.py` : donneur et lecteur génériques, dans les vraies cartes, en simulation.
- `essai_postes_grille.py` : détection sur les cartes sauvegardées de l'agent (`record_debug.py --bb-map`).
- `marqueur_fin.py` : lecture en fin de mur sans GPS ni boussole (autre méthode, testée sur un mur simple).

## Mesures

### Pose et lecture en simulation, vraies cartes

Liste de postes tirée de la vraie carte ; un donneur, puis un lecteur qui passe sans s'arrêter.

| Contexte | Lectures justes |
|---|---|
| porte | 7 / 7 |
| fin de mur | 7 / 7 |
| couloir | 2 / 2 |
| angle intérieur | 5 / 5 |
| angle extérieur | 3 / 3 |
| carré | 2 / 2 |

- Erreur de pose : -9 à +9 px le long de la face, -5 à +1 px vers la face.
- Santé perdue par le donneur : 0 à 3 sur 40.
- Donneur : 160 à 310 pas (prise du blessé et recul compris, **sans** le trajet jusqu'au poste).
- Lecteur : aucun arrêt ; il faut une voie à 40-90 px (3 poses sans voie trouvée par l'essai).
- Pose ratée (poste contre le centre de secours, retiré depuis) : le blessé resté ailleurs a été lu une fois comme un
  autre message. **Le donneur doit vérifier sa pose avant de partir.**

### Détection sur la grille bruitée de l'agent (4 parties sauvegardées)

| Carte | Carte vue | Sites retrouvés / sites de la vraie carte | Classes justes | Fausses |
|---|---|---|---|---|
| F02, graine 7 | 80 % | 19 / 43 | 48 | 0 |
| F02, graine 11 | 79 % | 19 / 43 | 43 | 0 |
| Intermediate01 | 90 % | 8 / 9 | 27 | 0 |
| Intermediate01 sans GPS | 89 % | 6 / 9 | 17 | 0 |

Cette table date d'avant le critère de place (60 px) et teste la détection seule, pas la lecture. À retenir :
- une classe retrouvée n'a jamais changé de nom ;
- la grille en retrouve la moitié sur une grande carte (angles surtout), les portes sont souvent manquées ;
- elle propose aussi quelques sites absents de la vraie carte (jusqu'à 6 sur 25).

## Ce qui n'est pas testé

- Lecteur ou donneur sans GPS (la lecture situe le blessé avec GPS + boussole).
- Trafic autour du poste, plusieurs drones, blessé repris pendant la pose.
- Blessés naturels dans l'agent : leur exclusion vient ici de la vraie carte.
- Une partie complète : le gain au score n'est pas mesuré.

## Intégrer au modèle (`perf/modele/`)

1. **Postes** : une fois par carte, `detect` sur la vraie carte (`audit_sites.vraie_carte`), converti en cases.
2. **Pose** : `Partie.deposer(i)` (`partie.py`) met aujourd'hui `W[q] = c`, le croisement. Remplacer `c` par le poste
   le plus proche, et compter le détour plus ~150 pas de manœuvre (aujourd'hui `HAND`).
3. **Contenu** : `msg[q]` (`relais.message`) existe déjà. Le limiter à `log2(n_classes)` bits du site. Premier essai :
   1 bit, « derrière c'est fini » / « il reste à chercher ».
4. **Lecture** : un drone qui voit `q` (`near`) reçoit le message sans s'arrêter. Pour l'agent futur, seulement si le
   site est dans sa propre carte ; sinon c'est un blessé ordinaire.
5. **Fin de vie** : le blessé porteur reste un blessé à sauver. S'il est ramené, le message disparaît ; l'absence de
   blessé ne doit rien vouloir dire.

## Intégrer à l'agent (plus tard, à décider)

- Détection en ligne : `depuis_grille(world.map.view(), 8, taille/2)` puis `detect`, rarement (comme les goulots).
- Pose : `brain_drop` / `brain_tasks._leg_drop` choisissent déjà un point de dépose ; viser un poste, approcher le long
  de la normale, pousser jusqu'au calage, vérifier.
- Lecture : là où les blessés vus sont localisés (`perception.py`) : à moins de 25 px d'une position de poste, noter
  (site, classe).
