# Blessé collé = message : postes, pose, lecture

Pour le chat qui s'occupe du modèle (et plus tard de l'agent). Rien n'est branché : ce document dit quoi brancher, où.

## Idée

Un blessé posé **en contact** avec un repère du décor porte un message. Le sens vient de l'endroit exact où il touche.
Aucun blessé naturel n'est à moins de 14,5 px d'un mur (centre), mais quelques-uns sont à 15-20 px (0 à 4 par carte) :
ils pourraient être pris pour un message.

## Le code dépend du contexte

| Contexte | Classes | Noms | Repère (comment les deux drones parlent de la même chose) |
|---|---|---|---|
| fin de mur | 2 à 5 | gauche, droite, bout ; gauche loin, droite loin | vu depuis l'au-delà du bout, face au mur |
| angle intérieur / extérieur | 2 à 4 | face gauche / droite x près / loin | vu depuis l'espace ouvert, face à l'angle |
| petit ou moyen carré | 2 à 4 | haut, bas, gauche, droite | axes de la carte |

**Portes et couloirs** : ce sont des bouts de mur. Une porte offre les positions de ses deux bouts (jusqu'à 10) ; le
champ `passage` dit si le bout est le jambage gauche ou droit, vu en venant du côté base. Les noms ne dépendent pas de
ce champ : une première version les nommait « porte, côté base », et une carte bruitée qui ne voyait pas la porte
lisait alors autre chose au même endroit (5 lectures fausses sur 18).

Deux repères qui désignent le même endroit (à moins de 40 px) : aucun des deux n'en fait un poste.

Le nombre de classes change d'un site à l'autre : 1 à 3 bits. Un site n'est gardé que s'il a au moins 2 positions où :
le contact tient malgré ±15 px d'erreur de pose, le drone a la place de venir (60 px), la base est à plus de 120 px,
aucun poste d'un autre site n'est à moins de 40 px.

## Lecture sans carte (`lecteur_local.py`) : la méthode à utiliser

Le passant n'a besoin ni de la carte, ni du GPS, ni de la boussole : il regarde au lidar la face que touche le blessé.
Nom lu = (repère, côté, rang) :

| Repère | Ce que c'est | Côté | Rang |
|---|---|---|---|
| sortant | la face s'arrête (bout de mur, angle extérieur) | droite / gauche | près / loin |
| rentrant | la face bute sur un mur (angle intérieur) | droite / gauche | près / loin |
| bout | chant d'un mur de 30 à 62 px | moitié droite / gauche de la ligne médiane | |

Conséquences : un passage, une porte ou un couloir n'ajoutent rien à la lecture (leur entrée est un « sortant ») ;
l'épaisseur du mur ne compte pas. `postes.py` marque en plus `passage` (jambage) sur les sites qui en bordent un.
Les carrés ne sont pas lus par ce lecteur.

Mesures en simulation, vraies cartes, donneur avec la carte et lecteur sans rien :

| Essai | Justes | Faux | Sans lecture |
|---|---|---|---|
| fin de mur, F02 (murs épais) | 5 | 0 | 1 |
| fin de mur, Medium02 | 6 | 0 | 0 |
| fin de mur, F03 (après correction) | 8 | 0 | 0 |
| fin de mur, Grande | 5 | 0 | 0 |
| angle intérieur, F02 et F01 | 10 | 0 | 1 |
| angle extérieur, F01 | 4 | 0 | 0 |

Corrections faites en route : l'ombre du blessé sur le mur prise pour une extrémité ; un mur d'en face pris pour un
angle ; des postes que le donneur nommait autrement que la règle de lecture. Les chiffres viennent des mêmes cartes
qui ont servi à corriger. Les postes de part et d'autre de la médiane n'ont été lus qu'une fois (juste).

**Côté donneur, la grille de l'agent reste faible** : environ 60 % des angles retrouvés, que l'on suive les contours
(`postes.py`) ou des droites moyennes (`faces_grille.py`). La grille à 8 px est la limite. Piste non faite : le donneur
choisit aussi son poste au lidar, avec la même règle que le lecteur.

## Outils (`perf/signaux/`)

- `postes.py` : `detect(carte, base_xy)` → liste de sites `{contexte, x, y, classes: [{nom, x, y, nx, ny}]}`.
  `(x, y)` = où doit être le centre du blessé, `(nx, ny)` = normale : le donneur pousse dans le sens `-n`.
  `depuis_grille(view, res, half)` construit la carte depuis la grille de l'agent.
- `audit_sites.py` : listes (json) et cartes annotées dans `cartes_spots/` (2025-26, Medium, Intermediate, Grande).
- `essai_postes_reel.py` : donneur et lecteur génériques, dans les vraies cartes, en simulation (`--grille fichier.npz` :
  le lecteur n'a que la carte bruitée de l'agent).
- `essai_postes_grille.py` : détection sur les cartes sauvegardées de l'agent (`record_debug.py --bb-map`).
- `marqueur_fin.py` : lecture en fin de mur sans GPS ni boussole (autre méthode, testée sur un mur simple).

## Mesures

### Pose et lecture en simulation, vraies cartes

Donneur et lecteur avec la liste de postes de la vraie carte ; le lecteur passe sans s'arrêter.

- Première version des noms : 26 lectures justes sur 26 (portes, fins de mur, couloirs, angles, carrés).
- Erreur de pose : -11 à +13 px le long de la face, -5 à +1 px vers la face (une fois +18 en angle, lu juste).
- Santé perdue par le donneur : 0 à 3 sur 40.
- Donneur : 150 à 310 pas (prise et recul compris, **sans** le trajet jusqu'au poste).
- Lecteur : aucun arrêt ; il faut une voie à 40-90 px devant le poste.
- Une pose ratée (blessé resté loin du poste) a été lue une fois comme un autre message. **Le donneur doit vérifier sa
  pose avant de partir.**

### Lecture avec une carte bruitée (noms actuels)

Le donneur vise avec la vraie carte ; le lecteur n'a que les postes détectés sur la grille sauvegardée de l'agent.

| Carte | Contexte | Postes aussi sur sa grille | Lectures |
|---|---|---|---|
| F02, graine 7 | fin de mur | 6 / 24 | 4 justes |
| F02, graine 11 | fin de mur | 0 / 24 | rien à lire |
| F02, graine 7 | angle intérieur | 33 / 69 | 3 justes, 1 sans voie |
| Intermediate01 sans GPS | fin de mur | 8 / 10 | 4 justes |

11 lectures justes, 0 fausse. La limite est la détection : sur une grande carte, un lecteur ne connaît qu'une partie
des postes (parfois aucune fin de mur). La grille propose aussi quelques sites qui n'existent pas.

Non couvert : un donneur qui ne connaît qu'une partie des repères peut viser un endroit qu'un autre drone nommerait
autrement.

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
