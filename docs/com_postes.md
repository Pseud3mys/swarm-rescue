# Blessé collé = message : pose et lecture au lidar

Pour le chat qui s'occupe du modèle (et plus tard de l'agent). Rien n'est branché : ce document dit quoi brancher, où.

## Où on en est (2026-12-10, développement arrêté)

| Fait | Pas fait |
|---|---|
| pose et lecture au lidar, sans carte, en simulation | intégration au modèle ou à l'agent |
| listes de postes avec probabilités pour le modèle | mesure du gain au score |
| essais sur 7 cartes | trafic autour du poste, plusieurs drones, blessés naturels |

Ce qui a été essayé avant : signaux par la pince, la danse, la dépose en couloir (voir
[com_sans_radio.md](com_sans_radio.md)) ; classes par distance au mur (écartées : blessés naturels à ces distances) ;
postes détectés sur la carte (lecture fausse quand la carte du lecteur différait, détection faible sur la grille 8 px).

## Idée

Un blessé posé **en contact** avec un mur, près d'une extrémité ou d'un angle, porte un message : sa place exacte est le
message. Pour nommer cette place, le donneur et le lecteur n'utilisent **ni carte, ni GPS, ni boussole** : ils regardent
au lidar la face touchée, avec la même règle (`perf/signaux/lecteur_local.py`).

## Ce qu'on lit : (repère, côté, rang)

| Repère | Ce que c'est | Côté | Rang |
|---|---|---|---|
| sortant | la face s'arrête : bout de mur, angle extérieur, entrée d'un passage | droite / gauche | près (30 px) / loin (115 px) |
| rentrant | la face bute sur un mur : angle intérieur | droite / gauche | près (40 px) / loin |
| bout | chant d'un mur de 30 à 62 px, de part et d'autre de la ligne médiane | droite / gauche | |

Droite et gauche : en regardant l'extrémité depuis l'espace ouvert. Le lecteur sait aussi **où** est le blessé : le
message est (lieu, nom). Sur un même lieu, le nom a au plus 4 à 5 valeurs : **environ 2 bits**.

Les petits carrés ne sont pas lus comme tels ; l'épaisseur du mur ne compte pas.

## Protocole mesuré

1. **Donneur** : arrive dans un coin, regarde 12 pas à l'arrêt (`selecteur.candidats`), prend le poste le plus stable et
   le plus proche, pousse le blessé le long de la normale jusqu'au calage, recule.
2. **Vérification** : il relit sa pose. Si le nom ne correspond pas, la pose ne compte pas.
3. **Lecteur** : passe sans s'arrêter ; il retient le nom s'il l'a lu au moins 3 fois et en majorité.

Bout en bout en simulation, sans carte des deux côtés, 7 cartes (`essai_selecteur.py`) :

| | |
|---|---|
| poses confirmées par le donneur, relues juste | **29 / 29** |
| poses non confirmées | 6 : 1 juste, 2 lues faux, 3 non lues |
| aucun poste vu depuis le point d'arrivée | 3 tentatives sur 38 |
| erreur de pose, poses confirmées | 1 à 17 px |
| santé du donneur | 0 point perdu |
| durée du donneur, depuis 95 px du mur, prise comprise | 210 à 310 pas |
| lecteur | aucun arrêt |

Une tentative donne donc un message sûr environ **3 fois sur 4** (29 / 38). Ces cartes sont aussi celles qui ont servi à
mettre au point la règle.

## Postes de chaque carte, avec probabilités (pour le modèle)

`perf/signaux/cartes_postes_lidar/<carte>.json` (et `.png`), produit par `proba_postes.py` : le même sélecteur et le même
lecteur, sur des balayages lidar calculés depuis les vrais murs (pas une simulation complète).

Chaque poste : `x, y` (centre du blessé), `nx, ny` (normale vers l'espace libre), `repere, cote, rang`, et :

| Champ | Sens |
|---|---|
| `p_trouve` | part des points de vue à 40-160 px, en vue du poste, d'où le sélecteur le propose |
| `p_lu` | part des points de vue à 40-120 px d'où le blessé posé là est relu juste, en **un seul** balayage |
| `p_faux` | part de ces points de vue qui lisent un autre nom |

Un passage donne des dizaines de balayages : un poste avec `p_lu` de 0,3 est en pratique lu. Les probabilités ignorent le
trafic, le bruit de cap pendant l'approche et les blessés naturels. Seuls les postes relus juste au moins 4 fois sur 5
sont gardés : les listes sont donc favorables.

| Carte | Postes | Trouvés ≥ 1 fois sur 2 | p_trouve médian | p_lu médian | p_faux moyen |
|---|---|---|---|---|---|
| MapBouchon01 | 44 | 42 | 0,75 | 0,53 | 0,6 % |
| MapDoors01 | 116 | 110 | 0,80 | 0,57 | 0,8 % |
| MapFinal2022_23 | 191 | 165 | 0,73 | 0,50 | 1,0 % |
| MapFinal_2023_24_01 | 131 | 107 | 0,75 | 0,50 | 0,5 % |
| MapFinal_2023_24_02 | 137 | 108 | 0,70 | 0,46 | 0,5 % |
| MapFinal_2023_24_03 | 189 | 170 | 0,78 | 0,57 | 0,7 % |
| MapFinal_2024_25_01 | 121 | 94 | 0,73 | 0,50 | 0,6 % |
| MapFinal_2025_26_01 | 123 | 97 | 0,69 | 0,50 | 0,7 % |
| MapFinal_2025_26_02 | 123 | 95 | 0,69 | 0,45 | 0,6 % |
| MapFinal_2025_26_03 | 170 | 152 | 0,75 | 0,57 | 0,5 % |
| MapIntermediate01 | 29 | 28 | 0,79 | 0,56 | 0,8 % |
| MapIntermediate02 | 14 | 12 | 0,80 | 0,50 | 0,9 % |
| MapMedium01 | 111 | 96 | 0,75 | 0,55 | 0,7 % |
| MapMedium02 | 69 | 62 | 0,76 | 0,50 | 0,3 % |

14 cartes calculées. Non calculées (calcul arrêté) : MapFinal_2024_25_02, MapFinal_2024_25_03, MapGrande01, MapOpen01, MapTestSpecialZones (`python proba_postes.py <carte>`).


## Intégrer au modèle (`perf/modele/`), cas favorable

1. **Postes** : charger le json de la carte, passer en cases.
2. **Pose** : `Partie.deposer(i)` (`partie.py`) met aujourd'hui `W[q] = c`, le croisement. Prendre à la place le poste le
   plus proche de `c`. Réussite : tirage à 29/38 (sinon dépose ordinaire sans message). Coût : détour + 250 pas environ
   (aujourd'hui `HAND`).
3. **Contenu** : `msg[q]` (`relais.message`) existe déjà. Le limiter à 2 bits au plus. Premier essai : 1 bit,
   « derrière c'est fini » / « il reste à chercher ».
4. **Lecture** : un drone qui voit `q` (`near`) reçoit le message sans s'arrêter.
5. **Fin de vie** : le blessé reste un blessé à sauver. S'il est ramené, le message disparaît ; l'absence de blessé ne
   doit rien vouloir dire.

Pour borner le gain, essayer aussi le cas optimal : message toujours posé et toujours lu.

## Intégrer à l'agent (plus tard, à décider)

- Pose : `brain_drop` / `brain_tasks._leg_drop` choisissent déjà un point de dépose ; arriver près, `candidats`, pousser,
  relire.
- Lecture : là où les blessés vus sont localisés (`perception.py`), appeler `lire_scan` sur le balayage courant.

## Ce qui n'est pas testé

Trafic autour du poste, plusieurs drones, blessé repris pendant la pose, blessés naturels collés (0 à 4 par carte à moins
de 20 px d'un mur), gain au score.

## Ancienne méthode, avec carte

`postes.py` et `audit_sites.py` détectent des postes sur la carte entière (listes dans `cartes_spots/`). Sur la grille
bruitée de l'agent (8 px), ils ne retrouvent qu'environ 60 % des angles : préférer le lidar.
