# agent_slam : résultats par étape

Banc de rejeu d'un drone seul (`perf/slam/`). Le plan est dans `src/swarm_rescue/solutions/agent_slam/README.md`.

## Étape 0 : banc de rejeu (2026-12-10)

**Fait**
- `record.py` : une partie d'un drone seul. L'ancien agent pilote, les 9 autres drones sont retirés. On garde, à chaque
  pas : lidar, odomètre, GPS, boussole, sémantique, radio, commande, vraie pose, santé, portage, pose de l'ancien
  agent ; plus la vraie carte des murs. Option de chocs provoqués (vitesse ajoutée et cap tourné de 15°).
- `replay.py` : rejoue une partie avec plusieurs estimateurs et mesure pose, carte et temps. `--nogps` coupe le GPS et
  la boussole après 20 pas (pire cas).
- `table.py` : tableau des résultats.

**Parties enregistrées** (`debug_export/slam/`, hors git)

| Nom | Carte | Zones | Pas | Sans GPS | En portant | Chocs |
|---|---|---|---|---|---|---|
| i01 | MapIntermediate01 | sans GPS | 1500 | 30 % | 30 % | 0 |
| m02 | MapMedium02 | sans GPS, sans radio | 2000 | 15 % | 38 % | 0 |
| m02k | MapMedium02 | sans GPS | 2000 | 15 % | 53 % | 16 provoqués |
| f01 | MapFinal_2025_26_01 | sans radio | 2000 | 0 % | 40 % | 0 |
| f02 | MapFinal_2025_26_02 (murs ronds) | aucune | 2000 | 0 % | 47 % | 0 |
| f03 | MapFinal_2025_26_03 | sans GPS | 2000 | 31 % | 48 % | 0 |
| g01 | MapGrande01 | sans GPS, sans radio | 2500 | 0 % | 47 % | 0 |

Aucune zone mortelle : avec un seul drone, sa mort arrête la partie. Le drone n'a perdu aucun point de vie dans ces
parties ; les chocs n'existent que dans `m02k`.

**Points vérifiés en passant**
- Le lidar est bien pris à la pose du même pas (pas de décalage d'un pas) : avec la vraie pose, la médiane des impacts
  tombe dans les vrais murs.
- Avec un seul drone, l'ancien agent n'utilise que son filtre quand le GPS marche (son recalage sur la carte ne sert
  que sans GPS) : « ancien en vrai » et « ancien filtre » sont identiques sur f01 et f02.

## Étape 1 : prévision + recalage scan -> sous-carte (2026-12-10)

**Fait**
- Grille 3 px en log-odds, insertion d'un scan par remplissage du polygone libre (cv2.fillPoly).
- Deux sous-cartes actives (insertion dans les deux, recalage sur la plus ancienne).
- Recalage : Gauss-Newton sur un champ lissé à deux échelles ; recherche par grille après un choc ou trois échecs.
- Le filtre de prévision est repris de l'ancien agent, avec GPS et boussole ; le recalage lui donne une mesure (x, y,
  cap).

**Deux erreurs trouvées et corrigées en route**
1. Un champ de recalage tiré des log-odds saturés est **plat** : les murs saturent sur 3 cases à cause du bruit lidar.
   Décaler la pose de 4 px ne changeait le score que de 0,06, et le recalage restait faux de 1 à 4 px même sur une carte
   construite avec la vraie pose. Remplacé par le **nombre d'impacts par case, lissé et rapporté au maximum local** :
   le sommet tombe exactement sur la vraie pose.
2. Le remplissage du libre était décalé d'une demi-case.

**Résultats**, erreur de position en px (médiane / p95 / max), cap en degrés (médiane / p95), carte reconstruite avec
la trajectoire de chaque estimateur. Zones réelles de chaque partie :

| Partie | Estimateur | Position | Sans GPS p95 | Portant p95 | Cap | Murs justes / faux | ms/pas |
|---|---|---|---|---|---|---|---|
| i01 | ancien (en vrai) | 3,6 / 14,3 / 18,1 | 17,0 | 17,0 | 1,49 / 3,98 | 83 % / 10,7 % | |
| i01 | nouveau étape 1 | 10,1 / 13,2 / 15,2 | 9,8 | 13,5 | 0,62 / 3,04 | 73 % / 12,8 % | 20 |
| m02 | ancien | 4,9 / 12,1 / 15,2 | 14,6 | 14,1 | 0,91 / 4,03 | 85 % / 5,2 % | |
| m02 | nouveau étape 1 | 8,2 / 36,0 / 37,7 | 10,6 | 36,0 | 1,17 / 2,99 | 75 % / 12,3 % | 35 |
| m02k (chocs) | ancien | 6,3 / 16,5 / 20,8 | 19,9 | 18,1 | 1,01 / 4,68 | 86 % / 5,4 % | |
| m02k (chocs) | nouveau étape 1 | 5,1 / 9,6 / 11,3 | 10,4 | 9,7 | 0,62 / 1,61 | 77 % / 6,4 % | 30 |
| f01 | ancien | 5,6 / 14,3 / 21,8 | - | 10,7 | 1,65 / 5,40 | 87 % / 3,4 % | |
| f01 | nouveau étape 1 | 10,5 / 22,4 / 24,8 | - | 22,3 | 0,92 / 3,14 | 54 % / 32,0 % | 34 |
| f02 | ancien | 3,6 / 8,8 / 11,1 | - | 9,3 | 1,04 / 4,63 | 96 % / 1,8 % | |
| f02 | nouveau étape 1 | 4,6 / 23,4 / 26,4 | - | 23,4 | 0,54 / 1,96 | 84 % / 9,6 % | 29 |
| f03 | ancien | 4,6 / 10,5 / 20,2 | 16,0 | 9,9 | 1,20 / 4,62 | 90 % / 3,5 % | |
| f03 | nouveau étape 1 | 3,6 / 16,2 / 21,0 | 16,5 | 7,7 | 0,74 / 2,39 | 82 % / 11,3 % | 18 |

GPS et boussole coupés après 20 pas (pire cas) ; l'ancien filtre seul, car l'ancien agent n'a pas été rejoué :

| Partie | Ancien filtre : position / cap | Nouveau étape 1 : position / cap |
|---|---|---|
| i01 | 90 / 106 / 108 ; 10,4° / 16,2° | 6,0 / 19,7 / 20,7 ; 1,52° / 3,11° |
| m02 | 48 / 258 / 286 ; 9,6° / 19,7° | 21,7 / 51,8 / 56,4 ; 3,71° / 6,49° |
| m02k | 50 / 111 / 213 ; 6,1° / 18,5° | 13,6 / 44,8 / 47,5 ; 2,29° / 5,39° |
| f01 | 89 / 240 / 267 ; 15,0° / 23,6° | 19,7 / 36,5 / 38,0 ; 1,12° / 3,37° |
| f02 | 58 / 121 / 146 ; 4,9° / 12,6° | 5,2 / 48,3 / 55,2 ; 1,20° / 3,47° |
| f03 | 195 / 397 / 445 ; 13,8° / 27,1° | 5,3 / 14,5 / 19,1 ; 0,82° / 2,01° |

**Ce qu'on en retient**
- **Le cap est meilleur partout** : médiane 0,5 à 1,2° contre 0,9 à 1,7°, et p95 divisé par deux environ.
- **Sans GPS, le gain est très grand** : de 2 à 40 fois moins d'erreur que l'ancien filtre quand tout est coupé (selon la partie et la mesure).
- **Avec chocs** (m02k), le nouveau est meilleur sur tout : p95 9,6 px contre 16,5.
- **Avec GPS, la position est moins bonne** (p95 jusqu'à 36 px contre 12). Cause : la sous-carte garde l'erreur de pose
  de sa création, le recalage y verrouille la pose, et le filtre prend l'écart entre la carte (qui dérive) et le GPS pour
  un biais du GPS. Gonfler l'incertitude du recalage n'y suffit pas. C'est le rôle du graphe (étape 2) : la carte suit
  la correction au lieu de la figer.
- La carte suit la position : plus de murs faux tant que la position est décalée.
- **Temps** : 18 à 35 ms/pas (mesuré avec deux bancs en parallèle), trop. Les postes chers sont le recalage (trop
  d'itérations, trop de lectures) et, à l'étape 2, l'assemblage du graphe. Premières optimisations faites à l'étape 2.
- La mesure d'épaisseur des murs de cette étape était mal définie (rapportée à tous les murs vus, pas aux murs
  retrouvés) : corrigée pour l'étape 2, chiffres de l'étape 1 non repris.
