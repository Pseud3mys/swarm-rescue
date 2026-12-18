# Fusion des détections de blessés (2026-12-18)

Code : `src/swarm_rescue/solutions/agent_slam/wfusion.py` (+ `tracks.py`, `world.py`, `body.py`, `brains/enchere.py`).
Par défaut depuis le 2026-12-18 : l'ancienne fusion est retirée (plus d'option `SLAM_FUSION`). Le suivi des drones (`Track.measure` hors blessés) reste l'ancien.

## Pourquoi
F01 graine 11 : un blessé **mobile** (chemin aller-retour dans un couloir de 45 px) n'a jamais été pris. Enchaînement :
annonce figée sur le mur (moyenne lidar mi-mur mi-blessé), priorité du mobile tombée à 0, puis « fantôme » déclaré par un
drone de l'autre côté du mur (aucun test de ligne de vue).

## Faits du simulateur (base des seuils)
Blessé : disque de 12 px, mobile ≈ 1 px/pas. Sémantique : 35 rayons (34 directions, 10,6°), portée 200, bruit gaussien
σ 2,5 px sur la distance seulement, distance jusqu'au bord ; un blessé est touché à coup sûr jusqu'à ~130 px. Type exact
(un drone n'est jamais pris pour un blessé). Lidar : 181 rayons, σ 2,5. GPS σ 5 px et compas σ 4° (bruit corrélé).

## Ce que fait la v2
1. Mesure : centre = bord + r·π/4, ou face lidar + r·2/π ; points de mur exclus ; covariance par mesure.
2. Association : Mahalanobis, affectation globale, détections de rayons voisins regroupées (< 16 px).
3. Fixe / mobile : test de vitesse sur 40 pas ; mobile vu bouger de plus de 25 px = définitif (un blessé ne change pas
   de nature) ; seul un « mobile » sur preuve faible peut être corrigé en fixe.
4. Partage : catégorie du groupe = celle de l'annonce classée la plus fraîche (fini « la plus prudente »).
5. Absence : fantôme seulement si la place, à moins de 130 px, est vue vide au lidar (cône rayon + 4 px) ; mobile : aucun
   blessé vu à moins de 150 px.
6. Saisie : retire les annonces du groupe saisi, Absent de 30 px (avant : 60 px, effaçait le voisin).
7. Enchère : la priorité d'un mobile ne tombe plus à 0.

Fonctions génériques (rayon en paramètre, pour un suivi commun) : `center_from_edge`, `center_from_face`, `cluster`,
`assign`, `sees_empty`.

## Résultats (graines des essais précédents, 3 zones sauf M02)
| Carte | Ancienne | v2 |
|---|---:|---:|
| M02 g7 | 98,02 | 97,95 |
| F03 g7 | 95,36 | 95,55 |
| F02 g7 | 85,45 | 85,45 |
| F01 g11 | 86,13 (13/14) | **94,64 (14/14)** (93,74 avec le défaut après nettoyage : la partie varie d'un lancement à l'autre) |

## Résultats complémentaires (graine 11)
M02 g11 : 98,18 (6/6, ancienne 94,98). F02 g11 : 85,34 (19/20, 1 mort).

## À vérifier
Pas de run G01. La v2 n'a pas encore été comparée sur plusieurs graines ; le blessé mort de F02 n'est pas lié à la fusion.
