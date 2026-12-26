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
1. Mesure : centre = bord + r·π/4, ou face lidar + r·2/π ; covariance par mesure. Points lidar : seulement ceux à moins
   de 15 px du point touché par le sémantique (`FACE_R`), sans consulter la carte (voir « 24 décembre »).
2. Association : Mahalanobis, affectation globale, détections de rayons voisins regroupées (< 16 px).
3. Fixe / mobile : test de vitesse sur 40 pas ; mobile vu bouger de plus de 25 px = définitif (un blessé ne change pas
   de nature) ; seul un « mobile » sur preuve faible peut être corrigé en fixe.
4. Partage : catégorie du groupe = celle de l'annonce classée la plus fraîche (fini « la plus prudente »).
5. Confirmation et absence : seul le sémantique compte. 5 vues confirment (`KEEP_N`) ; 8 vues vides (15 pour un mobile)
   effacent (`sem_sees_empty`, `Body._ghosts`). Le lidar seul déplace une piste connue, jamais plus.
6. Saisie : retire les annonces du groupe saisi, Absent de 30 px (avant : 60 px, effaçait le voisin).
7. Enchère : la priorité d'un mobile ne tombe plus à 0.

Fonctions génériques (rayon en paramètre, pour un suivi commun) : `center_from_edge`, `center_from_face`, `cluster`,
`assign`.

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

## 24 décembre 2026 : plus de fantômes sur les bouts de mur
Avant, les points lidar « sur un mur connu » étaient retirés avant de choisir la face. Or la carte grave souvent le blessé
comme un mur avant qu'il soit reconnu : 51 à 83 % de ses points étaient jetés (F01, F02, F03, M02), et le centre était
calculé sur le bout de mur d'à côté. Le lidar seul confirmait ensuite ce fantôme, et la preuve d'absence (« le lidar voit
du vide derrière ») n'arrivait jamais contre un mur : cible reprise sans fin, essaim jamais « fini ».
Reste ouvert : une même mesure et une même association pour blessés et drones (`tracks.drone_objects` fait déjà presque
pareil).

Faux murs dans la carte (`map_events._hide_bodies`) : le disque effacé (14 px) laissait des restes. Les petits groupes noirs
isolés le sont maintenant jusqu'à 24 px (`wounded_crumb_px`) ; un mur qui continue au-delà est gardé.

Seul un corps **vu à ce pas** (`Tracker.seen` : sémantique, ou petit groupe lidar à sa place) efface le disque et retire ses
rayons du scan, blessé comme drone. Avant, une position supposée le faisait aussi, jusqu'à 150 pas (600 si fixe) : elle
perçait de vrais murs et réveillait des drones rentrés vers de fausses frontières. À la dernière place vue d'un corps
immobile, à celle d'un blessé annoncé par un autre ou déjà pris (`World.taken_places`), seuls les petits groupes isolés
sont effacés.

## 26 décembre 2026 : une place entourée de drones est jugée
M02 graine 1 : un blessé pris en zone sans radio, les autres ne l'apprennent pas et vont à sa place. `sem_sees_empty` ne
jugeait ni une place à moins de 25 px de soi, ni une place avec un autre drone à moins de 30 px. Avec toujours un drone
dessus, personne ne concluait : quatre drones y tournaient plus de 1 000 pas.
Maintenant les deux sont jugées comme les autres : posé dessus, je sais qu'elle est vide (deux corps ne se superposent pas,
un blessé au contact est vu) ; un voisin qui cache la place arrête le lidar trop tôt, donc on ne conclut pas. Un blessé vu
à moins de 30 px l'emporte toujours. En portant, une place à moins de `GHOST_LOAD_D` n'est pas jugée : ma charge est
invisible à mes capteurs.
Essayé et retiré : « un autre drone vu sur la place la prouve vide ». Avec 9 px d'erreur de pose, c'est aussi le drone qui
saisit un vrai blessé et le cache (F02 graine 1 : 6 vues vides à tort, 8 effacent).
