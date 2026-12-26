# Arrivée à la base : départ de la dépose, angle du blessé tenu

Code : `src/swarm_rescue/solutions/agent_slam/handling.py` (`_drop_point`, `_drop_open`, `_swath_free`, `_grasp`, `_grasped`),
`drop_zone.py`.
Tests : `tests/agent_slam/test_drop.py`, `test_grasp_angle.py`.

## 1. La dépose commence quand le passage est libre

Près du centre, le porteur quitte sa route et pousse le blessé tout droit vers la face visée. Il partait dès 80 px, si le centre
était en vue : un rayon passe là où un blessé ne passe pas, et il butait sur un bout de mur (MapDepose01 graine 1).

Il part maintenant si une bande de la largeur d'un drone, de lui à la face, ne touche aucun mur de la carte, ou s'il est à
moins de `DROP_AT` = 20 px de la place de dépose. Sinon il continue sa route vers cette place. Sans place connue, il pose
comme avant.

## 1 bis. On ne pose que là d'où le centre a vraiment été touché

Un porteur visait parfois une place du mauvais côté d'un mur, et perdait 500 à 800 pas (F01, où deux murs longent le centre à une
case). Trois choses s'ajoutaient :

- les points de surface venaient du lidar, à 5,5° près autour d'un rayon sémantique : des bouts du mur voisin comptaient comme centre ;
- la surface du centre est gravée comme un mur, parfois sur trois cases. Pour voir à travers elle (F02), on oubliait les murs à
  moins de 9 px d'un de ses points, donc aussi le vrai mur collé ;
- « le côté d'où on l'a vu » acceptait un demi-tour complet : un rayon rasant, passé entre le mur et le centre, ouvrait les deux côtés.

La place ne se déduit plus de la carte. Le sémantique ne traverse pas les murs : un rayon qui touche le centre prouve que le
passage est libre depuis les cases qu'il vient de traverser. Ces cases forment la zone de dépose ouverte (`drop_zone.py`).
`_drop_point` y prend la moins chère, et vise le point touché depuis elle. Les cases du bord de la zone, souvent au ras d'un bout
de mur, ne servent que si leur face n'en a pas d'autre. Le départ de la dépose (`_swath_free`) finit aussi dans la zone.

Chaque drone partage la sienne (clé `depose`, `world.py`), tous les 20 pas si elle a grandi : un porteur qui n'a jamais vu le
centre connaît les places. Sur la vidéo de debug : turquoise, avec la surface touchée en foncé.

Une place à une très longue route ne doit pas passer devant une place proche mais étroite : essayé, un porteur arrivé près du
centre est reparti faire le tour de la carte (F02 graine 1, 26/12). « Étroite » se juge donc face par face.

Reste possible : un autre drone, entre le porteur et le centre, le décale pendant la poussée. C'est du trafic, pas le départ
de la dépose.

## 2. L'angle du blessé vient des rayons qui ont fermé la pince

Le porteur tourne pour présenter le blessé en premier. Il lui faut l'angle entre son nez et le blessé, mesuré à la saisie. Cet
angle venait de la piste du blessé, en retard au contact : jusqu'à 0,8 rad d'erreur (F03 graine 2), et le blessé arrivait de
travers contre le centre (une dépose de 193 pas dans
cette partie, au lieu de 35 environ). Il vient maintenant du relèvement lu aux rayons au même pas
ou au pas d'avant, celui qui a fermé la pince.
