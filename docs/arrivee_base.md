# Arrivée à la base : départ de la dépose, angle du blessé tenu

Code : `src/swarm_rescue/solutions/agent_slam/handling.py` (`_drop_open`, `_swath_free`, `_hits_wall`, `_grasp`, `_grasped`).
Tests : `tests/agent_slam/test_drop.py`, `test_grasp_angle.py`.

## 1. La dépose commence quand le passage est libre

Près du centre, le porteur quitte sa route et pousse le blessé tout droit vers la face visée. Il partait dès 80 px, si le centre
était en vue : un rayon passe là où un blessé ne passe pas, et il butait sur un bout de mur (MapDepose01 graine 1).

Il part maintenant si une bande de la largeur d'un drone, de lui à la face, ne touche aucun mur de la carte, ou s'il est à
moins de `DROP_AT` = 20 px de la place de dépose. Sinon il continue sa route vers cette place. Sans place connue, il pose
comme avant.

Le choix de la place (`_drop_point`) n'est pas changé. Essayé puis retiré : préférer toujours une place d'où cette bande est
libre. Une place à une très longue route passait devant une place proche mais étroite : un porteur arrivé près du centre est
reparti faire le tour de la carte (F02 graine 1, test commun du 26/12).

La surface du centre est gravée comme un mur sur la carte, parfois sur trois cases d'épaisseur. Elle ne compte pas comme un mur
(`_hits_wall`), ni pour cette bande, ni pour juger si une place voit la face (`_sees`). Sans ça, aucune place devant le centre
ne le voyait, et un porteur visait une place derrière, à l'autre bout de la carte (F02 graine 1).

Un vrai mur collé au centre (à une case, F01) se confond alors avec cette surface. La distance ne les sépare pas, le lidar si :
il n'a jamais vu la face à travers le mur. Chaque point de surface garde donc la somme des directions d'où il a été vu
(`Slam.rescue_seen`), et une place, ou le départ de la dépose, ne compte que de ce côté (`_seen_side`).

Reste possible : un autre drone, entre le porteur et le centre, le décale pendant la poussée. C'est du trafic, pas le départ
de la dépose.

## 2. L'angle du blessé vient des rayons qui ont fermé la pince

Le porteur tourne pour présenter le blessé en premier. Il lui faut l'angle entre son nez et le blessé, mesuré à la saisie. Cet
angle venait de la piste du blessé, en retard au contact : jusqu'à 0,8 rad d'erreur (F03 graine 2), et le blessé arrivait de
travers contre le centre (une dépose de 193 pas dans
cette partie, au lieu de 35 environ). Il vient maintenant du relèvement lu aux rayons au même pas
ou au pas d'avant, celui qui a fermé la pince.
