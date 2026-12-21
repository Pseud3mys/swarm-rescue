"""Fusion des blessés (wfusion.py) : chaque test vise un défaut de l'ancienne fusion (retirée le 2026-12-18)."""
from __future__ import annotations

import math

import numpy as np
from swarm_rescue.solutions.agent_slam import wfusion as wf
from swarm_rescue.solutions.agent_slam.tracks import FIXED, MOBILE, UNKNOWN, WOUNDED, Tracker

from .test_wounded_model import Drone, _step


def _empty_scan(n=181):
    return np.full(n, np.inf), np.linspace(-math.pi, math.pi, n)


def _sem(d, ang, grasped=0.0):
    return np.array([[WOUNDED, d, ang, grasped]])


def _ar1(rng, n, sigma, rho=0.98):
    """Bruit corrélé AR(1) (comme le GPS / compas du simulateur), d'écart type stationnaire sigma."""
    out = np.zeros((n, 2))
    x = rng.normal(0, sigma, 2)
    for i in range(n):
        x = rho * x + rng.normal(0, sigma * math.sqrt(1 - rho * rho), 2)
        out[i] = x
    return out


def test_fixe_bruite_pas_classe_mobile():
    """v1 : 30 à 90 % des blessés fixes passaient « mobiles » (écart > 12 px) avec un bruit de pose corrélé de
    4 à 8 px. v2 : test de vitesse, aucun sur 20 essais à 6 px."""
    rng = np.random.default_rng(1)
    wrong = 0
    for _ in range(20):
        tr = Tracker()
        lidar, angles = _empty_scan()
        noise = _ar1(rng, 200, 6.0)
        for t in range(200):
            # observateur à l'origine, blessé fixe à (120, 0) : bord à 108 px, pose bruitée
            dx, dy = noise[t]
            ang = math.atan2(-dy, 120.0 - dx)
            d = math.hypot(120.0 - dx, -dy) - 12.0
            tr.update(t, (dx, dy, 0.0), lidar, angles, _sem(d, ang), lambda P: np.zeros(len(P), bool))
        q = [q for q in tr.tracks if q.kind == WOUNDED]
        assert len(q) == 1
        wrong += q[0].cat == MOBILE
    assert wrong == 0


def test_mobile_reconnu_et_definitif():
    tr = Tracker()
    lidar, angles = _empty_scan()
    for t in range(80):
        x = 100.0 + 1.0 * t
        tr.update(t, (0.0, 0.0, 0.0), lidar, angles, _sem(x - 12.0, 0.0), lambda P: np.zeros(len(P), bool))
    (q,) = tr.tracks
    assert q.cat == MOBILE and q.mob_sure
    for t in range(80, 160):                              # s'arrête (bout de chemin) : reste mobile
        tr.update(t, (0.0, 0.0, 0.0), lidar, angles, _sem(180.0 - 12.0, 0.0), lambda P: np.zeros(len(P), bool))
    assert tr.tracks[0].cat == MOBILE


def test_centre_derriere_le_bord_semantique():
    """v1 : position = bord touché (biais de 12 px vers l'observateur). v2 : bord + ~10 px."""
    tr = Tracker()
    lidar, angles = _empty_scan()
    tr.update(0, (0.0, 0.0, 0.0), lidar, angles, _sem(88.0, 0.0), lambda P: np.zeros(len(P), bool))
    assert abs(tr.tracks[0].pos[0] - 100.0) < 3.0


def test_points_lidar_sur_un_mur_ignores():
    """Blessé collé à un mur, vu de biais : les impacts du mur ne tirent plus le centre (F01 g11 : annonce sur le mur)."""
    n = 181
    angles = np.linspace(-math.pi, math.pi, n)
    lidar = np.full(n, np.inf)
    # blessé centré en (100, 0) : face à ~88 px ; mur à x = 120 sur les rayons voisins
    for i, a in enumerate(angles):
        if abs(a) < 0.12:
            lidar[i] = 88.0 + 6.0 * abs(a) / 0.12
        elif abs(a) < 0.15:
            lidar[i] = 120.0 / math.cos(a)
    is_wall = lambda P: P[:, 0] > 105.0
    tr = Tracker()
    tr.update(0, (0.0, 0.0, 0.0), lidar, angles, _sem(88.0, 0.0), is_wall)
    q = [q for q in tr.tracks if q.kind == WOUNDED][0]
    assert abs(q.pos[0] - 100.0) < 5.0


def test_deux_blesses_voisins_pas_fondus():
    """Deux blessés à 30 px l'un de l'autre, vus de près : deux pistes, chacune la sienne."""
    tr = Tracker()
    lidar, angles = _empty_scan()
    for t in range(30):
        sem = np.array([[WOUNDED, 88.0, 0.0, 0.0], [WOUNDED, math.hypot(100, 30) - 12.0, math.atan2(30, 100), 0.0]])
        tr.update(t, (0.0, 0.0, 0.0), lidar, angles, sem, lambda P: np.zeros(len(P), bool))
    ws = sorted(tr.tracks, key=lambda q: q.pos[1])
    assert len(ws) == 2 and abs(ws[0].pos[1]) < 5 and abs(ws[1].pos[1] - 30) < 5


def test_vu_porte_n_efface_pas_un_voisin_a_30_px():
    """v1 : un blessé porté passant à < 35 px d'une piste libre (cachée ce pas) l'effaçait."""
    tr = Tracker()
    lidar, angles = _empty_scan()
    for t in range(20):
        tr.update(t, (0.0, 0.0, 0.0), lidar, angles, _sem(88.0, 0.0), lambda P: np.zeros(len(P), bool))
    # porté vu à 30 px (centre (100, 30)), le libre n'est pas vu ce pas
    d = math.hypot(100, 30) - 12.0
    tr.update(20, (0.0, 0.0, 0.0), lidar, angles, _sem(d, math.atan2(30, 100), 1.0),
              lambda P: np.zeros(len(P), bool))
    assert len(tr.tracks) == 1 and tr.taken_now == []


def test_saisie_retire_les_annonces_du_groupe_pas_le_voisin():
    """Ma saisie en (0, 0) : l'annonce d'un autre pour le même blessé (à 40 px, repères décalés) est retirée ;
    un autre blessé à 55 px, groupe distinct, reste (v1 : R_TAKE = 60 l'effaçait)."""
    A, B = Drone(1), Drone(2)
    B.see(7, (15.5, 37.2), 100, cat=FIXED)
    B.see(8, (-55.0, 0.0), 100, cat=FIXED)
    _step([A, B], 100)
    _step([A, B], 101)                                    # A a reçu les deux annonces
    A.world.taken(200, (0.0, 0.0))
    _step([A, B], 200)
    _step([A, B], 201)
    pos = [tuple(np.round(w.pos)) for w in A.wounded(202)]
    assert pos == [(-55.0, 0.0)]


def test_categorie_du_groupe_la_plus_fraiche():
    A, B = Drone(1), Drone(2)
    A.see(1, (0.0, 0.0), 100, cat=MOBILE)
    B.see(2, (5.0, 0.0), 300, cat=FIXED)
    _step([A, B], 300)
    _step([A, B], 301)
    (w,) = A.wounded(302)
    assert w.cat == FIXED


def test_priorite_mobile_gardee():
    from swarm_rescue.solutions.agent_slam.brains.enchere import W_PRIO, EnchereBrain
    from swarm_rescue.solutions.agent_slam.world import Wounded
    assert EnchereBrain.priority(Wounded(np.zeros(2), 0, MOBILE), 5000) == W_PRIO


def test_inconnu_perdu_classe_fixe_sans_preuve_de_mouvement():
    tr = Tracker()
    q = tr._new(WOUNDED, (100.0, 0.0), 0)
    q.hist = [(t, 100.0 + (3.0 if t % 2 else -3.0), 0.0, 6.0) for t in range(10)]
    assert q.cat == UNKNOWN and q.lost_cat() == FIXED


def test_fantome_mobile_couloir_etroit():
    """Dans un couloir de 44 px (murs à y = ±22, blessé à 18 px du mur), un rayon du bord du cône touche le mur
    à ~94 px (< d + 25 mais > d + 6) : la marge fixe échoue, GHOST_MOB_MARGIN (6 px) voit la place vide."""
    angles = np.linspace(-math.pi, math.pi, 181, endpoint=False)
    pos = np.array((0.0, 0.0))
    target = np.array((80.0, 4.0))
    r0 = np.full_like(angles, 1e4)
    for k, a in enumerate(angles):
        sa = abs(math.sin(a))
        if sa > 1e-6:
            r0[k] = min(r0[k], 22.0 / sa)
    assert not wf.sees_empty(r0, angles, pos, target, wf.WOUNDED_R)
    assert wf.sees_empty(r0, angles, pos, target, wf.WOUNDED_R, margin=wf.GHOST_MOB_MARGIN)

