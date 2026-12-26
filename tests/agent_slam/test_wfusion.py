"""Fusion des blessés (wfusion.py) : chaque test vise un défaut de l'ancienne fusion (retirée le 2026-12-18)."""
from __future__ import annotations

import math

import numpy as np
from swarm_rescue.solutions.agent_slam import wfusion as wf
from swarm_rescue.solutions.agent_slam.tracks import (DRONE, FIXED, KEEP_N, MOBILE, UNKNOWN, WOUNDED, Track,
                                                       Tracker)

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


def _wall_scene(stub=True):
    """Blessé en (100, 0) et bout de mur juste à côté (105 px, 7 à 15° à droite) ; lidar vu de l'origine."""
    angles = np.linspace(-math.pi, math.pi, 181)
    lidar = np.full(181, np.inf)
    for i, a in enumerate(angles):
        if abs(a) < math.asin(12.0 / 100.0):
            lidar[i] = 100.0 * math.cos(a) - math.sqrt(144.0 - (100.0 * math.sin(a)) ** 2)
        elif stub and -0.26 < a < -0.125:
            lidar[i] = 105.0
    return lidar, angles


def test_blesse_grave_comme_un_mur_garde_ses_points():
    """La carte a gravé le blessé comme un mur, pas le bout de mur d'à côté : le centre reste sur le blessé (avant : ses
    points étaient jetés et la piste naissait sur le bout de mur, F01 g2 et F03 g1)."""
    lidar, angles = _wall_scene()
    tr = Tracker()
    tr.update(0, (0.0, 0.0, 0.0), lidar, angles, _sem(88.0, 0.0), lambda P: P[:, 1] > -13.0)
    (q,) = tr.tracks
    assert math.hypot(q.pos[0] - 100.0, q.pos[1]) < 5.0


def test_le_mur_derriere_ne_tire_pas_le_centre():
    """Blessé collé à un mur : les impacts du mur ne tirent pas le centre, même si la carte ne connaît pas ce mur."""
    angles = np.linspace(-math.pi, math.pi, 181)
    lidar = np.full(181, np.inf)
    for i, a in enumerate(angles):
        if abs(a) < 0.12:
            lidar[i] = 88.0 + 6.0 * abs(a) / 0.12
        elif abs(a) < 0.4:
            lidar[i] = 113.0 / math.cos(a)
    tr = Tracker()
    tr.update(0, (0.0, 0.0, 0.0), lidar, angles, _sem(88.0, 0.0), lambda P: np.zeros(len(P), bool))
    assert abs(tr.tracks[0].pos[0] - 100.0) < 5.0 and abs(tr.tracks[0].pos[1]) < 5.0


def test_le_lidar_seul_ne_confirme_pas():
    """Une seule vue sémantique, puis un petit groupe lidar isolé à sa place : suivie, jamais confirmée."""
    lidar, angles = _wall_scene(stub=False)
    tr = Tracker()
    for t in range(30):
        tr.update(t, (0.0, 0.0, 0.0), lidar, angles, _sem(88.0, 0.0) if t == 0 else np.zeros((0, 4)),
                  lambda P: np.zeros(len(P), bool))
    (q,) = tr.tracks
    assert q.t == 29 and q.n < KEEP_N


def test_absence_au_semantique_contre_un_mur():
    """Place collée à un mur : le lidar s'arrête au mur, le sémantique ne rend rien -> vide. Un blessé vu là : non.
    Un obstacle devant, trop loin : on ne sait pas."""
    angles = np.linspace(-math.pi, math.pi, 181)
    r0 = np.full(181, 105.0)                             # mur 5 px derrière le centre supposé
    target, no = np.array((100.0, 0.0)), np.zeros((0, 4))
    def see(r, sem, p=target):
        return wf.sem_sees_empty(0.0, 0.0, 0.0, r, angles, sem, p)
    assert see(r0, no) is True
    assert see(r0, _sem(88.0, 0.0)) is False
    assert see(np.full(181, 60.0), no) is None
    assert see(np.full(181, 1e4), no, np.array((160.0, 0.0))) is None
    assert see(r0, None) is None


def _ghost_body(tracks, lidar, sem):
    """Le strict nécessaire de Body pour _ghosts."""
    from types import SimpleNamespace as NS

    from swarm_rescue.solutions.agent_slam.body import Body
    from swarm_rescue.solutions.agent_slam.world import World
    b = Body.__new__(Body)
    b.slam = NS(tracker=NS(tracks=tracks))
    b.nav, b.world = NS(pose=NS(theta=0.0)), World(0)
    b.blacklist, b.events, b._empty = [], [], []
    b.hand = NS(forget=lambda gone: None)
    return b, lambda t: NS(t=t, lidar=lidar, sem=sem, carrying=False, angles=np.linspace(-math.pi, math.pi, 181))


def _scene(discs):
    """Ce que voit un drone placé à l'origine : discs [(type, x, y, rayon)] -> (lidar, lignes du sémantique). Le premier
    corps touché arrête le rayon, comme dans le simulateur."""
    def cast(a):
        best = (np.inf, 0)
        for kind, x, y, r in discs:
            along, off = x * math.cos(a) + y * math.sin(a), y * math.cos(a) - x * math.sin(a)
            if along > 0 and abs(off) < r:
                best = min(best, (along - math.sqrt(r * r - off * off), kind))
        return best
    sem = [(k, d, a, 0.0) for a in wf.SEM_ANGLES for d, k in [cast(a)] if k]
    return np.array([cast(a)[0] for a in np.linspace(-math.pi, math.pi, 181)]), np.array(sem).reshape(-1, 4)


R_DRONE = 14.0


def _see(discs, p, **k):
    r, sem = _scene(discs)
    return wf.sem_sees_empty(0.0, 0.0, 0.0, r, np.linspace(-math.pi, math.pi, 181), sem, np.array(p, float), **k)


def test_sur_la_place_ou_avec_un_voisin_elle_est_jugee():
    """Fantôme de M02 : moi sur la place, ou un autre drone à côté d'elle, elle est jugée. En portant, tout près, c'est
    peut-être ma charge : non. Un blessé au contact est vu."""
    assert _see([], (0.0, 0.0)) is True
    assert _see([(DRONE, 30.0, 0.0, R_DRONE), (DRONE, -30.0, 5.0, R_DRONE)], (4.0, 3.0)) is True
    assert _see([(DRONE, 60.0, 30.0, R_DRONE)], (60.0, 0.0)) is True
    assert _see([], (20.0, 0.0), carrying=True) is None
    assert _see([(WOUNDED, 27.0, 0.0, 12.0)], (15.0, 0.0)) is False


def test_blesse_cache_derriere_un_drone_jamais_vide():
    """Un drone au contact d'un vrai blessé (24 px entre les centres) me le cache : on ne sait pas, même avec 10 px
    d'erreur sur la place dans chaque direction (F02 graine 1 : 9 px)."""
    for d in range(60, 126, 5):
        for ex in (-10.0, 0.0, 10.0):
            for ey in (-10.0, 0.0, 10.0):
                v = _see([(DRONE, d - 24.0, 0.0, R_DRONE), (WOUNDED, float(d), 0.0, 12.0)], (d + ex, ey))
                assert v is not True, (d, ex, ey)


def test_plusieurs_drones_autour_d_une_place_vide_le_fantome_tombe():
    """M02 : cinq drones serrés à la place d'un blessé déjà pris, hors radio. Celui du dessus conclut ; dès qu'il est
    parti, chacun des quatre autres conclut aussi, malgré ses voisins."""
    place = np.array((200.0, 100.0))
    drones = [place + d for d in ((2.0, -3.0), (34.0, 0.0), (0.0, 36.0), (-35.0, 4.0), (3.0, -38.0))]
    for i, me in enumerate(drones):
        lidar, sem = _scene([(DRONE, *(p - me), R_DRONE) for j, p in enumerate(drones) if j and j != i])
        b, frame = _ghost_body([], lidar, sem)
        b.world.wounded_rx[(9, 0)] = (0, *place, FIXED, None)
        b.world._wver += 1
        for t in range(1, 20):
            b._ghosts(frame(t), me)
        assert b.world.wounded([], 20) == [] and len(b.world._pub_a) == 1, i


def test_piste_fantome_contre_un_mur_effacee_et_annoncee():
    """Ma piste, encore recalée au lidar à chaque pas, sur un bout de mur : effacée et dite à tous."""
    q = Track(WOUNDED, (100.0, 0.0), 0)
    q.id, q.n, q.cat = 0, KEEP_N, FIXED
    b, frame = _ghost_body([q], np.full(181, 105.0), np.zeros((0, 4)))
    for t in range(1, 8):
        q.t = t
        b._ghosts(frame(t), np.zeros(2))
        assert b.slam.tracker.tracks == [q]
    q.t = 8
    b._ghosts(frame(8), np.zeros(2))
    assert b.slam.tracker.tracks == [] and len(b.world._pub_a) == 1


def test_vrai_blesse_vu_jamais_efface():
    q = Track(WOUNDED, (100.0, 0.0), 0)
    q.id, q.n, q.cat = 0, KEEP_N, FIXED
    b, frame = _ghost_body([q], np.full(181, 88.0), _sem(88.0, 0.0))
    for t in range(1, 40):
        f = frame(t)
        if t % 4:                                         # trois vues vides de suite, puis revu
            f.sem = np.zeros((0, 4))
        b._ghosts(f, np.zeros(2))
    assert b.slam.tracker.tracks == [q]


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
