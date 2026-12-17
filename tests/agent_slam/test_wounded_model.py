"""Étape 6 du plan d'unification (docs/AUDIT_UNIFICATION_AGENT_SLAM.md, § 4.3 et § 10) : blessés Present / Absent.

Tests purement unitaires (pas de simulateur) : world.py (Present / Absent en patron P3, matrice d'annulation,
lecture pure et en cache), tracks.py (doublons prioritaires, test de vide multi-rayons), net.py pour le transport."""
from __future__ import annotations

import math

import numpy as np

from swarm_rescue.solutions.agent_slam.net import Net
from swarm_rescue.solutions.agent_slam.tracks import (FIXED, KEEP_N, MOBILE, UNKNOWN, WOUNDED, Track, Tracker,
                                                       lidar_sees_empty)
from swarm_rescue.solutions.agent_slam.world import (R_EMPTY_FAR, R_EMPTY_SITE, R_TAKE, World, drop_cancelled)


# ---------------------------------------------------------------------- outils
class Drone:
    """Un drone réduit à sa mémoire partagée, ses pistes et sa radio (Body._on_absent : mêmes règles)."""

    def __init__(self, me):
        self.me = me
        self.net = Net(me)
        self.world = World(me)
        self.tracks: list = []
        self.world.on_absent = self._on_absent

    def _on_absent(self, a):
        gone = drop_cancelled(self.tracks, a)
        self.tracks = [q for q in self.tracks if all(q is not g for g in gone)]

    def see(self, tid, pos, t, cat=FIXED, n=KEEP_N + 1):
        q = next((q for q in self.tracks if q.id == tid), None)
        if q is None:
            q = Track(WOUNDED, pos, t)
            q.id = tid
            self.tracks.append(q)
        q.pos, q.t, q.cat, q.n, q.lost = np.array(pos, float), t, cat, n, False
        return q

    def publish(self, t):
        self.world.comm_out(t, (0.0, 0.0), "idle", False, self.tracks, None, [])
        for st, key, d, tf in self.world.meta_out():
            self.net.publish(st, key, d, t=tf)

    def wounded(self, t):
        return self.world.wounded(self.tracks, t)


def _step(drones, t, link=True):
    for d in drones:
        d.publish(t)
    pks = {d.me: d.net.build(t) for d in drones}
    for d in drones:
        d.net.ingest([p for o, p in pks.items() if o != d.me] if link else [], t + 1)
        for it in d.net.take_new():
            d.world.comm_in(it)


def _positions(ws):
    return sorted((round(float(w.pos[0])), round(float(w.pos[1]))) for w in ws)


# ---------------------------------------------------------------------- world.py : Present / Absent
def test_take_in_nocom_then_deliver_leaves_no_ghost_after_reconnect():
    """A et B voient W en P1 ; A le saisit sans radio (t=120) et le livre (t=250) ; reconnexion à t=400 :
    plus aucun blessé chez A ni chez B (ni fantôme à P1, ni piste perdue de B qui revient)."""
    A, B = Drone(0), Drone(1)
    P1 = (300.0, 200.0)
    for t in range(0, 60):
        A.see(7, P1, t)
        B.see(3, (P1[0] + 6.0, P1[1] - 4.0), t)
        _step([A, B], t)
    assert len(A.wounded(59)) == 1 and len(B.wounded(59)) == 1
    B.tracks[0].lost = True                              # B s'en va : sa piste reste en mémoire (perdue)
    for t in range(60, 400):
        if t == 120:                                     # A saisit : plus une piste, Absent « taken »
            A.tracks = []
            A.world.apply_absent(t, P1, R_TAKE, "taken")
        _step([A, B], t, link=False)                    # coupure (A en NoComZone) ; livraison à 250 : rien à dire
    assert A.wounded(399) == []
    assert len(B.wounded(399)) == 1                      # B ne sait encore rien
    for t in range(400, 410):
        _step([A, B], t)
    assert A.wounded(409) == [] and B.wounded(409) == []
    assert B.tracks == []                                # la piste perdue de B est tombée avec l'Absent
    for t in range(410, 420):                            # et rien ne revient (pas de résurrection)
        _step([A, B], t)
    assert A.wounded(419) == [] and B.wounded(419) == []


def test_relay_take_pose_retake_converges_empty():
    """Saisie en P1 -> pose en P2 (tag « relais ») -> reprise en P2 par B : P1 et P2 vides, rien de bloquant.
    Variante : P2 à 8 px de P1 (posé presque sur place) : le Present de la pose (plus récent) l'emporte."""
    for P2 in ((520.0, 260.0), (308.0, 200.0)):
        A, B = Drone(0), Drone(1)
        P1 = (300.0, 200.0)
        for t in range(0, 40):
            A.see(1, P1, t)
            B.see(5, P1, t)
            _step([A, B], t)
        B.tracks[0].lost = True
        A.tracks = []
        A.world.apply_absent(40, P1, R_TAKE, "taken")
        for t in range(40, 100):
            _step([A, B], t)
        assert A.wounded(99) == [] and B.wounded(99) == []
        q = A.see(1, P2, 100, cat=UNKNOWN, n=KEEP_N)      # posé exprès (Hand._let_go) : piste remise au sol
        q.tag = "relais"
        for t in range(100, 140):
            _step([A, B], t)
        wb = B.wounded(139)
        assert _positions(wb) == [tuple(round(v) for v in P2)] and wb[0].tag == "relais"
        A.tracks[0].lost = True                          # A est reparti
        B.world.apply_absent(200, P2, R_TAKE, "taken")   # B le reprend
        for t in range(200, 240):
            _step([A, B], t)
        assert A.wounded(239) == [] and B.wounded(239) == []
        assert A.tracks == []


def test_mobile_survives_empty_far_but_not_empty_site():
    """Blessé mobile : une place vue vide de loin ne l'efface pas (il a pu s'écarter) ; une visite sur place, si."""
    A, B = Drone(0), Drone(1)
    P = (100.0, 100.0)
    for t in range(0, 30):
        A.see(2, P, t, cat=MOBILE)
        _step([A, B], t)
    A.tracks[0].lost = True
    B.world.apply_absent(50, P, R_EMPTY_FAR, "empty_far")
    for t in range(50, 70):
        _step([A, B], t)
    assert len(A.wounded(69)) == 1 and len(B.wounded(69)) == 1
    B.world.apply_absent(80, P, R_EMPTY_SITE, "empty_site")
    for t in range(80, 100):
        _step([A, B], t)
    assert A.wounded(99) == [] and B.wounded(99) == []


def test_fixed_ghost_erased_by_empty_far_everywhere():
    A, B = Drone(0), Drone(1)
    P = (-200.0, 50.0)
    for t in range(0, 30):
        A.see(4, P, t, cat=FIXED)
        _step([A, B], t)
    A.tracks[0].lost = True
    B.world.apply_absent(60, (P[0] + 5.0, P[1]), R_EMPTY_FAR, "empty_far")
    for t in range(60, 80):
        _step([A, B], t)
    assert A.wounded(79) == [] and B.wounded(79) == [] and A.tracks == []


def test_absent_does_not_cancel_a_wounded_seen_at_the_same_step_or_later():
    """t_p < t_a strict : un blessé vu au pas de l'Absent (ou après) est un autre, juste à côté, ou revenu."""
    W = World(0)
    q = Track(WOUNDED, (0.0, 0.0), 100)
    q.id, q.n, q.cat = 0, KEEP_N, FIXED
    W.apply_absent(100, (10.0, 0.0), R_TAKE, "taken")
    assert len(W.wounded([q], 100)) == 1
    q.t = 99
    assert W.wounded([q], 101) == []


def test_unconfirmed_track_not_published_and_present_time_is_seen_time():
    W = World(0)
    q = Track(WOUNDED, (0.0, 0.0), 10)
    q.id, q.n = 0, KEEP_N - 1
    W.comm_out(50, (0.0, 0.0), "idle", False, [q], None, [])
    assert [m for m in W.meta_out() if m[1][0] == "w_pres"] == []
    q.n = KEEP_N
    W.comm_out(51, (0.0, 0.0), "idle", False, [q], None, [])
    out = [m for m in W.meta_out() if m[1][0] == "w_pres"]
    assert len(out) == 1 and out[0][3] == 10          # Item.t = pas vu, jamais le pas d'envoi
    W.comm_out(52, (0.0, 0.0), "idle", False, [q], None, [])
    assert [m for m in W.meta_out() if m[1][0] == "w_pres"] == []   # rien de neuf vu : pas republié


def test_wounded_is_pure_and_cached():
    W = World(0)
    q = Track(WOUNDED, (0.0, 0.0), 10)
    q.id, q.n = 0, KEEP_N
    tr = [q]
    a = W.wounded(tr, 20)
    assert W.wounded(tr, 20) is a                        # même pas, mêmes données : en cache
    W.apply_absent(30, (0.0, 0.0), R_TAKE, "taken")
    assert W.wounded(tr, 20) is not a                    # version changée : recalculé
    v, rx = W._wver, dict(W.wounded_rx)
    W.wounded(tr, 31)
    assert W._wver == v and W.wounded_rx == rx           # lecture sans effet de bord


def test_fusion_keeps_most_prudent_category():
    W = World(0)
    from swarm_rescue.solutions.agent_slam.net import Item
    W.comm_in(Item(1, "etat", ("w_pres", 0), 1, (0.0, 0.0, FIXED, None), t=50))
    W.comm_in(Item(2, "etat", ("w_pres", 0), 1, (10.0, 0.0, MOBILE, None), t=40))
    ws = W.wounded([], 60)
    assert len(ws) == 1 and ws[0].cat == MOBILE and float(ws[0].pos[0]) == 0.0


# ---------------------------------------------------------------------- tracks.py
def _empty_scan(n=181):
    angles = np.linspace(-math.pi, math.pi, n, endpoint=False)
    return np.full(n, np.inf), angles


def test_dedup_prefers_active_fresh_track_over_old_lost_one():
    """Doublons < 20 px : une vieille piste perdue ne supprime jamais une piste active fraîche ; la catégorie la plus
    prudente est gardée."""
    tr = Tracker()
    old = tr._new(WOUNDED, (100.0, 0.0), 10)
    old.lost, old.n, old.cat = True, 20, MOBILE
    fresh = tr._new(WOUNDED, (108.0, 0.0), 200)
    fresh.n, fresh.cat = 6, FIXED
    lidar, angles = _empty_scan()
    tr.update(200, (0.0, 0.0, 0.0), lidar, angles, None, lambda P: np.zeros(len(P), bool))
    assert tr.tracks == [fresh]
    assert fresh.cat == MOBILE


def test_lidar_empty_test_uses_the_whole_body_cone():
    """Un corps décalé de quelques px de la place visée : un seul rayon passe à côté, les autres le touchent -> pas vide."""
    n = 720
    angles = np.linspace(-math.pi, math.pi, n, endpoint=False)
    r = np.full(n, np.inf)
    d = 150.0
    body_dir = math.atan2(6.0, d)                         # corps à 6 px à gauche de la place visée
    hit = np.abs(angles - body_dir) < math.atan2(10.0, d)
    r[hit] = d
    r[np.argmin(np.abs(angles))] = np.inf                # le rayon droit vers la place passe à côté
    r0 = np.where(np.isfinite(r), r, 1e4)
    assert not lidar_sees_empty(r0, angles, (0.0, 0.0), (d, 0.0))
    r0[hit] = 1e4
    assert lidar_sees_empty(r0, angles, (0.0, 0.0), (d, 0.0))


def test_seen_carried_erases_only_a_close_track_and_reports_it():
    """Blessé vu porté par un autre : la piste la plus proche à moins de 35 px tombe (taken_now) ; une piste à 60 px
    (un autre blessé) reste."""
    tr = Tracker()
    near = tr._new(WOUNDED, (100.0, 20.0), 10)
    near.n, near.lost = 10, True
    far = tr._new(WOUNDED, (100.0, 80.0), 10)
    far.n, far.lost = 10, True
    lidar, angles = _empty_scan()
    sem = [(float(WOUNDED), math.hypot(100.0, 5.0), math.atan2(5.0, 100.0), 1.0)]
    tr.update(50, (0.0, 0.0, 0.0), lidar, angles, sem, lambda P: np.zeros(len(P), bool))
    assert near not in tr.tracks and far in tr.tracks
    assert len(tr.taken_now) == 1 and tr.taken_now[0][0] == 10


def test_taken_track_is_withdrawn_by_name_even_if_absent_lands_elsewhere():
    """Sans GPS, le repère de l'auteur dérive : l'Absent spatial peut tomber loin de son Present reçu plus tôt. Le
    Present est aussi retiré sous son nom (LWW) dès que la piste disparaît chez son auteur."""
    A, B = Drone(0), Drone(1)
    for t in range(0, 20):
        A.see(9, (0.0, 0.0), t)
        _step([A, B], t)
    assert len(B.wounded(19)) == 1
    A.tracks = []
    A.world.apply_absent(20, (500.0, 500.0), R_TAKE, "taken")     # converti « ailleurs » : ne recouvre rien chez B
    for t in range(20, 30):
        _step([A, B], t)
    assert B.wounded(29) == [] and (0, 9) not in B.world.wounded_rx


def test_carrier_sees_other_carrier_load_even_close():
    """Je porte : un blessé vu porté à 30 px de moi est celui d'un autre porteur (le mien est invisible à mes capteurs,
    invisible_when_grasped). Il doit être dans carried_now, sinon deux porteurs nez à nez se croient chacun face à un
    drone à vide et aucun ne cède (M02 graine 7, 43147b0 : D0 et D5 bloqués ~450 pas)."""
    tr = Tracker()
    lidar, angles = _empty_scan()
    sem = [(float(WOUNDED), 30.0, 0.3, 1.0)]
    tr.update(50, (0.0, 0.0, 0.0), lidar, angles, sem, lambda P: np.zeros(len(P), bool), True)
    assert len(tr.carried_now) == 1
    assert np.linalg.norm(tr.carried_now[0] - 30.0 * np.array((math.cos(0.3), math.sin(0.3)))) < 12.0


# ---------------------------------------------------------------------- visées fantômes (F02 : 21 sur une partie)
def test_mobile_marche_son_ancienne_annonce_tombe_dans_la_fraiche():
    """Un mobile (~1 px/pas) vu en A au pas 100 par D1, puis en B (80 px plus loin) au pas 200 par D2 : même blessé."""
    A, B, C = Drone(1), Drone(2), Drone(3)
    A.see(1, (0.0, 0.0), 100, cat=MOBILE)
    B.see(1, (80.0, 0.0), 200, cat=MOBILE)
    for t in (100, 200, 201):
        _step([A, B, C], t)
    ws = C.wounded(202)
    assert len(ws) == 1 and np.allclose(ws[0].pos, (80.0, 0.0)) and ws[0].t == 200


def test_fixe_deux_annonces_a_80_px_restent_deux_blessés():
    A, B, C = Drone(1), Drone(2), Drone(3)
    A.see(1, (0.0, 0.0), 100, cat=FIXED)
    B.see(1, (80.0, 0.0), 200, cat=FIXED)
    for t in (100, 200, 201):
        _step([A, B, C], t)
    assert len(C.wounded(202)) == 2


def test_mobile_trop_loin_pour_avoir_marche_reste_un_autre():
    A, B, C = Drone(1), Drone(2), Drone(3)
    A.see(1, (0.0, 0.0), 190, cat=MOBILE)           # 10 pas : 50 px au plus, pas 90
    B.see(1, (90.0, 0.0), 200, cat=MOBILE)
    for t in (190, 200, 201):
        _step([A, B, C], t)
    assert len(C.wounded(202)) == 2


def test_taken_couvre_l_annonce_d_un_autre_a_40_px():
    """F02 : annonce d'un autre à 40,3 px de l'endroit de la saisie, ratée par R_TAKE = 40 : fantôme 900 pas."""
    A, B = Drone(1), Drone(2)
    B.see(7, (15.5, 37.2), 100, cat=FIXED)
    _step([A, B], 100)
    A.world.taken(200, (0.0, 0.0))
    _step([A, B], 200)
    _step([A, B], 201)
    assert A.wounded(202) == [] and B.wounded(202) == []


def test_priorite_mobile_decroit_avec_l_age():
    from swarm_rescue.solutions.agent_slam.brains.enchere import STALE_FROM, STALE_TO, W_PRIO, EnchereBrain
    from swarm_rescue.solutions.agent_slam.world import Wounded
    w = lambda cat, t: Wounded(np.zeros(2), t, cat)
    assert EnchereBrain.priority(w(MOBILE, 1000), 1000) == W_PRIO
    assert EnchereBrain.priority(w(MOBILE, 1000), 1000 + STALE_FROM) == W_PRIO
    assert 0 < EnchereBrain.priority(w(MOBILE, 1000), 1000 + (STALE_FROM + STALE_TO) // 2) < W_PRIO
    assert EnchereBrain.priority(w(MOBILE, 1000), 1000 + STALE_TO) == 0.0
    assert EnchereBrain.priority(w(FIXED, 0), 5000) == W_PRIO
