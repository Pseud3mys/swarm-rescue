"""Tests unitaires de agent_slam/zones.py (docs/AUDIT_UNIFICATION_AGENT_SLAM.md, étape 5), sans simulateur."""
from __future__ import annotations

from types import SimpleNamespace

import numpy as np

from swarm_rescue.solutions.agent_slam import zones as Z
from swarm_rescue.solutions.agent_slam.semantic_comm import zcell_of
from swarm_rescue.solutions.agent_slam.zones import Zones


def track(x, y, t):
    """Piste de drone vue au sémantique à ce pas."""
    return SimpleNamespace(lost=False, t=t, t_sem=t, pos=np.array((x, y), float))


class FakeSem:
    """La part de SemanticMap que Zones lit : cellules « sans signal » (canal zcell : les miennes et celles reçues)."""

    def __init__(self):
        self._zc = {"radio": set(), "gps": set()}

    def zone_inside(self, kind, pos, inside):
        if inside:
            self._zc[kind].add(zcell_of(pos))

    def zcells(self, kind):
        return self._zc[kind]

    def add_in(self, x, y, kind="radio"):
        """Cellule reçue d'un autre drone."""
        self._zc[kind].add(zcell_of((x, y)))

    def zone_cross(self, *a):
        pass


class FakeWorld:
    """La part de World que Zones lit (crochet remote)."""

    def __init__(self, me=0):
        self.me = me
        self.drones = {}            # origine -> (pas, x, y, mission, porte, gps)
        self.gates_rx = []          # (x, y, ux, uy) radio
        self.suspects_rx = {}
        self.wrecks_rx = []

    def gates(self, kind):
        return list(self.gates_rx) if kind == "radio" else []

    def wrecks(self):
        return list(self.wrecks_rx)

    def mute(self, t):
        return [o for o, d in self.drones.items() if t - d[0] > 60]

    def alive_at(self, x, y, r, since, r_nogps=None):
        rn = r if r_nogps is None else max(r, r_nogps)
        return any(d[0] >= since and np.hypot(d[1] - x, d[2] - y) < (r if d[5] else rn) for d in self.drones.values())


def wire(z, w):
    z.remote = w
    z.missing = w.mute
    z.news = lambda o: w.drones.get(o, (-1,))[0]
    z.alive = w.alive_at


def orange(z):
    return [d for d in z.discs if not d[3]]


# ---------------------------------------------------------------------------------------------- NoComZone (M02)
def test_colleagues_stopping_inside_a_known_nocom_zone_make_no_orange_disc():
    """3 drones dans une NoComZone 414 x 254 (celle de MapMedium02) avec des arrêts de 30 pas : aucun disque orange."""
    sem = FakeSem()
    z = Zones(sem)
    w = FakeWorld()
    wire(z, w)
    w.gates_rx.append((-130.0, 100.0, -1.0, 0.0))           # entrée est, vers l'ouest (partagée par un autre)
    # zone vraie : x [-539, -125], y [-32, 222]. Un collègue y est déjà passé : ses points « sans radio » reçus.
    for x in range(-140, -520, -20):
        for y in (0.0, 100.0, 200.0):
            sem.add_in(float(x), y)
    stops = {1: (-300.0, 10.0), 2: (-450.0, 190.0), 3: (-200.0, 150.0)}
    for t in range(1, 200):
        me = (-250.0 - (t % 50), 100.0)
        tr = []
        for o, (x, y) in stops.items():
            moving = (t // 30 + o) % 2 == 0                    # 30 pas arrêté, 30 pas en marche
            tr.append(track(x + (3.0 * (t % 30) if moving else 0.0), y, t))
        z.step(t, me, comm_ok=False, gps_ok=True, drone_tracks=tr)
        assert not orange(z), (t, z.discs)
    assert not any(wr.confirmed for wr in z.wrecks)


def test_a_still_drone_just_outside_the_nocom_zone_stays_cautious():
    """Sans radio, un drone immobile HORS de la NoComZone connue (KillZone voisine, M02) garde son disque orange."""
    z = Zones(FakeSem())
    w = FakeWorld()
    wire(z, w)
    w.gates_rx.append((-130.0, 100.0, -1.0, 0.0))
    for t in range(1, 40):
        z.step(t, (-200.0, 60.0), comm_ok=False, gps_ok=True, drone_tracks=[track(-60.0, 22.0, t)])
    assert orange(z), z.discs


def test_the_nocom_model_learns_from_inside_points():
    sem = FakeSem()
    z = Zones(sem)
    assert not z.nocom.contains((500.0, 500.0))
    sem.add_in(500.0, 500.0)
    sem.zone_inside("radio", (900.0, 900.0), False)                # avec radio : rien
    z.nocom.sync()
    assert z.nocom.contains((510.0, 505.0))
    assert not z.nocom.contains((900.0, 900.0))
    assert z.nocom.heading_into((440.0, 500.0), (1.0, 0.0))
    assert not z.nocom.heading_into((440.0, 500.0), (-1.0, 0.0))


# ---------------------------------------------------------------------------------------------- KillZone
def _death(z, w, o, start, u, slide, t0, t_death, me):
    """Le voisin o marche de start selon u, se tait à t_death (mort) et glisse de `slide` px : épave immobile."""
    start, u = np.asarray(start, float), np.asarray(u, float)
    for t in range(t0, t_death + 60):
        if t <= t_death:
            p = start + 5.0 * (t - t0) * u
            z.heard(o, t, p, 5.0 * u)
            if t % 10 == 0:
                w.drones[o] = (t, p[0], p[1], "explore", False, True)
            tr = []
        else:
            cut = start + 5.0 * (t_death - t0) * u
            tr = [track(*(cut + slide * u), t)] if t > t_death + 3 else []
        z.step(t, me, comm_ok=True, gps_ok=True, drone_tracks=tr)
    return start + 5.0 * (t_death - t0) * u


def test_a_slide_gives_one_wreck_a_red_capsule_and_a_second_death_is_still_confirmed():
    z = Zones(FakeSem())
    w = FakeWorld()
    wire(z, w)
    w.drones[2] = (0, 900.0, 900.0, "explore", False, True)
    cut = _death(z, w, 1, (-100.0, 0.0), (1.0, 0.0), 200.0, 30, 50, me=(-150.0, 60.0))
    assert len(z.wrecks) == 1 and z.wrecks[0].confirmed, z.wrecks
    reds = [d for d in z.discs if d[3]]
    assert len(reds) >= 3                                      # épave + capsule de la coupure à l'épave
    assert min(np.hypot(d[0] - cut[0], d[1] - cut[1]) for d in reds) <= Z.KILL_R + 1.0
    assert len(z.confirmed_points()) == len(reds)
    # 2e mort, ailleurs, sans soupçon (pas entendue) : un muet de plus que les morts connues
    w.drones[2] = (95, 600.0, 300.0, "explore", False, True)
    t1 = 140
    for t in range(t1, t1 + 160):
        z.step(t, (500.0, 250.0), comm_ok=True, gps_ok=True, drone_tracks=[track(640.0, 300.0, t)])
    assert sum(wr.confirmed for wr in z.wrecks) == 2, [(wr.pos, wr.confirmed) for wr in z.wrecks]


def test_a_wreck_in_front_of_a_nocom_entry_is_kept_and_confirmed():
    """Épave immobile à 40 px devant une entrée sans radio (côté radio) : ni effacée ni prise pour un drone garé."""
    z = Zones(FakeSem())
    w = FakeWorld()
    wire(z, w)
    w.gates_rx.append((0.0, 0.0, 1.0, 0.0))                   # entrée vers +x
    _death(z, w, 1, (-40.0, -150.0), (0.0, 1.0), 30.0, 10, 34, me=(-200.0, 0.0))
    for t in range(94, 200):
        z.step(t, (-200.0, 0.0), comm_ok=True, gps_ok=True, drone_tracks=[track(-40.0, 0.0, t)])
    assert len(z.wrecks) == 1 and z.wrecks[0].confirmed
    assert any(d[3] for d in z.discs)


def _enter(z, lat):
    for t in range(1, 40):
        if t <= 10:
            z.heard(1, t, (-60.0 + 5.0 * t, lat), (5.0, 0.0))  # se tait à 10 px de l'entrée, en y entrant
        z.step(t, (-150.0, 0.0), comm_ok=True, gps_ok=True)


def test_a_drone_entering_the_nocom_zone_is_not_a_suspect():
    z = Zones(FakeSem())
    w = FakeWorld()
    wire(z, w)
    w.gates_rx.append((0.0, 0.0, 1.0, 0.0))
    _enter(z, 60.0)                                             # dans le lobe du passage connu
    assert 1 not in z.suspects


def test_a_drone_entering_far_from_the_known_gate_is_explained_by_shared_inside_points():
    """2e drone qui entre à 110 px de l'axe du passage connu (zone plus large que le lobe) : les points « sans
    radio » partagés par ceux qui y sont déjà allés l'expliquent."""
    sem = FakeSem()
    z = Zones(sem)
    w = FakeWorld()
    wire(z, w)
    w.gates_rx.append((0.0, 0.0, 1.0, 0.0))
    _enter(z, 110.0)
    assert 1 in z.suspects                                      # rien ne dit que la zone va jusque-là
    sem2 = FakeSem()
    for x in range(10, 200, 20):
        sem2.add_in(float(x), 110.0)
    z2 = Zones(sem2)
    w2 = FakeWorld()
    wire(z2, w2)
    w2.gates_rx.append((0.0, 0.0, 1.0, 0.0))
    _enter(z2, 110.0)
    assert 1 not in z2.suspects


def test_a_mute_drone_last_announced_before_the_edge_is_explained():
    """Dernière position relayée 60 px avant le bord (DRONE_EVERY = 10 pas) en marche vers la zone : pas un muet
    inexpliqué (plus de zone orange après 60 pas)."""
    z = Zones(FakeSem())
    w = FakeWorld()
    wire(z, w)
    w.gates_rx.append((0.0, 0.0, 1.0, 0.0))
    w.drones[1] = (10, -95.0, 0.0, "explore", False, True)
    z.heard(1, 10, (-95.0, 0.0), (6.0, 0.0))
    assert z._unexplained_mute([1]) == []


# ---------------------------------------------------------------------------------------------- NoGPS, soupçons
def test_a_suspect_is_lifted_by_a_living_drone_ahead_without_gps():
    z = Zones(FakeSem())
    w = FakeWorld()
    wire(z, w)
    for t in range(1, 12):
        if t <= 5:
            z.heard(1, t, (5.0 * t, 0.0), (5.0, 0.0), gps_ok=False)
        z.step(t, (-100.0, 0.0), comm_ok=True, gps_ok=False)
    assert 1 in z.suspects
    s = z.suspects[1]
    ax, ay = s.ahead()
    z.heard(3, 12, (ax + 70.0, ay), (0.0, 0.0), gps_ok=False)  # vivant à 70 px du point devant (dérive sans GPS)
    z.step(12, (-100.0, 0.0), comm_ok=True, gps_ok=False)
    assert 1 not in z.suspects


def test_a_silence_is_judged_once_and_not_after_my_own_radio_cut():
    z = Zones(FakeSem())
    for t in range(1, 6):
        z.heard(1, t, (5.0 * t, 0.0), (5.0, 0.0))
        z.step(t, (-100.0, 0.0), comm_ok=True, gps_ok=True)
    z.step(6, (-100.0, 0.0), comm_ok=False, gps_ok=True)       # ma radio coupe : son silence ne prouve rien
    for t in range(7, 20):
        z.step(t, (-100.0, 0.0), comm_ok=True, gps_ok=True)
    assert 1 not in z.suspects


def test_wreck_hysteresis_keeps_observation_under_jitter():
    z = Zones(FakeSem())
    for t in range(1, 40):
        jitter = 22.0 if t % 2 else 0.0                          # bruit < STILL_R : même épave, observation cumulée
        z.step(t, (-300.0, 0.0), comm_ok=False, gps_ok=True, drone_tracks=[track(100.0 + jitter, 0.0, t)])
    assert len(z.wrecks) == 1 and z.wrecks[0].obs >= 30


def test_a_long_still_drone_in_the_nocom_zone_turns_red_only_after_nocom_confirm():
    """Un drone vivant coincé 300 pas dans la NoComZone n'est pas confirmé mort ; un mort l'est après NOCOM_CONFIRM."""
    sem = FakeSem()
    z = Zones(sem)
    w = FakeWorld()
    wire(z, w)
    w.gates_rx.append((-130.0, 100.0, -1.0, 0.0))
    for t in range(1, Z.NOCOM_CONFIRM + 30):
        z.step(t, (-250.0, 100.0), comm_ok=False, gps_ok=True, drone_tracks=[track(-330.0, 60.0, t)])
        if t == 300:
            assert not any(wr.confirmed for wr in z.wrecks)
        assert not orange(z)
    assert any(wr.confirmed for wr in z.wrecks)


def test_stillness_restarts_after_the_drone_was_out_of_sight():
    """Un drone vu immobile, perdu de vue, puis revu à la même place : l'absence ne compte pas comme immobilité
    (MapMedium02 graine 11 : rouges sur des drones immobiles depuis 12 à 40 pas seulement)."""
    z = Zones(FakeSem())
    for t in range(1, 100):
        z.step(t, (-300.0, 0.0), comm_ok=False, gps_ok=True, drone_tracks=[track(100.0, 0.0, t)])
    for t in range(100, 140):                                   # 40 pas hors de vue (< NOCOM_PRUD_LIFE : gardée)
        z.step(t, (-300.0, 0.0), comm_ok=False, gps_ok=True, drone_tracks=[])
    for t in range(140, 180):
        z.step(t, (-300.0, 0.0), comm_ok=False, gps_ok=True, drone_tracks=[track(100.0, 0.0, t)])
    assert len(z.wrecks) == 1 and z.wrecks[0].t_first >= 140
    assert not any(wr.confirmed for wr in z.wrecks)


def test_a_suspect_is_lifted_when_a_drone_body_already_crossed_the_point_ahead():
    """COV_BODY (since_t = 0) : un corps de drone est passé au point devant la coupure, là n'est pas une KillZone.
    Ailleurs (corps passé seulement derrière, là où le muet marchait), le soupçon reste."""
    def run(visited):
        z = Zones(FakeSem())
        wire(z, FakeWorld())
        z.body_visited = lambda xy, since: visited(xy) and since == 0
        for t in range(1, 12):
            if t <= 5:
                z.heard(1, t, (5.0 * t, 0.0), (5.0, 0.0))
            z.step(t, (-100.0, 0.0), comm_ok=True, gps_ok=True)
        return z
    assert 1 in run(lambda xy: xy[0] < 50.0).suspects            # corps passés jusqu'au point de coupure + 25 px
    assert 1 not in run(lambda xy: True).suspects                # corps déjà passé devant : levé


# ---------------------------------------------------------------------------------------------- V2 : état de vie
def _v2_run(monkeypatch, path, comm=False, inside_cells=()):
    """Un drone seul (sans radio par défaut) regarde une piste de drone suivre `path` : -> (zones, vie)."""
    from swarm_rescue.solutions.agent_slam.cibles import VieDrones
    monkeypatch.setattr(Z, "V2", True)
    sem = FakeSem()
    for x, y in inside_cells:
        sem.add_in(x, y)
    z = Zones(sem)
    z.vie = VieDrones()
    q = SimpleNamespace(id=5, kind=3, lost=False, t=0, t_sem=0, pos=np.zeros(2), vel=np.zeros(2))
    for t, p in enumerate(path):
        q.pos, q.t, q.t_sem = np.array(p, float), t, t
        z.vie.update(t, [q])
        z.step(t, np.array((0.0, -150.0)), comm, True, [q])
    return z


def _glide_path(v0=5.0, before=25, n=100):
    pts, x, v = [], 0.0, v0
    for _ in range(before):
        x += v0
        pts.append((x, 0.0))
    for _ in range(n):
        v *= 0.95
        x += v
        pts.append((x, 0.0))
    return pts


def test_v2_glissade_vue_rouge_seul_sans_radio_meme_dans_la_zone_sans_radio(monkeypatch):
    """G01 : l'observateur est sans radio et l'épave est au bord de la zone sans radio connue : rouge quand même,
    avec la capsule depuis le point de mort."""
    path = _glide_path()
    z = _v2_run(monkeypatch, path, inside_cells=[(p[0], 0.0) for p in path[::5]])
    conf = [w for w in z.wrecks if w.confirmed]
    assert len(conf) == 1 and conf[0].cut is not None
    assert any(c for *_, c in z.discs)


def test_v2_vivant_arrete_puis_repart_pas_de_rouge(monkeypatch):
    pts, x = [], 0.0
    for v in [5.0] * 30 + [0.0] * 40 + [5.0] * 30:
        x += v
        pts.append((x, 0.0))
    z = _v2_run(monkeypatch, pts)
    assert not any(w.confirmed for w in z.wrecks)
    assert not z.discs                                   # repart : l'orange est levé


def test_v2_arret_sans_preuve_orange_puis_rouge_par_immobilite(monkeypatch):
    """Décision d'Alexandre (2026-12-19) : sans radio, l'immobilité seule donne le rouge après RED_STILL_OBS pas
    observés ; l'orange vient après ORANGE_OBS pas."""
    pts = [(100.0, 0.0)] * (Z.RED_STILL_OBS + 40)
    z = _v2_run(monkeypatch, pts[:Z.ORANGE_OBS + 15])
    assert z.discs and not z.discs[0][3] and not any(w.confirmed for w in z.wrecks)    # orange (doute)
    z2 = _v2_run(monkeypatch, pts)
    assert any(w.confirmed for w in z2.wrecks)
    monkeypatch.setattr(Z, "RED_BY_STILL", False)                # l'ancien réglage : orange seulement
    z3 = _v2_run(monkeypatch, pts)
    assert not any(w.confirmed for w in z3.wrecks)


def test_v2_immobile_avec_radio_sans_muet_jamais_rouge(monkeypatch):
    """Avec radio, l'immobilité ne donne le rouge que s'il manque quelqu'un (règle d'essaim) : un drone garé dans une
    zone sans radio, vu par un drone qui a la radio, reste orange."""
    z = _v2_run(monkeypatch, [(100.0, 0.0)] * (Z.RED_STILL_OBS + 40), comm=True)
    assert not any(w.confirmed for w in z.wrecks)


def test_v2_preuve_de_vie_leve_une_epave_parmi_plusieurs(monkeypatch):
    """Retirer l'épave d'une piste revenue vivante quand une autre épave possible existe (Wreck porte des tableaux)."""
    from swarm_rescue.solutions.agent_slam.cibles import VieDrones
    monkeypatch.setattr(Z, "V2", True)
    z = Zones(FakeSem())
    z.vie = VieDrones()
    a = SimpleNamespace(id=1, kind=3, lost=False, t=0, t_sem=0, pos=np.zeros(2), vel=np.zeros(2))
    b = SimpleNamespace(id=2, kind=3, lost=False, t=0, t_sem=0, pos=np.array((300.0, 0.0)), vel=np.zeros(2))
    x = 0.0
    for t in range(120):
        a.t = b.t = a.t_sem = b.t_sem = t
        if t >= Z.RED_STILL_OBS - 20:          # repart avant le rouge
            x += 5.0                                    # a repart : vivant
        a.pos = np.array((x, 0.0))
        z.vie.update(t, [a, b])
        z.step(t, np.array((0.0, -150.0)), False, True, [a, b])
    assert len(z.wrecks) == 1 and abs(z.wrecks[0].pos[0] - 300.0) < 1.0


def test_v2_orange_de_glissade_couvre_le_trait_jusqu_au_point_de_mort(monkeypatch):
    """MapKill04 : l'épave glisse ~170 px au-delà de la zone mortelle ; l'orange doit couvrir le trait, pas seulement
    l'épave (sinon les suivants meurent au début du trait sans rien voir)."""
    path = _glide_path(v0=8.0, n=40)                 # vue pendant la glissade, coupée avant le rouge
    z = _v2_run(monkeypatch, path)
    w = [w for w in z.wrecks if w.glide]
    assert len(w) == 1 and not w[0].confirmed and w[0].orange and w[0].cut is not None
    xs = [x for x, y, r, c in z.discs if not c]
    assert min(xs) - Z.KILL_R <= 25 * 8.0 + 5.0      # le bord du premier disque atteint la vraie mort (x = 200)
    assert w[0].pos[0] - Z.KILL_R > 25 * 8.0 + 5.0   # ce que le seul disque de l'épave ne faisait pas


def test_v2_temoin_reste_pour_valider_un_orange_sans_radio(monkeypatch):
    """MapKill04 g8 : l'observateur sans radio voyait l'orange et faisait demi-tour : jamais de rouge. Il reste."""
    z = _v2_run(monkeypatch, _glide_path(v0=8.0, n=40))
    w = [w for w in z.wrecks if w.orange]
    assert len(w) == 1 and not w[0].confirmed
    assert z.watch is not None and "w" in z.watch


def test_v2_orange_vite_sur_un_drone_immobile_vu_en_arrivant(monkeypatch):
    """Une épave déjà immobile vue pour la première fois : orange après ORANGE_OBS pas observés (10 depuis le
    2026-12-19, choix d'Alexandre contre la mitraillette d'oranges ; 1 avant)."""
    z = _v2_run(monkeypatch, [(100.0, 0.0)] * (Z.ORANGE_OBS + 8))      # 4 mesures pour juger une piste neuve
    assert any(w.orange for w in z.wrecks)


def test_v2_drone_vu_rouler_puis_arrete_orange_lent(monkeypatch):
    """MapKill04 g8 : un témoin arrêté au milieu du couloir passait orange en 3 pas pour celui qui le suivait."""
    pts = [(5.0 * i, 0.0) for i in range(30)] + [(150.0, 0.0)] * 30
    z = _v2_run(monkeypatch, pts)
    assert not any(w.orange for w in z.wrecks)


def test_v2_temoin_range_a_droite_et_bat(monkeypatch):
    z = _v2_run(monkeypatch, _glide_path(v0=8.0, n=40))  # observateur en (0, -150)
    W = z.watch
    a, b = z.watch_spot(W["t0"]), z.watch_spot(W["t0"] + Z.WATCH_BEAT)
    u = (W["aim"] - W["pt"]) / np.linalg.norm(W["aim"] - W["pt"])
    r = np.array((u[1], -u[0]))
    assert abs(float((a - W["pt"]) @ r) - Z.WATCH_SIDE) < 1e-6
    assert abs(float(np.linalg.norm(a - b)) - Z.WATCH_BEAT_D) < 1e-6


def test_v2_pas_d_epave_possible_au_centre_de_secours(monkeypatch):
    """M02 : les drones garés au centre de secours, dans la zone sans radio, passaient orange (1/3 des faux)."""
    from swarm_rescue.solutions.agent_slam.cibles import VieDrones
    monkeypatch.setattr(Z, "V2", True)
    z = Zones(FakeSem())
    z.vie = VieDrones()
    z.rescue_pos = np.array((120.0, 0.0))
    q = SimpleNamespace(id=5, kind=3, lost=False, t=0, t_sem=0, pos=np.array((100.0, 0.0)), vel=np.zeros(2))
    for t in range(100):
        q.t = q.t_sem = t
        z.vie.update(t, [q])
        z.step(t, np.array((0.0, -150.0)), False, True, [q])
    assert not z.wrecks and not z.discs


def test_orange_cap_ralentit_devant_un_orange():
    """Demande d'Alexandre (2026-12-19) : on n'arrive pas à pleine vitesse sur un disque orange devant soi."""
    from swarm_rescue.solutions.agent_slam import base as B
    disc = [(200.0, 0.0, 60.0)]
    far = B.orange_cap((0.0, 0.0), (10.0, 0.0), disc)                 # bord à 140 px : hors de portée
    assert far is None
    near = B.orange_cap((80.0, 0.0), (10.0, 0.0), disc)               # bord à 60 px, en face
    assert near is not None and B.ORANGE_V_MIN < near < B.V_MAX
    edge = B.orange_cap((139.0, 0.0), (10.0, 0.0), disc)
    assert abs(edge - B.ORANGE_V_MIN) < 0.2
    assert B.orange_cap((80.0, 0.0), (-10.0, 0.0), disc) is None      # je m'en éloigne : pas de plafond
