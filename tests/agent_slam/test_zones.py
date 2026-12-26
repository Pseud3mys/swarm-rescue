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
        self.oranges_rx = {}
        self.deaths_rx = []         # (pas de la coupure, numéro)
        self.empties_rx = []        # (pas, x, y)

    def gates(self, kind):
        return list(self.gates_rx) if kind == "radio" else []

    def wrecks(self):
        return [w[:2] for w in self.wrecks_rx]

    def wreck_discs(self):
        return list(self.wrecks_rx)

    def deaths(self):
        return list(self.deaths_rx)

    def empties(self):
        return list(self.empties_rx)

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
def test_wreck_removed_from_a_list_by_identity():
    """Retirer une épave qui n'est pas la première de la liste : pas de comparaison des tableaux `pos` (exception)."""
    a, b = (Z.Wreck(np.array([x, 0.0]), 0, 0) for x in (1.0, 2.0))
    wrecks = [a, b]
    wrecks.remove(b)
    assert len(wrecks) == 1 and wrecks[0] is a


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


def test_a_still_drone_outside_the_nocom_zone_is_orange_only_with_my_radio():
    """Drone immobile et muet HORS de la NoComZone connue : orange si MA radio marche, jamais sinon."""
    for comm in (True, False):
        z = Zones(FakeSem())
        w = FakeWorld()
        wire(z, w)
        w.gates_rx.append((-130.0, 100.0, -1.0, 0.0))
        for t in range(1, 40):
            z.step(t, (-200.0, 60.0), comm_ok=comm, gps_ok=True, drone_tracks=[track(-60.0, 22.0, t)])
        assert bool(orange(z)) == comm, z.discs


def test_a_radio_cut_heard_before_i_lost_my_radio_stays_orange():
    """Sans radio, les bulles apprises avant (voisin entendu se taire) restent des obstacles."""
    z = Zones(FakeSem())
    for t in range(1, 60):
        if t <= 5:
            z.heard(1, t, (5.0 * t, 0.0), (5.0, 0.0))
        z.step(t, (-100.0, 0.0), comm_ok=t < 15, gps_ok=True)
    assert orange(z)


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


def _still_in_nocom(steps, comm):
    """Un drone arrêté dans la NoComZone connue, regardé `steps` pas ; comm(t) : ma radio. Rend (zones, 1er pas rouge)."""
    z, w = Zones(FakeSem()), FakeWorld()
    wire(z, w)
    w.gates_rx.append((-130.0, 100.0, -1.0, 0.0))
    red = None
    for t in range(1, steps + 1):
        z.step(t, (-100.0, 60.0), comm_ok=comm(t), gps_ok=True, drone_tracks=[track(-250.0, 60.0, t)])
        assert not orange(z)
        if red is None and any(wr.confirmed for wr in z.wrecks):
            red = t
    return z, red


def test_without_radio_a_still_drone_never_turns_red():
    """Sans radio, un vivant arrêté (bouchon) ressemble à un mort : jamais de rouge (F01 graine 2, 2026-12-25)."""
    z, red = _still_in_nocom(1000, lambda t: False)
    assert red is None and not z.discs and not z.confirmed_facts()


def test_steps_seen_without_radio_do_not_count_once_the_radio_is_back():
    """Je ressors : ce que j'ai vu sans radio ne fait pas un rouge au premier pas avec radio."""
    _, red = _still_in_nocom(700, lambda t: t > 400)
    assert red is not None and red - 400 >= Z.NOCOM_OBS_CONFIRM - 1


def test_with_radio_a_still_drone_in_the_nocom_zone_turns_red_after_nocom_confirm():
    """Avec radio, rien ne change : rouge après NOCOM_CONFIRM pas, sans orange avant."""
    _, red = _still_in_nocom(Z.NOCOM_CONFIRM + 30, lambda t: True)
    assert red == Z.NOCOM_CONFIRM + 1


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


def test_witness_waits_on_its_own_side_of_bubble():
    """Le témoin d'une coupure attend de SON côté de la bulle, sans la traverser (d1f0d0f)."""
    z = Zones(FakeSem())
    wire(z, FakeWorld())
    # Drone 1 avance vers +x et se tait en (25, 0) -> bulle centrée en (75, 0).
    # Moi je suis de l'autre côté, en (150, 0) : je dois attendre vers +x (> 75), pas en (-35, 0) !
    for t in range(1, 12):
        if t <= 5:
            z.heard(1, t, (5.0 * t, 0.0), (5.0, 0.0))
        z.step(t, (150.0, 0.0), comm_ok=True, gps_ok=True)
    assert z.watch is not None
    c = np.array(z.suspects[1].ahead(), float)
    assert z.watch["pt"][0] > c[0] + Z.KILL_R


def _alone():
    """Isolé : quatre drones sans nouvelle depuis longtemps (F02, 900 px de la base)."""
    z, w = Zones(FakeSem()), FakeWorld()
    wire(z, w)
    for o in (1, 2, 3, 4):
        w.drones[o] = (10, -900.0, 0.0, "explore", False, True)
    return z, w


def test_an_isolated_drone_marks_a_silent_still_drone_orange_and_watches_it():
    """F02 graines 2 et 3 : isolé (sans nouvelle de personne), il voyait l'épave 15 pas puis entrait dans la zone."""
    z, _ = _alone()
    for t in range(200, 216):
        z.step(t, (150.0, 0.0), comm_ok=True, gps_ok=True, drone_tracks=[_v2(0.0, 0.0, t)])
        assert bool(orange(z)) == (t >= 200 + Z.PRUD_MIN)
    assert z.watch is not None and not any(x.confirmed for x in z.wrecks)


def test_radio_partition_confirms_only_after_the_slow_threshold():
    """Isolé, aucun muet annoncé près de là : rouge à NOCOM_CONFIRM, pas à KILL_CONFIRM."""
    z, _ = _alone()
    red = None
    for t in range(200, 340):
        z.step(t, (150.0, 0.0), comm_ok=True, gps_ok=True, drone_tracks=[_v2(0.0, 0.0, t)])
        if red is None and any(x.confirmed for x in z.wrecks):
            red = t
    assert red is not None and Z.NOCOM_CONFIRM <= red - 200 <= Z.WATCH_T


def test_isolated_but_one_was_last_heard_here_confirms_at_the_normal_threshold():
    z, w = _alone()
    w.drones[1] = (100, -60.0, 0.0, "explore", False, True)
    for t in range(200, 202 + Z.KILL_CONFIRM):
        z.step(t, (150.0, 0.0), comm_ok=True, gps_ok=True, drone_tracks=[_v2(0.0, 0.0, t)])
    assert any(x.confirmed for x in z.wrecks)


def test_a_death_elsewhere_stays_unexplained_whatever_the_number_of_known_wrecks():
    """Un muet est expliqué par une épave proche de LUI, pas parce qu'il y a autant d'épaves que de muets."""
    z, w = Zones(FakeSem()), FakeWorld()
    wire(z, w)
    w.wrecks_rx = [(0.0, 0.0), (900.0, 0.0)]
    w.drones[1] = (10, 20.0, 0.0, "explore", False, True)       # mort dans la première zone
    w.drones[2] = (10, 450.0, 0.0, "explore", False, True)      # loin des deux
    assert z._unexplained_mute([1, 2]) == [2]


def test_a_suspicion_does_not_fade_with_time_only_with_news():
    z, w = Zones(FakeSem()), FakeWorld()
    wire(z, w)
    for t in range(1, 1500):
        if t <= 5:
            w.drones[1] = (t, 0.0, -5.0 * t, "explore", False, True)
            z.heard(1, t, (0.0, -5.0 * t), (0.0, -5.0))
        z.step(t, (-60.0, 60.0), comm_ok=True, gps_ok=True)
    assert 1 in z.suspects and orange(z)
    w.drones[1] = (1500, 300.0, 300.0, "explore", False, True)
    z.step(1500, (-60.0, 60.0), comm_ok=True, gps_ok=True)
    assert 1 not in z.suspects and not orange(z)


def test_an_isolated_drone_makes_no_disc_on_a_drone_it_hears():
    z, w = _alone()
    for t in range(200, 340):
        w.drones[5] = (t, 0.0, 0.0, "explore", False, True)
        z.heard(5, t, (0.0, 0.0), (0.0, 0.0))
        z.step(t, (150.0, 0.0), comm_ok=True, gps_ok=True, drone_tracks=[_v2(0.0, 0.0, t)])
        assert not z.discs


def _cut_then_seen(then):
    """Le voisin 1 se tait au pas 5 en avançant vers -y ; je le vois arrêté 12 pas, puis `then(t)` (sa place ou None)."""
    z, w = Zones(FakeSem()), FakeWorld()
    wire(z, w)
    for t in range(1, 60):
        if t <= 5:
            w.drones[1] = (t, 0.0, -5.0 * t, "explore", False, True)
            z.heard(1, t, (0.0, -5.0 * t), (0.0, -5.0))
        xy = (0.0, -80.0) if 12 <= t < 24 else then(t) if t >= 24 else None
        z.step(t, (-60.0, 60.0), comm_ok=True, gps_ok=True, drone_tracks=[] if xy is None else [_v2(*xy, t)])
    return z


def test_wreck_seen_long_enough_is_confirmed_even_out_of_sight():
    """Un porteur passe, voit l'épave, s'éloigne avant les MUTE_OWN pas de silence (F02 graine 3)."""
    assert any(x.confirmed for x in _cut_then_seen(lambda t: None).wrecks)


def test_a_drone_that_leaves_again_is_not_confirmed():
    z = _cut_then_seen(lambda t: (4.0 * (t - 23), -80.0) if t < 34 else None)
    assert not any(x.confirmed for x in z.wrecks)


def test_witness_on_the_same_side_faces_the_cut():
    """Porte de F02 : de côté, le mur cachait l'épave ; le témoin se met derrière la coupure, dans l'axe."""
    z = Zones(FakeSem())
    wire(z, FakeWorld())
    for t in range(1, 12):
        if t <= 5:
            z.heard(1, t, (0.0, -5.0 * t), (0.0, -5.0))
        z.step(t, (-60.0, 40.0), comm_ok=True, gps_ok=True)
    assert np.allclose(z.watch["pt"], (0.0, -25.0 + Z.WATCH_BACK))


def test_silence_at_220px_still_suspect_when_closing_within_radio_range():
    """Un voisin entendu à 220 px qui se tait en se rapprochant (portée radio 250 px) déclenche un soupçon."""
    z = Zones(FakeSem())
    wire(z, FakeWorld())
    for t in range(1, 12):
        if t <= 5:
            z.heard(1, t, (0.0, 0.0), (5.0, 0.0))          # avance vers +x (vers moi)
        z.step(t, (220.0 - 3.0 * t, 0.0), comm_ok=True, gps_ok=True)
    assert 1 in z.suspects


def test_drones_v2_moving_track_gets_no_orange_disc():
    """Une piste DRONES_V2 avec vitesse Kalman > STILL_V ne produit pas de disque orange même sans radio."""
    z = Zones(FakeSem())
    for t in range(1, 40):
        q = SimpleNamespace(
            pos=np.array((0.8 * t, 0.0)), vel=np.array((0.8, 0.0)),
            t=t, t_sem=t, lost=False, Pk=np.eye(4), n=t,
        )
        z.step(t, (-100.0, 0.0), comm_ok=False, gps_ok=True, drone_tracks=[q])
    assert not orange(z) and not any(wr.confirmed for wr in z.wrecks)


def _v2(x, y, t, v=(0.0, 0.0)):
    return SimpleNamespace(pos=np.array((x, y), float), vel=np.array(v, float), t=t, t_sem=t, lost=False,
                           Pk=np.eye(4), n=t + 10)


def _mute_world():
    """Le drone 1 n'a plus donné de nouvelle depuis le pas 0, là où l'épave est vue."""
    w = FakeWorld()
    w.drones[1] = (0, 0.0, 0.0, None, False, True)
    return w


def test_wreck_confirmed_despite_noisy_speed_estimate():
    """La vitesse estimée d'une épave monte à 0,9 px/pas un pas sur six (bruit, comme mesuré) : elle devient rouge."""
    z = Zones(FakeSem())
    wire(z, _mute_world())
    rng = np.random.default_rng(5)
    for t in range(61, 130):
        x, y = rng.normal(0.0, 1.5, 2)
        z.step(t, (-120.0, 0.0), comm_ok=True, gps_ok=True,
               drone_tracks=[_v2(x, y, t, (0.9, 0.0) if t % 6 == 0 else (0.1, 0.0))])
    assert any(w.confirmed for w in z.wrecks)


def test_slow_roller_never_counts_as_wreck_even_with_underestimated_speed():
    """Un drone qui avance de 0,8 px/pas, vitesse estimée sous STILL_V : le déplacement seul empêche orange et rouge."""
    z = Zones(FakeSem())
    wire(z, _mute_world())
    for t in range(61, 200):
        z.step(t, (-120.0, 0.0), comm_ok=False, gps_ok=True, drone_tracks=[_v2(0.8 * (t - 61), 0.0, t, (0.5, 0.0))])
        assert not orange(z)
    assert not any(w.confirmed for w in z.wrecks)


def test_wreck_confirmed_from_raw_sensors():
    """Bout en bout, capteurs et pose bruités -> Tracker -> Zones : un drone mort vu à 110 px devient rouge."""
    from swarm_rescue.solutions.agent_slam.tracks import DRONE, Tracker
    from tests.agent_slam.test_drones_v2 import LIDAR_A, _scene
    tr, z, rng = Tracker(), Zones(FakeSem()), np.random.default_rng(0)
    c, e = (103.4, 37.4), np.zeros(2)                  # e : erreur de pose lente (σ ~3,5 px)
    w = FakeWorld()
    w.drones[1] = (0, *c, None, False, True)
    wire(z, w)
    for t in range(61, 180):
        lid, sem = _scene([c], rng, noise=2.5)
        e = 0.98 * e + rng.normal(0.0, 0.7, 2)
        tr.update(t, (e[0], e[1], 0.0), lid, LIDAR_A, sem, lambda p: np.zeros(len(p), bool))
        z.step(t, e, comm_ok=True, gps_ok=True, drone_tracks=[q for q in tr.tracks if q.kind == DRONE])
    assert any(k.confirmed for k in z.wrecks)


# ---------------------------------------------------------------------------------------------- fiche par drone (fleet.py)
def _cut(z, w, t_end, seen=None, back=None):
    """Le voisin 1 se tait après le pas 5 (marche vers -y) ; `seen(t)` : où je le vois ; `back` : pas où il reparle."""
    for t in range(1, t_end):
        if t <= 5 or (back is not None and t >= back):
            p = (0.0, -5.0 * t) if t <= 5 else (0.0, -300.0)
            w.drones[1] = (t, *p, "explore", False, True)
            z.heard(1, t, p, (0.0, -5.0) if t <= 5 else (0.0, 0.0))
        xy = seen(t) if seen is not None else None
        z.step(t, (-60.0, 60.0), comm_ok=True, gps_ok=True, drone_tracks=[] if xy is None else [_v2(*xy, t)])


def test_fleet_alive_suspect_dead_then_alive_again():
    z, w = Zones(FakeSem()), FakeWorld()
    wire(z, w)
    _cut(z, w, 5)
    assert z.fleet.state(1) == "vivant" and z.fleet.lost_at(1, 5) is None
    z, w = Zones(FakeSem()), FakeWorld()
    wire(z, w)
    _cut(z, w, 15)
    assert z.fleet.state(1) == "soupconne" and z.fleet.lost_at(1, 15) is None    # trop tôt pour le compter perdu
    z, w = Zones(FakeSem()), FakeWorld()
    wire(z, w)
    _cut(z, w, 60, seen=lambda t: (0.0, -80.0) if t >= 12 else None)
    assert z.fleet.state(1) == "mort" and any(d[3] for d in z.discs)
    assert z.confirmed_facts()[0][2] == 1


def test_red_falls_when_the_dead_speaks_again():
    """Vivant arrêté 12 pas sous mes yeux puis hors de vue : rouge ; il reparle au pas 100 : plus rien."""
    z, w = Zones(FakeSem()), FakeWorld()
    wire(z, w)
    _cut(z, w, 110, seen=lambda t: (0.0, -80.0) if 12 <= t < 24 else None, back=100)
    assert any(e[1] == "épave confirmée" for e in z.log) and not z.discs
    assert z.fleet.state(1) == "vivant"


def test_two_possible_dead_leave_the_wreck_unnamed_and_red_for_good():
    z, w = Zones(FakeSem()), FakeWorld()
    wire(z, w)
    for t in range(1, 120):
        for o, x in ((1, 0.0), (2, 20.0)):
            if t <= 5 or (o == 2 and t >= 100):
                y = -5.0 * t if t <= 5 else -400.0
                w.drones[o] = (t, x, y, "explore", False, True)
                z.heard(o, t, (x, y), (0.0, -5.0))
        z.step(t, (-60.0, 60.0), comm_ok=True, gps_ok=True, drone_tracks=[_v2(0.0, -80.0, t)] if t >= 12 else [])
    assert [f[2] for f in z.confirmed_facts()[:1]] == [None] and any(d[3] for d in z.discs)


def _see(ok):
    return lambda pts: np.array([bool(ok(p)) for p in pts])


def test_orange_expires_after_300_steps_only_if_its_place_was_seen_empty():
    for seen, left in ((lambda p: True, False), (lambda p: p[1] > -100.0, True), (None, True)):
        z, w = Zones(FakeSem()), FakeWorld()
        wire(z, w)
        z.see = _see(seen) if seen is not None else None
        _cut(z, w, Z.ORANGE_T)
        assert orange(z)                                   # jamais avant ORANGE_T, même vu vide
        for t in range(Z.ORANGE_T, Z.ORANGE_T + 50):
            z.step(t, (-60.0, 60.0), comm_ok=True, gps_ok=True)
        assert bool(orange(z)) == left


def test_orange_place_stops_at_the_wall():
    z = Zones(FakeSem())
    z.walls = lambda pts: np.asarray(pts)[:, 1] < -100.0
    pts = [p for _, p in z._strip(Z.Suspect(0.0, 0.0, 0.0, -1.0, 5))]
    assert pts and min(p[1] for p in pts) >= -100.0


def test_a_seen_wreck_is_shared_as_orange_and_lifted_by_a_shared_empty_place():
    a, wa = _alone()
    for t in range(200, 210):
        a.step(t, (150.0, 0.0), comm_ok=True, gps_ok=True, drone_tracks=[_v2(0.0, 0.0, t)])
    assert a.oranges() == [(0.0, 0.0, 200, Z.BLIND_R)]
    b, wb = Zones(FakeSem()), FakeWorld(me=9)
    wire(b, wb)
    wb.oranges_rx[0] = a.oranges()
    b.step(210, (600.0, 0.0), comm_ok=True, gps_ok=True)
    assert orange(b)
    wb.empties_rx = [(300, 3.0, 0.0)]
    b.step(400, (600.0, 0.0), comm_ok=True, gps_ok=True)
    assert orange(b)
    b.step(200 + Z.ORANGE_T + 1, (600.0, 0.0), comm_ok=True, gps_ok=True)
    assert not orange(b)


def test_world_carries_the_name_of_the_dead_the_oranges_and_the_empty_places():
    from swarm_rescue.solutions.agent_slam.world import World
    z, w = Zones(FakeSem()), World(0)
    wire(z, w)
    _cut(z, w, 60, seen=lambda t: (0.0, -80.0) if t >= 12 else None)
    z.empties.append((70, 5.0, 6.0))
    w.note_empties(z.empties)
    other = World(2)
    out = [(k, d, 80) for _, k, d in w.comm_out(80, (0.0, 0.0), "idle", False, [], None, z.confirmed_facts(), z)]
    for k, d, t in out + [(k, d, t) for _, k, d, t in w.meta_out()]:
        other.comm_in(SimpleNamespace(origin=0, key=k, data=d, t=t))
    assert other.wrecks() and other.deaths()[0][1] == 1 and other.empties() == [(70, 5.0, 6.0)]
    other.drones[1] = (100, 0.0, -300.0, "explore", False, True)      # le « mort » reparle : le rouge tombe aussi ici
    assert not other.wrecks()


def test_a_wreck_anywhere_in_the_place_is_never_seen_empty():
    """Un corps n'arrête que les rayons passant à moins de ~8 px de son centre : la maille doit le trouver partout."""
    z = Zones(FakeSem())
    s = Z.Suspect(0.0, 0.0, 0.6, -0.8, 5)
    for pts, spots in ((z._strip(s), [(a * 0.6 + b * 0.8, -a * 0.8 + b * 0.6) for a in range(0, 256, 7) for b in (-36, -13, 0, 5, 33)]),
                       (z._disc((0.0, 0.0)), [(x, y) for x in (-17, -5, 0, 14) for y in (-16, 5, 15)])):
        P = np.array([p for _, p in pts])
        assert all(np.hypot(*(P - w).T).min() < 7.1 for w in spots)


def test_see_free_needs_the_ray_and_its_neighbours_beyond_the_point():
    from swarm_rescue.solutions.agent_slam.body import Body
    ang = np.linspace(-np.pi, np.pi, 181)
    r = np.full(181, 300.0)
    b = SimpleNamespace(_frame=SimpleNamespace(lidar=r, angles=ang), _pose=SimpleNamespace(theta=np.pi / 2),
                        nav=SimpleNamespace(pos=np.array((10.0, 0.0))))
    front = np.array([(10.0, 100.0), (10.0, 280.0)])       # devant (cap +y), puis trop loin
    assert Body._see_free(b, front).tolist() == [True, False]
    r[91] = 95.0                                           # un corps arrête le rayon voisin
    assert not Body._see_free(b, front)[0]


# ---------------------------------------------------------------------------------------------- nom des drones vus
def _named_run(z, steps, off, t0=61, talks=lambda t: True, me=(-120.0, 0.0), body=(0.0, 0.0), extra=lambda t: []):
    """Je vois un drone immobile en `body` ; le voisin 2 s'annonce à `off(t)` px de là. -> premier pas rouge ou None."""
    red = None
    for t in range(t0, t0 + steps):
        if talks(t):
            z.heard(2, t, (body[0] + off(t), body[1]), (0.0, 0.0))
        q = _v2(*body, t)
        q.id = 7
        z.step(t, me, comm_ok=True, gps_ok=True, drone_tracks=[q] + extra(t))
        if red is None and any(w.confirmed for w in z.wrecks):
            red = t
    return red


def test_a_talking_drone_i_follow_is_never_a_wreck_however_wrong_its_position():
    """F01 graine 3, 2026-12-25 : 46 px entre le drone vu et sa position annoncée, un muet ailleurs -> rouge à tort."""
    z = Zones(FakeSem())
    wire(z, _mute_world())
    assert _named_run(z, 200, lambda t: min(6.0 + 0.3 * (t - 61), 60.0)) is None
    assert not orange(z)


def test_a_talking_drone_first_seen_with_a_wrong_position_is_recognised():
    z = Zones(FakeSem())
    wire(z, _mute_world())
    assert _named_run(z, 200, lambda t: 60.0) is None


def test_a_wreck_stays_red_when_the_talking_neighbour_is_seen_elsewhere():
    """Le voisin qui parle est vu à sa place, à 60 px : il n'explique pas le corps immobile."""
    def other(t):
        q = _v2(60.0, 0.0, t)
        q.id = 8
        return [q]
    z = Zones(FakeSem())
    wire(z, _mute_world())
    assert _named_run(z, 80, lambda t: 60.0, extra=other) is not None


def test_a_named_drone_that_goes_silent_can_still_turn_red():
    z = Zones(FakeSem())
    w = _mute_world()
    wire(z, w)
    w.drones[2] = (100, 40.0, 0.0, "explore", False, True)
    red = _named_run(z, 200, lambda t: 40.0, talks=lambda t: t <= 100)
    assert red is not None and red > 100


def test_a_moving_neighbour_does_not_explain_a_still_body():
    z = Zones(FakeSem())
    wire(z, _mute_world())
    red = None
    for t in range(61, 130):
        z.heard(2, t, (-60.0, 60.0), (5.0, 0.0))
        z.step(t, (-120.0, 0.0), comm_ok=True, gps_ok=True, drone_tracks=[_v2(0.0, 0.0, t)])
        red = red or any(w.confirmed for w in z.wrecks)
    assert red


def test_a_wreck_nobody_heard_die_forbids_as_far_as_it_can_have_slid():
    """G01 graine 2 (2026-12-26) : épave à 109 px du bord où il est mort ; deux drones sont morts à ce bord ensuite."""
    from swarm_rescue.solutions.agent_slam.world import World
    z, w = _alone()
    for t in range(200, 210):
        z.step(t, (150.0, 0.0), comm_ok=True, gps_ok=True, drone_tracks=[_v2(0.0, 0.0, t)])
    assert [d[2] for d in orange(z)] == [Z.BLIND_R]
    z.wrecks[0].confirmed = True
    z._discs(210)
    assert [d[2:] for d in z.discs] == [(Z.BLIND_R, True)]
    me, other = World(0), World(2)
    for _, k, d in me.comm_out(210, (0.0, 0.0), "idle", False, [], None, z.confirmed_facts(), None):
        other.comm_in(SimpleNamespace(origin=0, key=k, data=d, t=210))
    assert other.wreck_discs() == [(0.0, 0.0, Z.BLIND_R)] and other.wrecks() == [(0.0, 0.0)]


def test_a_wreck_whose_cut_was_heard_keeps_the_small_disc():
    z, w = Zones(FakeSem()), FakeWorld()
    wire(z, w)
    _cut(z, w, 60, seen=lambda t: (0.0, -80.0) if t >= 12 else None)
    assert z.wrecks[0].confirmed and {d[2] for d in z.discs} == {Z.KILL_R}
