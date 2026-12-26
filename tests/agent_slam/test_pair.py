"""Portage à deux (pair.py) : un seul drone finit par livrer, quel que soit le moment où l'aide accroche ou se tait.

Deux `Pair` reliés par une radio d'un pas de retard ; les mains et la conduite sont remplacées par des doublures."""
from types import SimpleNamespace

import numpy as np
import pytest

from swarm_rescue.solutions.agent_slam.brains.auction import HELP
from swarm_rescue.solutions.agent_slam.brains.enchere import HELP_LEAVE, EnchereBrain
from swarm_rescue.solutions.agent_slam.missions import IDLE
from swarm_rescue.solutions.agent_slam.pair import (AHEAD, FRESH, HANDOFF, NOBODY, ON_WAY, PICK_KEEP, STALL_FREE,
                                                    STALL_T, V_HELP, Pair)
from swarm_rescue.solutions.agent_slam.pilots import Load
from swarm_rescue.solutions.agent_slam.tracks import DRONE

CARRIER, HELPER = 9, 3


class _Hand:
    def __init__(self):
        self.state, self.mode, self.pair_hold, self.handoff = "porte", "secours", False, None
        self.target, self.left, self.stall = np.array((0.0, 0.0)), 1000.0, 0

    def _route_left(self):
        return self.left, None

    def load(self):
        return np.array((self.left + 28.0, 0.0))

    def hand_off(self, t):
        self.handoff, self.state = t, "ecart"


class _Drone:
    """Un drone sur l'axe x, le centre de secours en 0 ; `holds` : sa pince tient le blessé."""

    def __init__(self, me, holds, x):
        self.sent, self.holds, self.comm_ok = [], holds, True
        nav = SimpleNamespace(pos=np.array((x, 0.0)), path=None, load=None, pair=False,
                              pose=SimpleNamespace(theta=np.pi, vx=0.0, vy=0.0), request_replan=lambda t: None)
        self.body = SimpleNamespace(
            me=me, kind=IDLE, nav=nav, hand=_Hand(), events=[], brain=EnchereBrain(), budget=None, t=0,
            request_replan=lambda *a: None,
            net=SimpleNamespace(publish=lambda st, key, data, t=None, ttl=None: self.sent.append((key, data))),
            zones=SimpleNamespace(fleet=SimpleNamespace(lost_at=lambda o, t: None), neigh={}),
            slam=SimpleNamespace(to_mine=lambda o, p: np.array(p, float), tracker=SimpleNamespace(carried_now=[])))
        self.pair = Pair(self.body)

    def frame(self, t):
        return SimpleNamespace(t=t, carrying=self.holds, comm_ok=self.comm_ok, sem=np.zeros((35, 4), np.float32),
                               lidar=None, angles=None)


def _bid(d, t, who, cost, kind=HELP, key=CARRIER):
    """Le drone d entend l'offre de `who`."""
    d.body.brain.bids[who] = (t, kind, key, 0.0, 0.0, cost)


class _Duo:
    def __init__(self, left, partner=None):
        self.t, self.C, self.H = 100, _Drone(CARRIER, True, left), _Drone(HELPER, False, left + 55.0)
        self.C.pair.partner = partner
        self.H.pair.helping, self.H.pair.state = CARRIER, "glisse"
        self.left, self.helper_out = left, None
        self.C.pair.offers[HELPER] = (self.t, CARRIER, 1)
        self.carrier_only()                                     # première annonce
        self.radio()

    def carrier_only(self):
        c = self.C
        c.body.hand.left, c.body.nav.pos = self.left, np.array((self.left, 0.0))
        c.body.nav.path = [np.array((x, 0.0)) for x in np.linspace(self.left, 0.0, 30)]
        if c.holds or c.pair.announced:                        # comme Body.act
            c.pair.carrier_step(c.frame(self.t))
        if c.body.hand.state == "ecart":
            c.holds = False

    def radio(self):
        up = self.C.comm_ok and self.H.comm_ok
        for a, b, hear in ((self.C, self.H, "heard_carrier"), (self.H, self.C, "heard_helper")):
            msgs, a.sent[:] = list(a.sent), []
            for _, data in msgs if up else ():
                getattr(b.pair, hear)(SimpleNamespace(origin=a.body.me, data=data))

    def step(self, v=3.0):
        self.t += 1
        self.left -= v
        self.H.body.nav.pos = np.array((self.left + 55.0, 0.0))
        self.carrier_only()
        if self.H.pair.helping is not None and self.H.holds:
            out = self.H.pair.help_step(self.H.frame(self.t))
            if out is None:
                self.helper_out = "livre"                       # la main de l'aide reprend, pince fermée
            elif not out[3]:
                self.H.holds, self.helper_out = False, "ouvre"
        self.radio()

    def owners(self):
        """Ceux qui tiennent pour livrer (l'aide qui pousse encore pour le porteur ne compte pas)."""
        return int(self.C.holds) + int(self.H.holds and self.H.pair.helping is None)


@pytest.mark.parametrize("left", [350.0, 250.0, HANDOFF + 90.0, HANDOFF + 20.0, HANDOFF - 20.0])
@pytest.mark.parametrize("partner", [HELPER, None])
def test_one_owner_whenever_the_helper_grasps(left, partner):
    """M02 g11 (24/12) : l'aide accroche juste après que le porteur l'a jugée « trop tard ». Il doit la reconnaître,
    lâcher à HANDOFF, et elle finit seule."""
    d = _Duo(left, partner)
    d.H.holds = True
    while d.left > 5.0:
        d.step()
        assert d.owners() == 1 or (d.owners() == 0 and d.C.body.hand.handoff is not None
                                   and d.t - d.C.body.hand.handoff <= 2)         # l'annonce met un pas ou deux
    assert not d.C.holds and d.H.holds and d.helper_out == "livre"


def test_carrier_keeps_pulling_until_handoff_without_a_grasp():
    """Pas de « trop tard » : l'aide qui n'a pas encore accroché reste l'aide jusqu'à HANDOFF."""
    d = _Duo(HANDOFF + 150.0, HELPER)
    while d.left > HANDOFF + 5.0:
        d.C.pair.offers[HELPER] = (d.t, CARRIER, 1)
        d.step()
        assert d.C.pair.partner == HELPER and d.C.body.hand.pair_hold
    d.step(10.0)
    assert not d.C.body.hand.pair_hold and d.C.holds           # personne ne tient derrière : il dépose seul


@pytest.mark.parametrize("who", ["C", "H"])
def test_helper_opens_when_the_radio_drops(who):
    """Radio coupée loin de la fin : le porteur garde le blessé, l'aide ouvre (avant : les deux livraient)."""
    d = _Duo(600.0, HELPER)
    d.H.holds = True
    for _ in range(5):
        d.step()
    getattr(d, who).comm_ok = False
    for _ in range(FRESH + 2):
        d.step()
    assert d.C.holds and not d.H.holds and d.helper_out == "ouvre"
    while d.left > 5.0:
        d.step()
    assert d.C.holds and d.C.body.hand.handoff is None          # il ne lâche pas pour une aide partie


def test_helper_opens_when_the_carrier_names_another():
    d = _Duo(600.0, HELPER)
    d.H.holds = True
    d.step()
    c = d.H.pair.carriers[CARRIER]
    for k in range(PICK_KEEP + 1):
        c.update(partner=7, t=d.t + k)
        out = d.H.pair.help_step(d.H.frame(d.t + k))
    assert out is not None and out[3] == 0 and d.H.pair.helping is None


def test_carrier_says_when_it_no_longer_holds():
    """Posé au centre : l'annonce est retirée au pas suivant, une seule fois."""
    d = _Duo(50.0)
    d.C.holds = False
    d.t += 1
    d.C.sent.clear()
    d.carrier_only()
    d.carrier_only()
    assert d.C.sent == [(("binome",), None)] and not d.C.pair.announced


def test_a_carrier_that_no_longer_advances_sends_its_helper_away():
    """F03 g7 (25/12) : porteur contre un mur 4 300 pas, l'aide accrochée jusqu'au bout. Il la renvoie, elle ouvre, et il
    n'en reprend pas avant d'avoir avancé."""
    d = _Duo(600.0, HELPER)
    d.H.holds = True
    for _ in range(3):
        d.step()
    assert d.C.pair.partner == HELPER
    d.C.body.hand.stall = STALL_T + 1
    for _ in range(PICK_KEEP + 5):
        d.step(0.0)
    assert not d.H.holds and d.helper_out == "ouvre" and d.C.holds and not d.C.body.hand.pair_hold
    d.C.body.hand.stall = 0
    _bid(d.C, d.t + 1, HELPER, 0.0)
    d.step(0.0)
    assert d.C.pair.partner is None and d.H.pair.carriers[CARRIER]["partner"] == NOBODY
    d.step(STALL_FREE + 1.0)
    _bid(d.C, d.t + 1, HELPER, 0.0)
    d.step()
    assert d.C.pair.partner == HELPER


# ---------------------------------------------------------------------------------------------- le chemin de l'aide
def _helper(x, others=(), heard=(), room=100.0):
    """Aide en (x, 0), porteur en (0, 0) qui va vers les x négatifs, blessé en (28, 0) ; couloir de demi-largeur `room`."""
    d = _Drone(HELPER, False, x)
    clear = np.zeros((200, 200))
    for j in range(200):
        clear[:, j] = max(0.0, room - abs((j + 0.5) * 6.0 - 600.0))
    d.body.nav.planner = SimpleNamespace(origin=np.array((-600.0, -600.0)), clear=clear, known=clear > 0,
                                         plan=lambda p, c: None, nearest_reachable=lambda p, r: None)
    tracks = [SimpleNamespace(kind=DRONE, lost=False, t=100, at=lambda t, q=q: np.array(q, float)) for q in others]
    d.body.slam.tracker = SimpleNamespace(carried_now=[], tracks=tracks)
    d.body.zones = SimpleNamespace(fleet=d.body.zones.fleet, neigh={i + 20: (100, np.array(q, float)) for i, q in enumerate(heard)})
    d.body.hand.state = "idle"
    d.pair.carriers[CARRIER] = dict(t=100, pos=np.zeros(2), vel=np.zeros(2), w=np.array((28.0, 0.0)), left=800.0,
                                    target=None, partner=HELPER, path=[np.array((-k * 40.0, 0.0)) for k in range(6)])
    return d


def test_a_drone_on_the_way_to_the_wounded_costs():
    """Un drone vide sur le chemin coûte comme un porteur, vu ou seulement entendu ; à côté ou derrière moi, non."""
    H = np.array((220.0, 0.0))
    free = _helper(220.0).pair._cost(100, H, CARRIER)
    assert free == pytest.approx((220.0 - 98.0) / V_HELP)
    for kw, n in ((dict(others=[(150.0, 5.0)]), 1), (dict(heard=[(150.0, 5.0)]), 1),
                  (dict(others=[(150.0, 60.0)]), 0), (dict(others=[(260.0, 0.0)]), 0),
                  (dict(others=[(4.0, 3.0)]), 0)):                            # (4, 3) : le porteur lui-même
        assert _helper(220.0, **kw).pair._cost(100, H, CARRIER) == pytest.approx(free + n * ON_WAY), kw


def test_no_offer_when_the_way_to_the_wounded_has_just_closed():
    """Route trouvée, puis fermée par un mur ou une zone neuve pendant son calcul : planner.path() rend None."""
    d = _helper(220.0)
    d.pair._sight = lambda a, b: False
    d.body.nav.planner.nearest_reachable = lambda p, r: (0.0, (0, 0))
    d.body.nav.planner.path = lambda goal: None
    assert d.pair._cost(100, np.array((220.0, 0.0)), CARRIER) is None


def test_the_mission_goes_to_the_better_placed_helper_until_one_has_grasped():
    """Un drone au repos arrive entre l'aide choisie et le porteur : la mission devient la sienne. Une fois accrochée,
    l'aide reste."""
    d = _Duo(800.0, HELPER)
    P, between = d.C.pair, 5
    def chosen(cost, mine, code):
        P.offers = {HELPER: (d.t, CARRIER, code)}
        _bid(d.C, d.t, HELPER, mine)
        _bid(d.C, d.t, between, cost)
        d.carrier_only()
        return P.partner
    assert chosen(180.0, 160.0, 0) == HELPER
    assert chosen(80.0, 160.0 + ON_WAY * V_HELP, 0) == between
    P.partner = HELPER
    assert chosen(0.0, 160.0, 2) == HELPER


# ---------------------------------------------------------------------------------------------- aider : une tâche de l'enchère
def _choosing(x=150.0, partner=None, tasks=()):
    """Drone au repos qui entend un porteur ; `tasks` : ses autres tâches [(sorte, coût)]."""
    d = _helper(x)
    d.pair._direct = lambda o, t, pos: True
    d.pair.carriers[CARRIER]["partner"] = partner
    b = d.body
    b.pair, b.blacklist, b.goal, b.rescue, b.home = d.pair, [], None, np.array((-800.0, 0.0)), None
    b.world = SimpleNamespace(own_closed=lambda: [])
    b.go_idle = b.go_home = lambda: True
    b.request_replan_at = lambda t: None
    b.set_mission = lambda kind, *a, **k: setattr(b, "kind", kind) or True
    br = b.brain
    br.start = lambda body, t, pos: False
    br.others = list(tasks)
    br.generate_tasks = lambda body, t: (br.help_tasks(body, t)
                                         + [((k, (1, 1), np.array((300.0, 0.0))), c, None) for k, c in br.others])
    return d


def _decide(d, t):
    d.pair.carriers[CARRIER]["t"] = t
    d.body.brain.decide(d.body, d.frame(t), d.body.nav.pos)


def _kinds(d):
    return [v[0] for k, v in d.sent if k == EnchereBrain.KEY]


def test_a_drone_offers_its_help_and_starts_once_named():
    d = _choosing(partner=7)
    _decide(d, 100)
    assert _kinds(d) == [HELP] and d.pair.helping is None                    # 7 est choisie : je m'offre seulement
    d.pair.carriers[CARRIER]["partner"] = HELPER
    _decide(d, 110)
    assert d.pair.helping == CARRIER and d.body.brain.task[:2] == (HELP, CARRIER)


def test_starting_to_help_only_changes_my_offer_by_the_rebate():
    """M02 g1 (26/12) : devant le porteur, tout près, l'offre passait de 304 à -63 en partant ; le porteur changeait d'aide
    tous les 2 pas."""
    d = _choosing(-45.0, partner=HELPER)
    before = d.pair.tasks(100)[0][2]
    d.pair.start(100, CARRIER)
    assert d.pair.tasks(100)[0][2] == pytest.approx(before) and before > AHEAD


def test_the_rebate_is_announced_as_soon_as_i_start():
    """G01 g1, F02 g1 (26/12) : l'aide partait avec son offre sans rabais ; un drone un peu plus proche passait devant,
    puis elle repassait devant à sa décision suivante, tous les 9 pas."""
    def said(partner):
        d = _choosing(partner=partner)
        _decide(d, 100)
        return [v[4] for k, v in d.sent if k == EnchereBrain.KEY][-1]
    offer, started = said(7), said(HELPER)
    assert started == pytest.approx(offer - EnchereBrain.HOLD)


def test_no_offer_to_a_carrier_whose_helper_has_grasped():
    d = _choosing(partner=7)
    d.pair.offers[7] = (100, CARRIER, 2)
    _decide(d, 100)
    assert _kinds(d) == [None]


def _starts(left=800.0, second=None, bid=None, n=1):
    """L'aide part-elle ? `left` : route du porteur ; `second` : celle d'un autre ; `bid` : (sorte, x, coût) de `n` drones."""
    d = _choosing(partner=HELPER)
    d.pair.carriers[CARRIER]["left"] = left
    if second is not None:
        d.pair.carriers[8] = dict(d.pair.carriers[CARRIER], pos=np.array((5000.0, 0.0)), left=second, partner=None)
    for o in range(20, 20 + n) if bid is not None else ():
        d.body.brain.bids[o] = (100, bid[0], (3, 3), bid[1], 0.0, bid[2])
    _decide(d, 100)
    return d.pair.helping == CARRIER


def test_i_help_when_it_brings_the_end_of_the_game_closer():
    """Le centre est en x = -800. Seul le dernier blessé compte : l'aide vaut le temps gagné x la chance qu'il soit le
    dernier, moins les PV risqués."""
    assert _starts() and not _starts(left=450.0)                              # trop près : rien à gagner
    assert _starts(1000.0, second=950.0) and _starts(1000.0, second=1050.0)   # presque ex aequo : les deux valent une aide
    assert not _starts(800.0, second=2500.0)                                  # un autre finira bien après lui
    assert _starts(1500.0, bid=("f", -700.0, 50.0))                           # exploration près du centre
    assert not _starts(800.0, bid=("w", 1500.0, 500.0))                       # un blessé à prendre loin
    assert _starts(bid=("f", 1500.0, 1000.0))                                 # un seul explore loin : il ne trouvera sans doute rien
    assert not _starts(bid=("f", 1500.0, 1000.0), n=4)                        # quatre explorent loin


def test_starting_to_help_ends_the_route_to_a_lost_task():
    """F02 g3 (26/12) : enchère perdue en route, l'aide partait encore en mission « explorer », et s'arrêtait au même pas,
    223 fois de suite."""
    d = _choosing(partner=HELPER)
    d.body.kind = "explore"
    d.body.go_idle = lambda: setattr(d.body, "kind", IDLE)
    _decide(d, 100)
    assert d.pair.helping == CARRIER and d.body.kind == IDLE


def test_among_two_carriers_i_help_the_one_who_will_finish():
    d = _choosing(partner=HELPER)
    d.pair.carriers[8] = dict(d.pair.carriers[CARRIER], left=1600.0)
    d.pair.carriers[CARRIER]["left"] = 1100.0
    d.pair.carriers[8]["t"] = 100
    _decide(d, 100)
    assert d.pair.helping == 8


def _slides(gap, holds=False):
    """Aide au contact derrière la chaîne, blessé à `gap` px du porteur : (pince fermée ?, état) après 5 pas."""
    d = _helper(gap + 27.0)
    d.body.nav.pose = SimpleNamespace(theta=np.pi, vx=0.0, vy=0.0)
    P, d.holds = d.pair, holds
    P.start(100, CARRIER)
    P.state = "tient" if holds else "glisse"
    P._t_slide = 100
    for t in range(100, 105):
        P.carriers[CARRIER].update(t=t, w=np.array((gap, 0.0)))
        out = P.help_step(d.frame(t))
        if P.state == "detache":
            break
    return bool(out[3]), P.state


def test_no_grasp_when_the_wounded_is_folded_against_the_carrier():
    """F02 g2 (26/12) : pris d'un côté puis tiré de l'autre, le blessé est à 11 px du porteur au lieu de 27 ; la chaîne
    fait 38 px au lieu de 54 et les deux drones se touchent coin contre coin (6 PV)."""
    assert _slides(27.0)[0] and not _slides(11.0)[0]
    assert _slides(27.0, holds=True) == (True, "tient")
    assert _slides(11.0, holds=True) == (False, "detache")                   # replié en tournant : elle lâche


def test_the_carried_wounded_is_placed_from_the_contact_distance():
    """La liaison est à 0,7 de la distance de contact : 27,7 px du porteur déplié, 11 replié (porteur retourné)."""
    load = Load(0.0, 0.0)
    assert np.isclose(np.linalg.norm(load.center((0.0, 0.0), 0.0)), 27.7)
    assert np.isclose(np.linalg.norm(load.center((0.0, 0.0), np.pi)), 0.4 * 27.7)


def test_my_own_task_comes_before_helping():
    d = _choosing(partner=HELPER, tasks=[("f", 5000.0)])
    _decide(d, 100)
    assert _kinds(d) == ["f"] and d.pair.helping is None


def test_helping_is_not_work_for_the_others():
    """Une offre d'aide ne retient ni les autres aides, ni la fin de l'essaim."""
    d = _choosing()
    _bid(d, 100, 4, 10.0)
    assert not d.body.brain.active_bids(d.body, 100) and d.body.brain.arrivals(d.body, 100) == []


@pytest.mark.parametrize("state, held", [("approche", False), ("tient", True)])
@pytest.mark.parametrize("cost, leaves", [(HELP_LEAVE - 10.0, True), (HELP_LEAVE + 10.0, False)])
def test_a_helper_leaves_for_another_mission_with_a_small_cost(state, held, cost, leaves):
    """Même accrochée, elle quitte le porteur pour une tâche ; pas pour un reste à l'autre bout de la carte."""
    d = _choosing(partner=HELPER)
    _decide(d, 100)
    d.pair.state, d.holds, d.body.brain.others = state, held, [("f", cost)]
    _decide(d, 110)
    assert d.pair.helping == CARRIER                                         # une décision isolée ne suffit pas
    _decide(d, 120)
    assert (d.pair.helping is None) is leaves
    if leaves:
        assert d.body.events[-1][1:] == ("fin aide", "autre mission") and d.body.brain.task is None


def test_nobody_takes_the_place_of_an_attached_helper():
    for state, stays in (("tient", True), ("approche", False)):
        d = _choosing(partner=HELPER)
        _decide(d, 100)
        d.pair.state = state
        for t in (110, 120):
            _bid(d, t, 1, -500.0)
            _decide(d, t)
        assert (d.pair.helping == CARRIER) is stays


def test_an_attached_helper_finishes_when_the_relay_is_near():
    d = _choosing(partner=HELPER)
    _decide(d, 100)
    d.pair.state, d.holds, d.body.nav.period_over = "tient", True, lambda t: True
    for left, free in ((900.0, True), (HANDOFF + 50.0, False)):
        d.pair.carriers[CARRIER]["left"] = left
        assert d.pair.may_leave(d.frame(110)) is free


def test_no_help_without_radio():
    d = _choosing(partner=HELPER)
    d.pair._direct = lambda o, t, pos: False                                 # balise du porteur pas entendue
    _decide(d, 100)
    assert _kinds(d) == [None] and d.pair.helping is None


def test_a_helper_in_front_needs_room_to_let_the_chain_pass():
    H = np.array((-120.0, 0.0))
    assert _helper(-120.0, room=100.0).pair._cost(100, H, CARRIER) is not None
    assert _helper(-120.0, room=42.0).pair._cost(100, H, CARRIER) is None       # couloir de 84 px (F03)


def test_helping_ends_when_the_helper_would_be_late():
    d = _choosing(190.0, partner=HELPER)
    _decide(d, 100)
    assert d.pair.helping == CARRIER
    d.body.slam.tracker.tracks = [SimpleNamespace(kind=DRONE, lost=False, t=110, at=lambda t: np.array((150.0, 5.0)))]
    d.pair.carriers[CARRIER]["left"] = 400.0
    for t in (110, 112):
        _decide(d, t)
    assert d.pair.helping is None and d.body.events[-1][1:] == ("fin aide", "perdue")
