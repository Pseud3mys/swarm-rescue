"""Portage à deux (pair.py) : un seul drone finit par livrer, quel que soit le moment où l'aide accroche ou se tait.

Deux `Pair` reliés par une radio d'un pas de retard ; les mains et la conduite sont remplacées par des doublures."""
from types import SimpleNamespace

import numpy as np
import pytest

from swarm_rescue.solutions.agent_slam.brains.common import BrainBase
from swarm_rescue.solutions.agent_slam.missions import IDLE
from swarm_rescue.solutions.agent_slam.pair import (FRESH, HANDOFF, MIN_LEFT, NOBODY, ON_WAY, PICK_KEEP, REACH_N,
                                                    STALL_FREE, STALL_T, V_HELP, WORK_EVERY, WORK_N, Pair)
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
            me=me, kind=IDLE, nav=nav, hand=_Hand(), events=[], brain=BrainBase(),
            net=SimpleNamespace(publish=lambda st, key, data, t=None, ttl=None: self.sent.append((key, data))),
            slam=SimpleNamespace(to_mine=lambda o, p: np.array(p, float), tracker=SimpleNamespace(carried_now=[])))
        self.pair = Pair(self.body)

    def frame(self, t):
        return SimpleNamespace(t=t, carrying=self.holds, comm_ok=self.comm_ok, sem=np.zeros((35, 4), np.float32),
                               lidar=None, angles=None)


class _Duo:
    def __init__(self, left, partner=None):
        self.t, self.C, self.H = 100, _Drone(CARRIER, True, left), _Drone(HELPER, False, left + 55.0)
        self.C.pair.partner = partner
        self.H.pair.helping, self.H.pair.state = CARRIER, "glisse"
        self.left, self.helper_out = left, None
        self.C.pair.offers[HELPER] = (self.t, CARRIER, 1, 0.0, 1)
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


@pytest.mark.parametrize("left", [MIN_LEFT + 50.0, MIN_LEFT - 50.0, HANDOFF + 90.0, HANDOFF + 20.0, HANDOFF - 20.0])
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
        d.C.pair.offers[HELPER] = (d.t, CARRIER, 1, 0.0, 1)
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
    d.C.pair.offers[HELPER] = (d.t + 1, CARRIER, 1, 0.0, 0)
    d.step(0.0)
    assert d.C.pair.partner is None and d.H.pair.carriers[CARRIER]["partner"] == NOBODY
    d.step(STALL_FREE + 1.0)
    d.C.pair.offers[HELPER] = (d.t + 1, CARRIER, 1, 0.0, 0)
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
    d.body.zones = SimpleNamespace(neigh={i + 20: (100, np.array(q, float)) for i, q in enumerate(heard)})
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
    def offers(cost, mine, code):
        P.offers = {HELPER: (d.t, CARRIER, 1, mine, code), between: (d.t, CARRIER, 1, cost, 0)}
        d.carrier_only()
        return P.partner
    assert offers(40.0, 45.0, 0) == HELPER                                   # à peine mieux : pas de va-et-vient
    assert offers(20.0, 45.0 + ON_WAY, 0) == between
    P.partner = HELPER
    assert offers(0.0, 45.0, 2) == HELPER


def test_an_idle_drone_offers_even_if_another_is_chosen_but_not_once_it_has_grasped():
    for code, n in ((0, 1), (2, 0)):
        d = _helper(150.0)
        d.body.budget = None
        d.pair._direct = lambda o, t, pos: True
        d.pair.carriers[CARRIER]["partner"] = 7
        d.pair.offers[7] = (100, CARRIER, 1, 90.0, code)
        d.pair.offer(d.frame(100))
        assert len(d.sent) == n and d.pair.helping is None


def test_nobody_helps_while_there_is_work_left():
    """Au repos mais quelqu'un explore encore : pas d'aide ; et une aide en route s'arrête si du travail réapparaît."""
    d = _helper(220.0)
    assert d.pair.eligible(d.frame(100))
    d.body.brain.work_left = lambda body, t: True
    assert not d.pair.eligible(d.frame(100))
    d.pair.helping, d.pair.state = CARRIER, "approche"
    assert d.pair.help_step(d.frame(100)) is None
    assert d.pair.helping is None and d.body.events[-1][1:] == ("fin aide", "reste du travail")


@pytest.mark.parametrize("left, out", [(900.0, True), (HANDOFF + 90.0, False)])
def test_a_helper_leaves_even_attached_for_a_normal_mission(left, out):
    """Une tâche pour elle : l'aide accrochée ouvre, le porteur garde le blessé ; juste avant le relais, elle finit."""
    d = _Duo(left, HELPER)
    d.H.holds = True
    d.step()
    d.H.body.brain.task_for_me = lambda body, t: True
    for _ in range(WORK_EVERY * WORK_N if out else 9):
        d.step()
    assert d.C.holds and d.H.holds is not out
    assert (("fin aide", "mission normale") in [e[1:] for e in d.H.body.events]) is out


def test_no_help_without_radio():
    d = _helper(220.0)
    d.comm_ok = False
    assert not d.pair.eligible(d.frame(100))


def test_a_helper_in_front_needs_room_to_let_the_chain_pass():
    H = np.array((-120.0, 0.0))
    assert _helper(-120.0, room=100.0).pair._cost(100, H, CARRIER) is not None
    assert _helper(-120.0, room=42.0).pair._cost(100, H, CARRIER) is None       # couloir de 84 px (F03)


def test_helping_ends_when_the_helper_would_be_late():
    d = _helper(220.0, others=[(150.0, 5.0)])
    d.pair.helping, d.pair.state = CARRIER, "approche"
    d.pair.carriers[CARRIER]["left"] = 400.0
    d.body.nav.command = lambda f, want=None: (0.0, 0.0)
    d.body.nav.due = lambda t: False
    d.pair._goal_t, d.pair._goal = 99, np.array((98.0, 0.0))
    d.body.nav.rotation = lambda: 0.0
    for t in range(100, 100 + REACH_N + 6):
        d.pair.carriers[CARRIER]["t"] = t
        for q in d.body.slam.tracker.tracks:
            q.t = t
        if d.pair.helping is None:
            break
        d.pair.help_step(d.frame(t))
    assert d.pair.helping is None and d.body.events[-1][1:] == ("fin aide", "pas à temps")
