"""Portage à deux (pair.py) : un seul drone finit par livrer, quel que soit le moment où l'aide accroche ou se tait.

Deux `Pair` reliés par une radio d'un pas de retard ; les mains et la conduite sont remplacées par des doublures."""
from types import SimpleNamespace

import numpy as np
import pytest

from swarm_rescue.solutions.agent_slam.missions import IDLE
from swarm_rescue.solutions.agent_slam.pair import FRESH, HANDOFF, MIN_LEFT, PICK_KEEP, Pair

CARRIER, HELPER = 9, 3


class _Hand:
    def __init__(self):
        self.state, self.mode, self.pair_hold, self.handoff = "porte", "secours", False, None
        self.target, self.left = np.array((0.0, 0.0)), 1000.0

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
            me=me, kind=IDLE, nav=nav, hand=_Hand(), events=[],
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
