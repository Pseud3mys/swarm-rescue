"""Étape 7 (docs/AUDIT_UNIFICATION_AGENT_SLAM.md § 7) : fin de partie unique, cerveau qui rend sa tâche, parking."""
from types import SimpleNamespace

import numpy as np
import pytest

from swarm_rescue.solutions.agent_slam.body import Body
from swarm_rescue.solutions.agent_slam.brains.common import QUEUE, EndOfGameBudget
from swarm_rescue.solutions.agent_slam.brains.enchere import LOCK, EnchereBrain


class _Nav:
    def __init__(self, pos, cost=None):
        self.pos = np.asarray(pos, float)
        self._cost = cost
        self._last_plan = 0

    def cost_to(self, p, **kw):
        return self._cost


def _body(pos=(0.0, 0.0), home=(0.0, 0.0), cost=None, n_out=0):
    pub = []
    net = SimpleNamespace(publish=lambda st, key, data, t=None, ttl=None: pub.append((t, key, data, ttl)))
    b = SimpleNamespace(home=np.asarray(home, float), nav=_Nav(pos, cost), net=net, me=0, pub=pub)
    b.drones_outside = lambda t: n_out
    b.request_replan = lambda delay=0: setattr(b.nav, "_last_plan", -10 ** 9)
    return b


# ---------------------------------------------------------------------------------------------- fin de partie
def test_budget_must_go_home_and_fits_time_agree():
    """Aller sur ma propre place puis rentrer = rentrer : les deux questions basculent au même pas."""
    for n_out in (0, 9):
        flips = []
        for t in range(1000):
            body = _body(pos=(400.0, 0.0), cost=600.0, n_out=n_out)
            B = EndOfGameBudget(t_limit=1000, use_walltime=False)
            late = B.must_go_home(body, t)
            assert B.fits_time(body, t, body.nav.pos, body.nav.pos, 0.0) == (not late)
            flips.append(late)
        assert flips == sorted(flips) and not flips[0] and flips[-1]


def test_budget_leaves_earlier_when_others_must_enter_too():
    """L'entrée se prend un par un : chaque drone encore dehors avance l'heure du départ."""
    def leave(n):
        B = EndOfGameBudget(t_limit=5000, use_walltime=False)
        return next(t for t in range(5000) if B.must_go_home(_body(pos=(800.0, 0.0), cost=900.0, n_out=n), t))
    assert leave(0) - leave(9) == 9 * QUEUE


def test_budget_carrying_back_takes_longer():
    B = EndOfGameBudget(t_limit=1000, use_walltime=False)
    body = _body(pos=(0.0, 0.0), cost=0.0)
    pt = np.array((600.0, 0.0))
    assert B.fits_time(body, 500, body.nav.pos, pt, 600.0)                  # l'explorer : oui
    assert not B.fits_time(body, 500, body.nav.pos, pt, 600.0, carry=True)  # en ramener un blessé : non


def test_budget_keeps_last_route_when_route_is_lost():
    """Route perdue un moment : la dernière connue sert encore, pas le vol d'oiseau."""
    B = EndOfGameBudget(t_limit=5000, use_walltime=False)
    assert B.home_dist(_body(pos=(300.0, 0.0), cost=2000.0)) == 2000.0
    assert B.home_dist(_body(pos=(310.0, 0.0), cost=None)) > 2000.0


def test_drones_outside_counts_only_those_still_to_enter():
    b = SimpleNamespace(me=0, _home_starts={i: np.array((40.0 * (i % 2), 40.0 * (i // 2))) for i in range(6)},
                        zones=SimpleNamespace(confirmed_points=lambda: [],
                                              fleet=SimpleNamespace(death=lambda o: None)),
                        world=SimpleNamespace(wrecks=lambda: [(900.0, 0.0)], drones={
                            1: (990, 20.0, 40.0, "home", False, True),        # dans la zone
                            2: (990, 500.0, 0.0, "explore", False, True),     # dehors
                            3: (100, 880.0, 0.0, "explore", False, True),     # muet là où est une épave : mort
                            4: (100, 600.0, 300.0, "explore", False, True)}))   # muet ailleurs : dehors ; 5 : inconnu
    b._return_box = lambda: Body._return_box(b)
    b._in_zone = lambda q: Body._in_zone(b, q)
    assert Body.drones_outside(b, 1000) == 3


def test_budget_walltime_off_by_default_ticks_only():
    B = EndOfGameBudget(t_limit=5000, wall_limit=100.0, use_walltime=False)
    for t in range(0, 200):
        B.observe(t, t * 1.0)                              # 1 s par pas : le temps réel serait épuisé à 100 pas
    assert B.remaining_steps(199) == 5000 - 199


def test_budget_walltime_on_triggers_on_wall_clock():
    B = EndOfGameBudget(t_limit=5000, wall_limit=100.0, use_walltime=True)
    for t in range(0, 60):
        B.observe(t, t * 1.0)
    rem = B.remaining_steps(59)
    assert rem < 45                                        # ~ (100 - 1.5 - 59) s / 1 s par pas
    assert B.must_go_home(_body(pos=(300.0, 0.0), cost=300.0), 59)


def test_budget_walltime_ema_ignores_one_spike():
    B = EndOfGameBudget(t_limit=5000, wall_limit=1000.0, use_walltime=True)
    w = 0.0
    for t in range(0, 100):
        w += 5.0 if t == 50 else 0.1                       # un pas lent isolé
        B.observe(t, w)
    assert B._s_step < 0.5


def test_a_drone_moved_aside_comes_back_before_the_end():
    """Écarté hors de la zone pour un porteur (F03 : dehors à la fin) : il garde juste le temps de revenir."""
    b = SimpleNamespace(budget=EndOfGameBudget(t_limit=1000, use_walltime=False))
    late = [Body._must_reenter(b, t, (0.0, 60.0), (0.0, 0.0)) for t in (0, 900, 960)]
    assert late == [False, False, True]


def test_walltime_env_wins_over_the_class(monkeypatch):
    """SLAM_WALLTIME=0 coupe le temps réel même pour la soumission (plusieurs parties à la fois) ; =1 l'active."""
    monkeypatch.setenv("SLAM_WALLTIME", "0")
    assert not EndOfGameBudget(5000, 100.0, True).use_walltime
    monkeypatch.setenv("SLAM_WALLTIME", "1")
    assert EndOfGameBudget(5000, 100.0, None).use_walltime


# ---------------------------------------------------------------------------------------------- cerveau
def test_hand_cut_releases_lock_same_step():
    br = EnchereBrain()
    body = _body()
    br.task = ("w", (1, 1), np.array((45.0, 45.0)))
    br._my_score = LOCK
    br._publish(body, 10, br.task, LOCK)
    br.on_hand_event(body, 11, "cut")
    assert br.task is None
    t, key, data, ttl = body.pub[-1]
    assert t == 11 and key == ("cerveau", "offre") and data[0] is None     # offre vide publiée au même pas
    assert body.nav._last_plan == -10 ** 9                                   # et je redécide


def test_suspend_releases_task_for_others():
    br = EnchereBrain()
    body = _body()
    br.task = ("f", (3, 4), np.array((10.0, 10.0)))
    br._publish(body, 5, br.task, 120.0)
    br.suspend(body, 6, "temoin")
    assert br.task is None and br.state == "temoin"
    assert body.pub[-1][2][0] is None


# ---------------------------------------------------------------------------------------------- main (Hand) et portage
from swarm_rescue.solutions.agent_slam.brains.auction import AuctionBase  # noqa: E402
from swarm_rescue.solutions.agent_slam.handling import DROP_BAN, NO_TAKE, Hand  # noqa: E402
from swarm_rescue.solutions.agent_slam.tracks import WOUNDED, Track  # noqa: E402


def _carry_body():
    b = _body()
    b.rescue, b.orders = np.array((300.0, 0.0)), []
    b.hand = SimpleNamespace(no_post=False)
    b.deliver = lambda: b.orders.append(("deliver",))
    b.drop_at = lambda p, mur=False: b.orders.append(("drop_at", tuple(p), mur))
    return b


def test_grasped_default_carry_is_deliver():
    """Le cerveau de base livre : la saisie remonte au socle d'enchères, qui choisit « livrer »."""
    body = _carry_body()
    EnchereBrain().on_hand_event(body, 50, "grasped", np.zeros(2))
    assert body.orders == [("deliver",)]


class _Relay(AuctionBase):
    def carry_tasks(self, body, t):
        return super().carry_tasks(body, t) + [(("p", "relais", np.array((40.0, 5.0))), -1.0, False)]


def test_grasped_brain_can_choose_relay_drop():
    """Un cerveau qui propose une pose en relais moins chère : l'agent pose au lieu de livrer."""
    body = _carry_body()
    br = _Relay()
    br.on_hand_event(body, 50, "grasped", np.zeros(2))
    assert body.orders == [("drop_at", (40.0, 5.0), False)] and br.carry[0] == "p"
    body.orders.clear()
    body.hand.no_post = True                           # pose au mur sans poste : plus de pose, on livre
    br.on_hand_event(body, 80, "no_post")
    assert body.orders == [("deliver",)]


def _hand(pos=(0.0, 0.0), tracks=(), pts=()):
    tracker = SimpleNamespace(tracks=list(tracks), on_wounded=None, carried_now=[])
    slam = SimpleNamespace(tracker=tracker, rescue_pts=set(pts), _is_wall=lambda P: np.zeros(len(P), bool))
    nav = SimpleNamespace(pos=np.asarray(pos, float), pose=SimpleNamespace(theta=0.0), slam=slam, load=None,
                          replans=[])
    nav.request_replan = lambda t, delay=0: nav.replans.append(t)
    free = np.zeros((100, 100), bool)                  # grille de route sans mur (cases de 6 px, origine -300)
    nav.planner = SimpleNamespace(occ=free, _mocc=free, cell=lambda p: (int((p[0] + 300) // 6), int((p[1] + 300) // 6)))
    return Hand(nav)


def test_release_with_wounded_seen_in_front_is_failed_not_saved():
    """Lâché à 60 px du centre et le blessé revu au sémantique devant moi : raté, pas livré."""
    h = _hand(pos=(0.0, 0.0), pts=[(85.0, 0.0)])
    h.deliver((100.0, 0.0), is_rescue=True)            # sans centre vu côté Hand : la cible seule
    h.target, h.stand, h._t = np.array((60.0, 0.0)), np.array((20.0, 0.0)), 100
    seen = SimpleNamespace(sem=[(1.0, 22.0, 0.0, 0.0)], t=100)        # blessé libre à 22 px devant (charge à 20 px)
    assert not h._saved_at_release(seen)
    old = Track(WOUNDED, (22.0, 0.0), 10)                             # ...sauf s'il était déjà suivi là (muré)
    h.nav.slam.tracker.tracks.append(old)
    assert h._saved_at_release(seen)
    assert h._saved_at_release(SimpleNamespace(sem=[], t=100))         # rien vu : livré


def test_on_target_masks_only_my_wounded():
    """Les rayons posés sur un AUTRE blessé suivi restent des obstacles pour le filtre de sécurité."""
    h = _hand(pos=(0.0, 0.0))
    h.track = Track(WOUNDED, (50.0, 0.0), 0)
    angles = np.array((0.0, np.pi / 2))
    h.nav.slam.tracker.on_wounded = np.array((True, True))
    m = h._on_target(SimpleNamespace(t=0, angles=angles, lidar=np.array((45.0, 60.0))))
    assert m[0] and not m[1]


def test_drop_blocked_one_rule_for_both_cases():
    """Place atteinte sans voir le centre, ou poussée sans avancer : même règle (mise de côté DROP_BAN pas,
    compté) ; les points de surface ne sont effacés que si l'on a poussé contre la face."""
    pts = [(100.0, 0.0), (100.0, 10.0), (100.0, 60.0)]
    h = _hand(pts=pts)
    h._t = 500
    h._ban_face(None, np.array((70.0, 0.0)), purge=False)
    assert h._drop_fails == 1 and len(h.nav.slam.rescue_pts) == 3
    assert h._bad_drops[-1][1] == 500 + DROP_BAN
    h._ban_face(np.array((100.0, 2.0)), np.array((70.0, 0.0)), purge=True)
    assert h._drop_fails == 2 and h.nav.slam.rescue_pts == {(100.0, 60.0)}
    assert [e[0] for e in h.events] == ["drop_blocked", "drop_blocked"]


def test_cut_approach_is_an_event_and_blocks_retake():
    """Approche dont la piste disparaît du suivi (prise ailleurs) : événement « cut », pas de reprise NO_TAKE pas."""
    h = _hand(pos=(0.0, 0.0))
    q = Track(WOUNDED, (60.0, 0.0), 0)
    h.take(q, t=10)
    h.nav.slam.tracker.tracks = []                     # plus suivie
    assert h._supervise(SimpleNamespace(t=11))
    assert h.state == "idle" and h.track is None and h.events == [("cut", "pris par un autre")]
    assert not h.take_ok((60.0, 0.0), 11 + NO_TAKE - 1)


def test_drop_while_carrying_is_failed_without_ban_point():
    """Blessé tombé en route (lâché loin du centre) : « failed » sans position, l'agent ne le met pas de côté ;
    une approche ratée garde sa position (mise de côté FAIL_BAN)."""
    h = _hand(pos=(0.0, 0.0))
    h.track = Track(WOUNDED, (20.0, 0.0), 0)
    h.mode, h.state = "secours", "echec"
    h._ended("porte")
    assert h.events[-1][0] == "failed" and h.events[-1][1][0] is None
    h._ended("approche")
    assert h.events[-1][0] == "failed" and h.events[-1][1][0] is not None


def test_default_brain_is_enchere():
    from swarm_rescue.solutions.agent_slam import brains
    assert brains.make().name == "enchere" and brains.make("solo").name == "solo"


# ---------------------------------------------------------------------------------------------- décoincement porteur
def _unstick_hand(others=()):
    from swarm_rescue.solutions.agent_slam.tracks import DRONE
    h = _hand(pos=(0.0, 0.0), tracks=[Track(DRONE, q, 0) for q in others])
    for q in h.nav.slam.tracker.tracks:
        q.t = 10 ** 6                                  # vus « à l'instant » quel que soit le pas du test
    h.nav.path = [np.zeros(2), np.array((100.0, 0.0))]
    h.nav.command = lambda f, want=None, ignore=None: (0.0 if want is None else float(want[0]),
                                                       0.0 if want is None else float(want[1]))
    h.deliver((300.0, 0.0), is_rescue=False)
    return h


def _frame(t):
    ang = np.linspace(-np.pi, np.pi, 181)[:-1]
    lid = np.full(len(ang), 200.0)
    lid[np.argmin(np.abs(ang))] = 20.0                 # mur juste devant
    return SimpleNamespace(t=t, lidar=lid, angles=ang)


def test_carrier_stuck_alone_unsticks_then_replans():
    from swarm_rescue.solutions.agent_slam.handling import UNSTICK_N, UNSTICK_T
    h = _unstick_hand()
    out = None
    for t in range(0, UNSTICK_T + 2):
        out = h._unstick_step(_frame(t))
        if out is not None:
            break
    assert out is not None and h.n_unstick == 1 and out[0] < 0.0      # recule, loin du mur de devant
    assert [e[0] for e in h.events] == ["unstick"]
    t_end = t + UNSTICK_N
    assert h._unstick_step(_frame(t_end)) is None and h.nav.replans == [t_end]


def test_carrier_stuck_in_a_jam_leaves_it_to_traffic_first():
    """Un voisin tout près retarde le décoincement, il ne l'annule plus (F03 g7) ; la file n'est pas un blocage."""
    from swarm_rescue.solutions.agent_slam.handling import UNSTICK_JAM
    h = _unstick_hand(others=[(40.0, 0.0)])
    assert all(h._unstick_step(_frame(t)) is None for t in range(0, UNSTICK_JAM))
    assert h.n_unstick == 0 and h._unstick_step(_frame(UNSTICK_JAM)) is not None
    h = _unstick_hand(others=[(40.0, 0.0)])
    h.nav.queued = True
    assert all(h._unstick_step(_frame(t)) is None for t in range(0, 3 * UNSTICK_JAM))


def test_progress_is_route_gained_not_distance_moved():
    """Avancer et reculer de 15 px sur place ne compte pas comme un progrès."""
    h = _unstick_hand()
    for t in range(50):
        h.nav.pos = np.array((15.0 * (t % 2), 0.0))
        n = h._progress(t)
    assert n >= 45
    h.nav.pos = np.array((40.0, 0.0))
    assert h._progress(50) == 0


# ---------------------------------------------------------------------------------------- deux drones, un blessé
def _twins(angle, stay=10 ** 6):
    """Deux mains qui viennent de saisir le même blessé, face à face sur l'axe `angle`. -> celles qui ont ouvert."""
    from swarm_rescue.solutions.agent_slam.tracks import DRONE
    u, out = np.array((np.cos(angle), np.sin(angle))), []
    for k, s in enumerate((-1.0, 1.0)):
        h = _hand(pos=tuple(s * 24.0 * u), tracks=[Track(DRONE, -s * 24.0 * u, 0)])
        h.nav.pose.theta = angle + (0.0 if s < 0 else np.pi) + 0.08 * s         # caps estimés un peu faux
        h.state, h._twin = "porte", (0, 0)
        for t in range(1, 80):
            h.nav.slam.tracker.tracks[0].t = t if t < stay else -10
            if h._twin_step(SimpleNamespace(t=t)):
                out.append(k)
                break
        assert (h.state == "cede") is (k in out)
    return out


def test_the_drone_nearest_to_a_wounded_has_it_but_not_forever():
    """Sans radio, deux drones visent le même blessé : le plus loin le laisse ; si l'autre ne le prend pas, il y va."""
    from swarm_rescue.solutions.agent_slam.handling import OTHER_MAX, OTHER_N
    from swarm_rescue.solutions.agent_slam.tracks import DRONE
    w = (60.0, 0.0)
    far = _hand(pos=(0.0, 0.0), tracks=[Track(DRONE, (90.0, 0.0), 0)])
    near = _hand(pos=(90.0, 0.0), tracks=[Track(DRONE, (0.0, 0.0), 0)])
    seen = {"far": [], "near": []}
    for t in range(1, OTHER_MAX + 20):
        for k, h in (("far", far), ("near", near)):
            h.nav.slam.tracker.tracks[0].t = t
            seen[k].append(h._others_wounded(w, t))
    assert not any(seen["near"]) and not any(seen["far"][:OTHER_N - 1])
    assert all(seen["far"][OTHER_N - 1:OTHER_MAX]) and not any(seen["far"][OTHER_MAX + 1:])


@pytest.mark.parametrize("angle", [0.0, np.pi / 2, np.pi, -np.pi / 2, 0.4, 2.8])
def test_only_one_of_two_drones_on_the_same_wounded_lets_go(angle):
    assert len(_twins(angle)) == 1


def test_a_drone_that_only_passes_by_does_not_make_me_let_go():
    assert _twins(0.0, stay=20) == []


# ---------------------------------------------------------------------------------------------- offres et drones perdus
def _bid_body(lost=None):
    body = _body()
    body.zones = SimpleNamespace(fleet=SimpleNamespace(lost_at=lambda o, t: lost))
    return body


def test_a_wounded_bid_counts_the_same_for_the_auction_and_for_the_end_of_the_swarm():
    br, body = EnchereBrain(), _bid_body()
    br.bids[3] = (100, "w", (1, 1), 45.0, 45.0, -500.0)
    task = ("w", (1, 1), np.array((45.0, 45.0)))
    for t, live in ((200, True), (349, True), (350, False)):
        assert br.active_bids(body, t) is live and br.beaten(body, t, task, 0.0) is live


def test_the_bid_of_a_lost_drone_frees_the_wounded_unless_he_bids_again():
    br, body = EnchereBrain(), _bid_body(lost=110)
    task = ("w", (1, 1), np.array((45.0, 45.0)))
    br.bids[3] = (100, "w", (1, 1), 45.0, 45.0, LOCK)
    assert not br.beaten(body, 120, task, 0.0) and not br.active_bids(body, 120)
    br.bids[3] = (115, "w", (1, 1), 45.0, 45.0, LOCK)
    assert br.beaten(body, 120, task, 0.0)


def test_waiting_in_a_queue_is_not_being_stuck():
    for queued, dropped in ((True, False), (False, True)):
        b = SimpleNamespace(kind="explore", _progress=(0, np.zeros(2)), goal=np.array((200.0, 0.0)), blacklist=[],
                            nav=SimpleNamespace(queued=queued, clear_goal=lambda: None))
        for t in range(1, 100):
            Body._stuck(b, t, np.zeros(2))
        assert bool(b.blacklist) is dropped


def test_a_jam_with_some_queue_steps_is_still_being_stuck():
    """Bouchon sans issue : un pas de file sur trois ne doit pas repousser sans fin le déblocage."""
    b = SimpleNamespace(kind="explore", _progress=(0, np.zeros(2)), goal=np.array((200.0, 0.0)), blacklist=[],
                        nav=SimpleNamespace(queued=False, clear_goal=lambda: None))
    for t in range(1, 100):
        b.nav.queued = t % 3 == 0
        Body._stuck(b, t, np.zeros(2))
    assert b.blacklist
