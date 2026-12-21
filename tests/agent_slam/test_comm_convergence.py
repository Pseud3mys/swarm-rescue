"""Étape 4 du plan d'unification (docs/AUDIT_UNIFICATION_AGENT_SLAM.md, § 10) : socle comm unifié.

Tests purement unitaires (pas de simulateur) : net.py (t, ttl, purge, plages anti-STALL, anti-résurrection,
subscribe), world.py (frontières fermées / ouvertures en patron P3, « home », centre de secours déterministe),
semantic.py / semantic_comm.py (ordre total des blocs, plus de canal « zone »)."""
from __future__ import annotations

import numpy as np

from swarm_rescue.solutions.agent_slam.config import Params
from swarm_rescue.solutions.agent_slam.net import STREAMS, Item, Net
from swarm_rescue.solutions.agent_slam.semantic import SemanticMap
from swarm_rescue.solutions.agent_slam.semantic_comm import block_rank
from swarm_rescue.solutions.agent_slam.world import World


# ---------------------------------------------------------------------- outils
def _exchange(nets, t, link=True):
    """Un pas radio : chacun construit son paquet, puis (si relié) chacun reçoit ceux des autres au pas suivant."""
    pks = {n.me: n.build(t) for n in nets}
    for n in nets:
        n.ingest([p for o, p in pks.items() if o != n.me] if link else [], t + 1)
    return pks


def _drain(net, world=None):
    """Données reçues -> World (sans conversion de repère)."""
    for it in net.take_new():
        if world is not None:
            world.comm_in(it)


# ---------------------------------------------------------------------- net.py
def test_reconnect_after_long_cut_converges_without_stall_or_resurrection():
    A, B = Net(0), Net(1)
    WA, WB = World(0), World(1)
    t = 0
    for t in range(0, 20):                               # reliés : tout le monde se connaît
        A.publish("etat", ("drone",), (t, 0.0, 0.0, "idle", False, True), t=t)
        B.publish("etat", ("drone",), (t, 0.0, 0.0, "idle", False, True), t=t)
        _exchange([A, B], t)
        _drain(A, WA)
        _drain(B, WB)
    # coupure de 500 pas : A publie des offres (ttl 60), ferme une frontière, puis voit une ouverture à côté
    for t in range(20, 520):
        if t % 5 == 0:
            A.publish("etat", ("cerveau", "offre"), ("f", (t,), 0.0, 0.0, 1.0), t=t, ttl=60)
        if t % 50 == 0 and t <= 450:
            A.publish("etat", ("vieille", t), (t,), t=t, ttl=30)   # données à part, toutes périmées à la fin
        if t == 100:
            WA.add_closed(100, (300.0, 300.0))
            WA.add_closed(100, (900.0, 900.0))
        if t == 200:
            WA.note_openings([(200, np.array((350.0, 320.0)), 40.0)])
        for st, key, d, tf in WA.meta_out():
            A.publish(st, key, d, t=tf)
        A.publish("petit", ("bruit",), (t,), t=t, ttl=10)
        _exchange([A, B], t, link=False)
    t = 520
    A.publish("etat", ("cerveau", "offre"), ("f", (t,), 0.0, 0.0, 1.0), t=t, ttl=60)   # offre fraîche
    # reconnexion : B a un résumé périmé de A ; A le sert dès le premier paquet après avoir entendu B
    for k in range(3):
        _exchange([A, B], t + k)
        _drain(B, WB)
    for s in STREAMS:
        assert B.known[s].get(0, 0) == A.known[s].get(0, 0), s
    # aucune donnée périmée ressuscitée chez B
    now = t + 3
    for s in STREAMS:
        for it in B.store[s].get(0, {}).values():
            assert not it.expired(now), it
    assert not any(k[0] == "vieille" for k in B.store["etat"].get(0, {}))
    offer = B.get("etat", 0, ("cerveau", "offre"))
    assert offer is not None and offer.t == 520
    # frontière fermée à t=100 près d'une ouverture plus récente (t=200) : rouverte ; l'autre reste fermée
    pts = WB.closed_points()
    assert len(pts) == 1 and np.allclose(pts[0], (900.0, 900.0))


def test_range_announced_even_when_everything_expired():
    """Tout ce qui est entre la base d'un voisin et known est périmé : la plage part quand même (avant : STALL)."""
    A, B = Net(0), Net(1)
    _exchange([A, B], 0)
    for t in range(1, 100):
        A.publish("etat", ("x", t), (t,), t=t, ttl=5)
        _exchange([A, B], t, link=False)
    A.purge(110)
    assert not A.store["etat"].get(0)                   # tout est purgé...
    assert A.known["etat"][0] == 99                     # ...mais known ne recule pas
    _exchange([A, B], 110)                              # B se fait entendre (résumé périmé)
    _exchange([A, B], 111)
    assert B.known["etat"].get(0) == 99
    assert not B.store["etat"].get(0)


def test_ingest_rejects_expired_and_already_known_items():
    B = Net(1)
    old = Item(0, "etat", ("o",), 3, ("old",), 0, 10)
    pk = Net(0).build(0)
    pk = type(pk)(0, 50, None, (), ((), (), ()), (old,), ())
    B.ingest([pk], 50)
    assert B.get("etat", 0, ("o",)) is None              # périmé : rejeté
    B.known["etat"][0] = 7
    ok = Item(0, "etat", ("p",), 5, ("p",), 49, None)
    B.ingest([type(pk)(0, 51, None, (), ((), (), ()), (ok,), ())], 51)
    assert B.get("etat", 0, ("p",)) is None              # rév <= known : déjà couverte (remplacée / purgée)


def test_subscribe_priority_and_ready_queue():
    A, B = Net(0), Net(1)
    for k, d in ((("bloc", 0, 0), 1), (("drone",), 2), (("sub", 1), 3), (("cerveau", "offre"), 4)):
        A.publish("etat", k, (d,), t=0)
    A.publish("etat", ("bloc", 0, 0), (5,), t=0)        # remplace la 1re : une seule en attente
    log, ready = [], {"sem": False}
    B.subscribe(("bloc",), lambda it: log.append(("sem", it.data)), ready=lambda: ready["sem"], priority=2)
    B.subscribe(("drone",), lambda it: log.append(("world", it.data)), priority=1)
    B.subscribe(("sub",), lambda it: log.append(("slam", it.data)), priority=0)
    B.default_handler = lambda it: log.append(("brain", it.data))
    _exchange([A, B], 0)
    _exchange([A, B], 1)
    B.dispatch()
    assert log == [("slam", (3,)), ("world", (2,)), ("brain", (4,))]
    log.clear()
    B.dispatch()
    assert log == []
    ready["sem"] = True
    B.dispatch()
    assert log == [("sem", (5,))]


# ---------------------------------------------------------------------- world.py
def test_closed_and_opening_causal_cancel():
    W = World(0)
    W.add_closed(100, (0.0, 0.0))
    W.add_closed(300, (40.0, 0.0))
    W.note_openings([(200, np.array((10.0, 10.0)), 30.0)])
    pts = W.closed_points()
    assert len(pts) == 1 and np.allclose(pts[0], (40.0, 0.0))     # fermée après l'ouverture : reste fermée
    # même résultat chez un autre drone qui reçoit les faits dans un autre ordre
    A, B = Net(0), Net(1)
    for st, key, d, tf in reversed(W.meta_out()):
        A.publish(st, key, d, t=tf)
    _exchange([A, B], 400)
    _exchange([A, B], 401)
    WB = World(1)
    _drain(B, WB)
    assert [tuple(p) for p in WB.closed_points()] == [tuple(p) for p in pts]


def test_home_shared_and_rescue_deterministic():
    A, B = Net(0), Net(1)
    WA, WB = World(0), World(1)
    WA.home = np.array((10.0, 20.0))
    for st, key, d in WA.comm_out(0, None, "idle", False, [], None, []):
        A.publish(st, key, d, t=0)
    _exchange([A, B], 0)
    _exchange([A, B], 1)
    _drain(B, WB)
    assert np.allclose(WB.homes()[0], (10.0, 20.0))
    W1, W2 = World(5), World(5)
    for w, order in ((W1, (3, 1, 2)), (W2, (2, 3, 1))):
        for o in order:
            w.comm_in(Item(o, "etat", ("secours",), 1, (100.0 * o, 0.0), 0, None))
    assert np.allclose(W1.rescue(None), W2.rescue(None)) and np.allclose(W1.rescue(None), (100.0, 0.0))


# ---------------------------------------------------------------------- semantic.py
def _map(known_cols: int, size: int = 128):
    """Carte 3 px : murs autour, libre vu sur les `known_cols` premières colonnes, le reste inconnu."""
    L = np.zeros((size, size), np.float32)
    L[:, :known_cols] = -2.0
    L[:2, :known_cols] = 3.0
    L[:, :2] = 3.0
    return L


def _block_item(origin, key, open_t, n, ver, items=(), rev=1):
    return Item(origin, "petit", ("bloc",) + tuple(key), rev, (open_t, n, ver, tuple(items)), 0, None)


def test_block_rank_total_order():
    assert block_rank((500, 0, 3, 1)) > block_rank((0, 999, 1, 9))       # ouverture d'abord
    assert block_rank((0, 200, 3, 1)) > block_rank((0, 80, 1, 9))        # puis le plus renseigné
    assert block_rank((0, 80, 1, 1)) > block_rank((0, 80, 3, 9))         # puis le plus petit identifiant
    assert block_rank((0, 80, 1, 2)) > block_rank((0, 80, 1, 1))         # puis la plus récente du même auteur


def test_received_richer_block_not_overwritten_by_partial_local():
    p = Params()
    sm = SemanticMap(p, me=5, origin=(0.0, 0.0))
    door = ("porte", (40.0, 40.0), (40.0, 80.0), 77)
    sm.comm_in(_block_item(1, (0, 0), 0, 200, 1, [door]))
    assert sm._bmeta[(0, 0)][:3] == (0, 200, 1)
    sm.update(_map(20), (0.0, 0.0), 10)                  # recalcul local, bloc (0, 0) à moitié connu (n < 200)
    assert sm._bmeta[(0, 0)][2] == 1                     # la description reçue reste
    assert [c["id"] for c in sm._blocks[(0, 0)]] == [77]
    assert all(tuple(key[1:]) != (0, 0) for _, key, *_ in sm.comm_out(11) if key[0] == "bloc")
    # une ouverture plus récente dans le bloc : ma redescription (open_t = 500) bat l'ancienne
    sm.note_opening(500, (40.0, 40.0))
    sm.update(_map(20), (0.0, 0.0), 520)
    assert sm._bmeta[(0, 0)][0] == 500 and sm._bmeta[(0, 0)][2] == 5
    # puis un vieux bloc (open_t = 0) reçu, même très renseigné, ne repasse pas devant
    sm.comm_in(_block_item(2, (0, 0), 0, 256, 7, [door], rev=2))
    assert sm._bmeta[(0, 0)][2] == 5
    out = [d for _, key, d in sm.comm_out(521) if tuple(key[1:]) == (0, 0)]
    assert out and out[0][0] == 500                       # publié avec son open_t


def test_same_origin_update_with_same_n_accepted():
    """Avant : une redescription du même auteur au même n était rejetée (égalité d'origine)."""
    sm = SemanticMap(Params(), me=5, origin=(0.0, 0.0))
    sm.comm_in(_block_item(1, (2, 2), 0, 100, 1, [("porte", (200.0, 200.0), (200.0, 240.0), 1)]))
    sm.comm_in(_block_item(1, (2, 2), 0, 100, 2, [], rev=2))
    assert sm._bmeta[(2, 2)] == (0, 100, 1, 2) and sm._blocks[(2, 2)] == []


def test_no_zone_channel_and_zone_gates_hook():
    sm = SemanticMap(Params(), me=0, origin=(0.0, 0.0))
    sm.zone_cross("radio", (0.0, 0.0), (10.0, 0.0), True)
    assert not any(key[0] == "zone" for _, key, *_ in sm.comm_out(0))
    sm.zone_gates = lambda kind: [(100.0, 50.0, 1.0, 0.0)] if kind == "radio" else []
    cl = sm._zone_clusters("radio")
    assert len(cl) == 1 and np.allclose(cl[0][0], (100.0, 50.0))


def test_zcell_keys_are_bounded_and_received_cells_feed_the_other_drone():
    """1 000 allers-retours dans la même zone sans radio : pas une clé zcell de plus ; les cellules publiées arrivent
    chez l'autre (même repère) et le NoComModel les lit."""
    from types import SimpleNamespace

    from swarm_rescue.solutions.agent_slam.zones import Zones

    a = SemanticMap(Params(), me=0, origin=(0.0, 0.0))
    keys, out = set(), []
    for t in range(2000):
        x = 10.0 + 150.0 * abs(((t % 40) - 20) / 20.0)        # va-et-vient de 150 px
        a.zone_inside("radio", (x, 60.0), True)
        a.zone_inside("radio", (x + 500.0, 60.0), False)        # avec radio : rien
        for st, key, data in a.comm_out(t):
            if key[0] == "zcell":
                keys.add(key)
                out.append(SimpleNamespace(key=key, data=data, origin=0))
    assert len(keys) == 1 and len(a.zcells("radio")) == 7
    assert not any(k[0] == "in" for k in keys)
    b = SemanticMap(Params(), me=1, origin=(0.0, 0.0))
    for it in out:
        b.comm_in(it)
    assert b.zcells("radio") == a.zcells("radio")
    z = Zones(b)
    z.nocom.sync()
    assert z.nocom.contains((85.0, 60.0)) and not z.nocom.contains((85.0, 300.0))


def test_world_ignores_stale_relayed_drone_position():
    """Une position de drone relayée en retard ne remplace pas une plus récente (world.py)."""
    from swarm_rescue.solutions.agent_slam.world import World

    w = World(me=0)
    w.comm_in(Item(2, "etat", ("drone",), 2, (200, 100.0, 20.0, "explore", False, True), 200, None))
    assert w.drones[2][:3] == (200, 100.0, 20.0)
    # Relais tardif (t=150 < 200) : ignoré
    w.comm_in(Item(2, "etat", ("drone",), 1, (150, -50.0, 0.0, "explore", False, True), 150, None))
    assert w.drones[2][:3] == (200, 100.0, 20.0)
    # Position plus récente (t=210) : acceptée
    w.comm_in(Item(2, "etat", ("drone",), 3, (210, 120.0, 25.0, "rescue", True, True), 210, None))
    assert w.drones[2][:5] == (210, 120.0, 25.0, "rescue", True)

