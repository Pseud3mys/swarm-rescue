"""cibles.py : classements des pistes (phase 1) et état de vie des drones (glissade, arrêt sans preuve)."""
from types import SimpleNamespace

import numpy as np

from swarm_rescue.solutions.agent_slam.cibles import (ARRET, GLISSE, VIVANT, Cibles, VieDrones, allure, bouge,
                                                      speed)
from swarm_rescue.solutions.agent_slam.tracks import DRONE, WOUNDED

RNG = np.random.default_rng(3)


def trk(i, pos, vel=(0.0, 0.0), t=0, kind=DRONE, lost=False):
    return SimpleNamespace(id=i, kind=kind, pos=np.array(pos, float), vel=np.array(vel, float), t=t, lost=lost)


def test_classements_memes_seuils():
    assert allure(trk(0, (0, 0), (0.2, 0.0))) == "arrêté"
    assert allure(trk(0, (0, 0), (0.5, 0.0))) == "lent"
    assert allure(trk(0, (0, 0), (2.0, 0.0))) == "rapide"
    assert bouge(trk(0, (0, 0), (0.6, 0.0))) and not bouge(trk(0, (0, 0), (0.5, 0.0)))
    assert abs(speed(trk(0, (0, 0), (3.0, 4.0))) - 5.0) < 1e-9
    tr = SimpleNamespace(tracks=[trk(0, (0, 0), t=10), trk(1, (50, 0), t=6), trk(2, (9, 9), t=10, lost=True),
                                 trk(3, (5, 5), t=10, kind=WOUNDED)], carried_now=[np.array((60.0, 0.0))])
    c = Cibles(tr)
    assert [q.id for q in c.drones(10)] == [0]
    assert [q.id for q in c.drones(10, vu=None)] == [0, 1]
    assert c.porteur((50.0, 0.0)) and not c.porteur((0.0, 0.0))
    others = [(np.array((50.0, 0.0)), np.array((1.0, 0.0)))]
    assert len(c.charges(np.array((0.0, 0.0)), others, carrying=False)) == 1


def run(path, beacons=None, noise=2.0):
    v = VieDrones()
    q = trk(7, path[0])
    for t, p in enumerate(path):
        q.pos, q.t = np.array(p, float) + RNG.normal(0.0, noise, 2), t
        if beacons and t in beacons:
            v.hear(t, 4, p)
        v.update(t, [q])
    return v.state[7]


def glide(v0=5.0, n_before=20, n=80):
    pts, x = [], 0.0
    for _ in range(n_before):
        x += v0
        pts.append((x, 0.0))
    v = v0
    for _ in range(n):
        v *= 0.95
        x += v
        pts.append((x, 0.0))
    return pts


def test_glissade_reconnue_puis_arret_sans_preuve():
    s = run(glide())
    assert s.glide_t is not None and s.death is not None
    assert s.etat == ARRET and s.obs > 20


def test_vivant_qui_roule_puis_freine_fort():
    pts, x = [], 0.0
    for v in [5.0] * 40 + [3.0, 1.0] + [0.0] * 40:
        x += v
        pts.append((x, 0.0))
    s = run(pts)
    assert s.glide_t is None                         # freinage franc : pas une glissade
    assert s.etat == ARRET                           # arrêté, pas encore prouvé vivant depuis l'arrêt


def test_balise_preuve_de_vie():
    pts = [(0.0, 0.0)] * 60
    s = run(pts, beacons={50, 55})
    assert s.etat == VIVANT or s.obs == 0
    assert s.qui == 4


def test_glissade_levee_par_reprise():
    pts = glide(n=12)
    x = pts[-1][0]
    for _ in range(20):
        x += 5.0
        pts.append((x, 0.0))
    s = run(pts)
    assert s.etat == VIVANT and s.glide_t is None


def test_etat_glisse_pendant_le_ralentissement():
    v = VieDrones()
    q = trk(1, (0, 0))
    seen = set()
    for t, p in enumerate(glide(v0=6.0, n=30)):
        q.pos, q.t = np.array(p, float), t
        v.update(t, [q])
        seen.add(v.state[1].etat)
    assert GLISSE in seen
