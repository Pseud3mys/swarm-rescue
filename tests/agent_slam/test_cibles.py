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


def glide(v0=8.0, n_before=20, n=80):         # MapKill04 : ~8,7 px/pas à l'entrée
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


def test_balise_va_a_la_piste_la_plus_proche():
    """Un drone vivant qui passe à côté d'une épave (balise à 20 px d'elle) n'en fait pas une piste vivante."""
    v = VieDrones()
    epave = trk(1, (100.0, 0.0))
    passant = trk(2, (120.0, 0.0))
    for t in range(60):
        epave.t = passant.t = t
        v.hear(t, 9, (120.0, 0.0))                       # la balise du passant, à 20 px de l'épave, 0 px de sa piste
        v.update(t, [epave, passant])
    assert v.state[1].qui is None and v.state[1].etat == ARRET
    assert v.state[2].qui == 9


def test_centre_qui_saute_entre_deux_epaves_n_est_pas_une_propulsion():
    """Deux épaves à 36 px : le centre de la piste saute de ~20 px d'un pas à l'autre. Pas une preuve de vie."""
    pts = [(429.0, 98.0) if t % 2 == 0 else (409.0, 108.0) for t in range(80)]
    s = run(pts, noise=1.0)
    assert s.etat == ARRET and s.obs > 30


def test_repos_lent_sans_commande_n_est_pas_une_glissade():
    """Un drone vivant laissé sans commande à 3 px/pas ralentit comme une épave : trop lent pour juger (vu sur M02)."""
    s = run(glide(v0=3.0))
    assert s.glide_t is None


def test_piste_jeune_qui_roule_n_est_pas_arretee():
    """Une piste toute neuve qui roule (< 2 SEG mesures) ne compte pas de pas arrêtée."""
    s = run([(5.0 * i, 0.0) for i in range(10)])
    assert s.obs == 0 and s.t_still is None


def test_tas_d_epaves_ne_gele_pas_le_compte():
    """MapKill04 g7 : trois épaves à moins de 35 px ; une épave voisine sans preuve de vie ne gèle pas le compte."""
    v = VieDrones()
    a, b = trk(1, (0.0, 0.0)), trk(2, (30.0, 0.0))
    for t in range(60):
        a.t = b.t = t
        v.update(t, [a, b])
    assert v.state[1].obs > 30 and v.state[2].obs > 30


def test_bouchon_de_vivants_gele_le_compte():
    """Un vivant qui roulait (preuve) et s'arrête collé à un autre : le compte de l'autre reste gelé."""
    v = VieDrones()
    a, b = trk(1, (0.0, 0.0)), trk(2, (-200.0, 0.0))
    for t in range(80):
        a.t = b.t = t
        b.pos = np.array((min(-200.0 + 5.0 * t, -30.0), 0.0))
        v.update(t, [a, b])
    assert v.state[2].t_proof > 0
    assert v.state[1].obs < 50


def test_doublon_d_une_piste_prouvee_est_vivant():
    """MapKill04 g8 : deux pistes pour D1 garé (vu de 190 px) ; la balise va à la plus proche, l'autre passait orange."""
    v = VieDrones()
    a, b = trk(1, (0.0, 0.0)), trk(2, (8.0, 6.0))
    for t in range(40):
        a.t = b.t = t
        v.hear(t, 4, (0.0, 0.0), True, (0.0, 0.0))
        v.update(t, [a, b])
    assert v.state[2].obs == 0 and v.state[2].etat == VIVANT


def test_balise_d_un_immobile_gardee_quand_la_piste_n_est_pas_mesuree_ce_pas():
    v = VieDrones()
    a = trk(1, (0.0, 0.0))
    for t in range(40):
        a.t = t if t % 5 else t - 1                 # piste pas mesurée les pas de balise
        if t % 5 == 0:
            v.hear(t, 4, (0.0, 0.0), True, (0.0, 0.0))
        v.update(t, [a])
    assert v.state[1].obs < 3
