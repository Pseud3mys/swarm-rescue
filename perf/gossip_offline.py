"""Test hors ligne du partage de carte (comms.Gossip), sans simulateur : quelques WorldModel reliés par un lien qu'on
contrôle pas à pas.

    python perf/gossip_offline.py

Cas vérifiés (OK / ÉCHEC) :
  1. pièce reçue hors séquence : B détient la tuile la plus récente de A sans la plage complète (paquet perdu), A s'en
     va ; B et C ont la même version de la couche de A. C doit quand même la recevoir (avant : jamais, à versions
     égales personne n'envoyait rien : « à jour mais troué », vu sur la carte 01) ;
  2. lien qui clignote (bord de portée) : A a 252 versions d'avance sur B ; B doit rattraper quel que soit le motif du
     lien (avant : un lien établi un pas sur deux ne passait jamais rien, le curseur avançait sur des paquets perdus) ;
  3. coût : tuiles envoyées sur lien continu (ne doit pas exploser avec le cas 1).
"""
from __future__ import annotations

import os
import random
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "src"))
from swarm_rescue.solutions.swarm.comms import Gossip  # noqa: E402
from swarm_rescue.solutions.swarm.world import WorldModel  # noqa: E402

SIZE = (1700, 1100)


def node(me):
    w = WorldModel(me, SIZE)
    return w, Gossip(w)


def paint(w, k):
    """Du libre sur la tuile k de MA couche : une révision par tuile."""
    C = w.map.C
    x0, y0 = (k % w.map.ncx) * C, (k // w.map.ncx) % w.map.ncy * C
    ix, iy = np.meshgrid(np.arange(x0, x0 + C), np.arange(y0, y0 + C), indexing="ij")
    w.map.add_evidence(w.me, ix, iy, -15.0)


def step(nodes, link, t):
    """Un pas : chacun construit son paquet, puis reçoit ceux des voisins dont le lien est établi."""
    pk = {i: g.build_packet(t) for i, (w, g) in nodes.items()}
    for i, (w, g) in nodes.items():
        g.ingest([pk[j] for j in nodes if j != i and link(i, j, t)], t)


def case_out_of_order() -> bool:
    A, _ = node(0)
    B, gB = node(1)
    Cn, gC = node(2)
    for k in range(3):
        paint(A, k)
    tiles = A.map.tiles_after(0, 0)
    _, cx, cy = tiles[-1]
    B.map.apply_patch(A.map.export_patch(0, cx, cy))      # la plus récente seulement, sans plage (paquet perdu)
    nodes = {1: (B, gB), 2: (Cn, gC)}
    for t in range(1, 60):
        step(nodes, lambda i, j, t: True, t)
    ok = int(Cn.map.rev[0, cx, cy]) == int(A.map.rev[0, cx, cy]) and \
        bool((Cn.map.layers[0] == B.map.layers[0]).all()) if 0 in Cn.map.layers else False
    print(f"1. pièce hors séquence, versions égales : C l'a reçue ? {'OK' if ok else 'ÉCHEC'}")
    return ok


def case_flicker() -> bool:
    patterns = (("continu", lambda t: True), ("1 pas sur 2", lambda t: t % 2 == 0), ("2 pas sur 5", lambda t: t % 5 < 2),
                ("aléatoire 30 %", lambda t: random.Random(t).random() < 0.3), ("3 pas tous les 10", lambda t: t % 10 < 3),
                ("aléatoire 10 %", lambda t: random.Random(1000 + t).random() < 0.1))
    good = True
    for name, up in patterns:
        A, gA = node(0)
        B, gB = node(1)
        for k in range(400):
            paint(A, k)
        nodes = {0: (A, gA), 1: (B, gB)}
        done = None
        for t in range(1, 600):
            step(nodes, lambda i, j, t: up(t), t)
            if done is None and B.map.known[0] >= A.map.known[0] and bool((B.map.layers[0] == A.map._pub[0]).all()):
                done = t
        ok = done is not None
        good &= ok
        print(f"2. lien {name:18s} : B à jour au pas {done}  {'OK' if ok else 'ÉCHEC'}  "
              f"(tuiles envoyées par A : {gA.stats['sent_patches']})")
    return good


def main():
    r1 = case_out_of_order()
    r2 = case_flicker()
    print("RÉSULTAT :", "OK" if r1 and r2 else "ÉCHEC")
    return 0 if r1 and r2 else 1


if __name__ == "__main__":
    sys.exit(main())
