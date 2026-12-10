"""Pose au poste (carte vraie), lecture SANS carte (lecteur_local.lire) : le passant ne connaît rien du décor.

    python essai_lecture_locale.py CARTE CONTEXTE NB [DEPART]
"""
from __future__ import annotations

import collections
import math
import sys

import numpy as np

from banc import goto
from essai_postes_reel import Donneur, Partie, free_ray, lane, liste
from audit_sites import vraie_carte
from lecteur_local import lire
from postes import detect
from swarm_rescue.simulation.elements.wounded_person import WoundedPerson


def attendu(contexte, nom):
    side = 1 if "droit" in nom else -1
    if nom.startswith("bout "):
        return ("bout", side, "")
    if nom in ("haut", "bas", "droite", "gauche", "bout"):
        return None
    return ("rentrant" if contexte == "angle intérieur" else "sortant", side, nom.split()[-1])


class Passant:
    def __init__(self, a, b):
        self.a, self.b, self.reads = a, b, []

    def step(self, d):
        r = lire(d)
        if r:
            self.reads.append(r)
        return goto(d, self.b, speed=0.35, face=math.atan2(self.b[1] - self.a[1], self.b[0] - self.a[0]), tol=6.0)[0]


def essai(name, c, pos, labels, k):
    p, n = np.array(pos[k], float), np.array(labels[k][2], float)
    room = free_ray(c, p, n)
    start = min(75.0, room - 16.0)
    ln = lane(c, p, n)
    if start < 40 or ln is None:
        return dict(lu="pas de place" if start < 40 else "pas de voie")
    g = Partie(name)
    d0 = p + n * min(start + 15.0, room - 14.0)
    wp = WoundedPerson(rescue_center=g.map._rescue_center)
    g.pg.add(wp, ((float(d0[0] - n[0] * 32), float(d0[1] - n[1] * 32)), 0))
    G = g.add_drone(d0, math.atan2(-n[1], -n[0]))
    g.pg.step()
    G.script = Donneur(p, n, start)
    while G.script.phase != "done" and g.t < 600:
        g.step(1)
    g.step(20)
    w = np.array(wp.true_position(), float)
    pose_err = round(float(np.hypot(*(w - p))), 1)
    g.pg.remove(G, definitive=True)
    g.drones = []
    R = g.add_drone(ln[0], math.atan2(ln[1][1] - ln[0][1], ln[1][0] - ln[0][0]))
    g.pg.step()
    R.script = Passant(ln[0], ln[1])
    for _ in range(220):
        g.step(1)
        if math.hypot(*(np.array(R.true_position()) - ln[1])) < 10:
            break
    reads = R.script.reads
    if not reads:
        return dict(lu="rien", pose=pose_err)
    cnt = collections.Counter(r[0] for r in reads)
    best, votes = cnt.most_common(1)[0]
    return dict(lu=best, voix=f"{votes}/{len(reads)}", dist=round(float(np.median([r[1] for r in reads if r[0] == best]))),
                pose=pose_err)


def main():
    name, ctx, nb = sys.argv[1], sys.argv[2], int(sys.argv[3])
    first = int(sys.argv[4]) if len(sys.argv) > 4 else 0
    c, base, nat = vraie_carte(name)
    pos, labels = liste(detect(c, base_xy=base, naturels=nat))
    cand = [i for i, l in enumerate(labels) if l[0].startswith(ctx + " (") and attendu(ctx, l[1])]
    step = max(1, len(cand) // max(nb + first, 1))
    bilan = collections.Counter()
    for i in cand[::step][first:first + nb]:
        want = attendu(ctx, labels[i][1])
        r = essai(name, c, pos, labels, i)
        res = "juste" if r["lu"] == want else "sans" if isinstance(r["lu"], str) else "faux"
        bilan[res] += 1
        print(f"{name[:18]} {labels[i][0]} [{labels[i][1]}] attendu {want} {res.upper()} {r}", flush=True)
    print("bilan", name, ctx, dict(bilan), flush=True)


if __name__ == "__main__":
    main()
