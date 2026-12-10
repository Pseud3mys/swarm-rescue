"""Bout en bout SANS CARTE : le donneur arrive dans le coin (point de départ tiré de la carte, comme s'il y avait été
envoyé), choisit son poste au lidar (selecteur), pose, vérifie ; le passant lit au lidar (lecteur_local).

    python essai_selecteur.py CARTE NB [DEPART]
"""
from __future__ import annotations

import collections
import math
import sys

import numpy as np

from banc import brake, goto, pose
from essai_postes_reel import Donneur, Partie, lane, liste
from essai_lecture_locale import Passant
from audit_sites import vraie_carte
from postes import detect
from lecteur_local import lire
from selecteur import candidats
from swarm_rescue.simulation.elements.wounded_person import WoundedPerson


class DonneurLidar:
    """regarde (10 pas), choisit le poste le plus stable et le plus proche, pose, recule."""

    def __init__(self):
        self.k, self.seen, self.sub, self.choix = 0, [], None, None
        self.relu, self.after = [], 0

    def step(self, d):
        self.k += 1
        x, y, th = pose(d)
        if self.sub is not None:
            if self.sub.phase == "done":                          # vérification : le donneur relit sa propre pose
                self.after += 1
                r = lire(d)
                if r:
                    self.relu.append(r[0])
                self.phase = "done" if self.after >= 10 else "verif"
                return brake(d)
            c = self.sub.step(d)
            self.phase = "verif" if self.sub.phase == "done" else self.sub.phase
            return c
        R = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])
        for cd in candidats(d.lidar_values(), d.lidar().ray_angles):
            p, n = np.array([x, y]) + R @ cd["p"], R @ cd["n"]
            for s in self.seen:
                if s["nom"] == cd["nom"] and np.hypot(*(s["p"] - p)) < 25.0:
                    s["p"], s["n"], s["k"] = (s["p"] * s["k"] + p) / (s["k"] + 1), n, s["k"] + 1
                    break
            else:
                self.seen.append(dict(nom=cd["nom"], p=p, n=n, k=1))
        if self.k >= 12:
            good = [s for s in self.seen if s["k"] >= 7]
            if not good:
                self.phase = "rien"
            else:
                self.choix = min(good, key=lambda s: np.hypot(*(s["p"] - (x, y))))
                n = self.choix["n"] / np.hypot(*self.choix["n"])
                self.sub = Donneur(self.choix["p"], n, 60.0)
                self.sub.phase, self.sub.k, self.sub.saisi = "align", 0, True
        return brake(d, grasp=1)


def essai(name, c, p, n):
    """p, n : le poste de la carte qui sert seulement à choisir le point de départ."""
    start = p + n * 95.0 + np.array([-n[1], n[0]]) * 25.0
    q = np.round(start + c.off).astype(int)
    if not c.inside(q) or c.D[q[1], q[0]] < 25:
        return None
    ln = lane(c, p, n)
    g = Partie(name)
    th = math.atan2(-n[1], -n[0])
    wp = WoundedPerson(rescue_center=g.map._rescue_center)
    g.pg.add(wp, ((float(start[0] - n[0] * 31), float(start[1] - n[1] * 31)), 0))
    G = g.add_drone(start, th)
    g.pg.step()
    G.script = Donneur(start, n, 0.0)                           # saisit seulement
    while G.script.phase == "take" and g.t < 150:
        g.step(1)
    if not G.grasped_wounded_persons():
        return dict(res="pas saisi")
    G.script = DonneurLidar()
    G.script.phase = "regarde"
    while G.script.phase not in ("done", "rien") and g.t < 700:
        g.step(1)
    if G.script.phase == "rien":
        return dict(res="aucun poste vu")
    g.step(20)
    ch = G.script.choix
    w = np.array(wp.true_position(), float)
    relu = collections.Counter(G.script.relu).most_common(1)
    verif = relu[0][0] == ch["nom"] if relu else False
    out = dict(nom=ch["nom"], pose=round(float(np.hypot(*(w - ch["p"]))), 1), pv=G.drone_health, verif=verif, pas=g.t)
    nn = ch["n"] / np.hypot(*ch["n"])
    ln = lane(c, w, nn) or ln
    if ln is None:
        out["res"] = "pas de voie"
        return out
    g.pg.remove(G, definitive=True)
    g.drones = []
    P = g.add_drone(ln[0], math.atan2(ln[1][1] - ln[0][1], ln[1][0] - ln[0][0]))
    g.pg.step()
    P.script = Passant(ln[0], ln[1])
    for _ in range(220):
        g.step(1)
        if math.hypot(*(np.array(P.true_position()) - ln[1])) < 10:
            break
    reads = P.script.reads
    best, votes = (collections.Counter(r[0] for r in reads).most_common(1) or [(None, 0)])[0]
    if votes < 3:                                               # moins de 3 lectures concordantes : on s'abstient
        out["res"] = "rien lu"
        return out
    out.update(res="juste" if best == ch["nom"] else "faux", lu=best, voix=f"{votes}/{len(reads)}")
    return out


def main():
    name, nb = sys.argv[1], int(sys.argv[2])
    first = int(sys.argv[3]) if len(sys.argv) > 3 else 0
    c, base, nat = vraie_carte(name)
    pos, labels = liste(detect(c, base_xy=base, naturels=nat))
    order = np.random.default_rng(3).permutation(len(pos))
    bilan, done = collections.Counter(), 0
    for i in order[first:]:
        if done >= nb:
            break
        r = essai(name, c, np.array(pos[i], float), np.array(labels[i][2], float))
        if r is None:
            continue
        done += 1
        bilan[r["res"]] += 1
        print(f"{name[:18]} près de {labels[i][0]} {r}", flush=True)
    print("bilan", name, dict(bilan), flush=True)


if __name__ == "__main__":
    main()
