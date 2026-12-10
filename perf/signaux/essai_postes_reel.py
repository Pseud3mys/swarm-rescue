"""Pose et lecture EN SIMULATION dans une vraie carte, aux postes détectés (postes.py).
Donneur générique : se place devant le poste (GPS), pousse le blessé contre la face le long de la normale, lâche, recule.
Lecteur générique : passe sans s'arrêter, situe le blessé vu (GPS + boussole + sémantique + lidar) et prend le poste le
plus proche de TOUTE la liste de la carte.

    python essai_postes_reel.py CARTE CONTEXTE NB [DEPART]      # CONTEXTE : porte, "fin de mur", couloir...
"""
from __future__ import annotations

import math
import sys

import numpy as np

from banc import Banc, ScriptDrone, brake, goto, pose
from canal_danse import world_cmd
from canal_pince import wounded_seen
from audit_sites import all_maps, vraie_carte
from postes import depuis_grille, detect
from swarm_rescue.simulation.elements.wounded_person import WoundedPerson


class Donneur:
    def __init__(self, p, n, start):
        self.p, self.n = np.array(p, float), np.array(n, float)
        self.start = start
        self.th = math.atan2(-n[1], -n[0])
        self.phase, self.k, self.stall = "take", 0, 0

    def step(self, d):
        self.k += 1
        x, y, th = pose(d)
        v = float(np.hypot(*d.measured_velocity()))
        rot = max(-1.0, min(1.0, 2.0 * ((self.th - th + math.pi) % (2 * math.pi) - math.pi)))
        if self.phase == "take":
            held = bool(d.grasped_wounded_persons())
            if (self.k > 35 and held) or self.k > 90:
                self.phase, self.k, self.saisi = "align", 0, held
            return {"forward": 0.2 if (self.k < 20 or not held) else 0.0, "lateral": 0.0, "rotation": rot, "grasper": 1}
        if self.phase == "align":                         # sur la droite du poste, avant de pousser
            c, dist = goto(d, self.p + self.n * self.start, speed=0.3, grasp=1, face=self.th, tol=3.0)
            if (dist < 4.0 and v < 0.5) or self.k > 80:
                self.phase, self.k = "push", 0
            return c
        if self.phase == "push":
            t = np.array([-self.n[1], self.n[0]])
            cross = float((np.array([x, y]) - self.p) @ t)
            dirw = -self.n - t * max(-0.4, min(0.4, cross / 15.0))
            c = world_cmd(d, float(dirw[0]), float(dirw[1]), 0.28)
            c["grasper"], c["rotation"] = 1, rot
            self.stall = self.stall + 1 if (self.k > 12 and v < 0.35) else 0
            if self.stall >= 8 or self.k > 200:
                self.phase, self.k = "release", 0
            return c
        if self.phase == "release":
            if self.k > 6:
                self.phase, self.k = "leave", 0
            return brake(d, grasp=0)
        c, dist = goto(d, self.p + self.n * max(self.start, 60.0), speed=0.4, grasp=0, face=self.th)
        if dist < 8 or self.k > 60:
            self.phase = "done"
        return c


class Lecteur:
    def __init__(self, a, b, spots, tol=25.0):
        self.a, self.b, self.spots, self.k, self.hits, self.tol = a, b, spots, 0, [], tol

    def step(self, d):
        self.k += 1
        for (wx, wy), grasped in wounded_seen(d):
            dist = [math.hypot(wx - q[0], wy - q[1]) for q in self.spots[0]]
            i = int(np.argmin(dist))
            if not grasped and dist[i] <= self.tol:
                self.hits.append((i, dist[i]))
        return goto(d, self.b, speed=0.35, face=math.atan2(self.b[1] - self.a[1], self.b[0] - self.a[0]), tol=6.0)[0]


def lane(c, p, n):
    """voie de passage libre devant le poste : segment parallèle à la face, à 90 puis 60 px, 200 puis 120 px de long."""
    t = np.array([-n[1], n[0]])

    def free_disk(q):
        x, y = (np.round(q + c.off)).astype(int)
        return c.inside(q + c.off) and c.D[y, x] >= 16
    for dist in (90.0, 65.0, 45.0):
        for half in (110.0, 70.0, 40.0):
            for sg, shift in ((1.0, 0.0), (-1.0, 0.0), (1.0, 60.0), (1.0, -60.0), (-1.0, 60.0), (-1.0, -60.0)):
                a, b = p + n * dist + t * (shift - half * sg), p + n * dist + t * (shift + half * sg)
                if all(free_disk(a + (b - a) * u) for u in np.linspace(0, 1, 20)):
                    return a, b
    return None


def free_ray(c, p, n):
    g = c.ray(p + c.off, n, 200.0)
    return 200.0 if g is None else g


class Partie(Banc):
    def __init__(self, name):                                    # la vraie carte, sans ses drones
        m = all_maps()[name](drone_type=ScriptDrone, zones_config=())
        self.map, self.pg = m, m._playground
        for d in list(self.pg.agents):
            self.pg.remove(d, definitive=True)
        self.drones, self.t = [], 1

    def add_drone(self, xy, th):
        d = ScriptDrone(identifier=len(self.drones))
        self.pg.add(d, ((float(xy[0]), float(xy[1])), th))
        self.drones.append(d)
        return d


def essai(name, c, spots, k, lues=None):
    pos, labels = spots
    lpos, llab = lues or spots                                  # ce que le lecteur connaît (grille bruitée de l'agent)
    p, n = np.array(pos[k], float), np.array(labels[k][2], float)
    room = free_ray(c, p, n)
    start = min(75.0, room - 16.0)
    if start < 40:
        return dict(echec="pas de place pour approcher")
    g = Partie(name)
    th = math.atan2(-n[1], -n[0])
    d0 = p + n * min(start + 15.0, room - 14.0)
    wp = WoundedPerson(rescue_center=g.map._rescue_center)
    g.pg.add(wp, ((float(d0[0] - n[0] * 32), float(d0[1] - n[1] * 32)), 0))
    G = g.add_drone(d0, th)
    g.pg.step()
    G.script = Donneur(p, n, start)
    while G.script.phase != "done" and g.t < 600:
        g.step(1)
    g.step(20)
    w = np.array(wp.true_position(), float)
    t = np.array([-n[1], n[0]])
    out = dict(saisi=getattr(G.script, "saisi", None), pas=g.t, pv=G.drone_health, phase=G.script.phase, ecart_normal=round(float((w - p) @ n), 1),
               ecart_long=round(float((w - p) @ t), 1))
    ln = lane(c, p, n)
    if ln is None:
        out["lecture"] = "pas de voie"
        return out
    g.pg.remove(G, definitive=True)
    g.drones = []
    R = g.add_drone(ln[0], math.atan2(ln[1][1] - ln[0][1], ln[1][0] - ln[0][0]))
    g.pg.step()
    R.script = Lecteur(ln[0], ln[1], (lpos, llab), tol=32.0 if lues else 25.0)
    for _ in range(220):
        g.step(1)
        if math.hypot(*(np.array(R.true_position()) - ln[1])) < 10:
            break
    hits = R.script.hits
    if not hits:
        out["lecture"] = "rien lu"
    else:
        ids = [i for i, _ in hits]
        best = max(set(ids), key=ids.count)
        ctx = lambda lab: lab[0].split(" (")[0]
        out["lecture"] = dict(juste=ctx(llab[best]) == ctx(labels[k]) and llab[best][1] == labels[k][1]
                              and math.hypot(lpos[best][0] - p[0], lpos[best][1] - p[1]) <= 32.0, lu=llab[best][:2],
                              voix=f"{ids.count(best)}/{len(ids)}", ecart=round(float(np.median([e for i, e in hits if i == best])), 1))
    return out


def liste(sites):
    pos, labels = [], []
    for s in sites:
        for cl in s["classes"]:
            pos.append((cl["x"], cl["y"]))
            labels.append((f"{s['contexte']} ({s['x']},{s['y']})", cl["nom"], (cl["nx"], cl["ny"])))
    return pos, labels


def main():
    argv = list(sys.argv[1:])
    grille = None
    if "--grille" in argv:                                      # le lecteur n'a que les postes de cette grille sauvegardée
        i = argv.index("--grille")
        grille = argv[i + 1]
        del argv[i:i + 2]
    name, ctx, nb = argv[0], argv[1], int(argv[2])
    first = int(argv[3]) if len(argv) > 3 else 0
    c, base, nat = vraie_carte(name)
    pos, labels = liste(detect(c, base_xy=base, naturels=nat))
    lues = None
    if grille:
        H, W = c.occ.shape
        view = np.load(grille, allow_pickle=True)["map_d0"][-1]
        lues = liste(detect(depuis_grille(view, 8, ((W - 120) / 2, (H - 120) / 2)), base_xy=base))
    cand = [i for i, l in enumerate(labels) if l[0].startswith(ctx + " (")]
    if lues:                                                    # seulement les postes que le lecteur a aussi trouvés
        connus = [i for i in cand if any(math.hypot(pos[i][0] - q[0], pos[i][1] - q[1]) <= 32 for q in lues[0])]
        print(f"postes {ctx} : {len(cand)} sur la vraie carte, {len(connus)} aussi sur la grille", flush=True)
        cand = connus
    step = max(1, len(cand) // max(nb + first, 1))
    for i in cand[::step][first:first + nb]:
        try:
            r = essai(name, c, (pos, labels), i, lues)
        except Exception as e:                                   # noqa: BLE001
            r = dict(erreur=f"{type(e).__name__}: {e}")
        print(f"{name} {labels[i][0]} [{labels[i][1]}] {r}", flush=True)


if __name__ == "__main__":
    main()
