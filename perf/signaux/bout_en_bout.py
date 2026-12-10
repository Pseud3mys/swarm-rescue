"""Bout en bout : mini carte SANS RADIO NULLE PART, deux blessés, deux drones scriptés (capteurs seuls).

  - E (explorateur) part de la base, croise le blessé W1 (sud, dans l'espace ouvert) sans pouvoir le porter (il vise
    l'autre), entre dans la pièce de l'est, prend W2 et le ramène vers la base.
  - H (en attente) est posté au milieu de la route de retour, ou, sans message, cherche tout seul (balayage en serpentin).

  avec    : E, qui porte W2, rencontre H et lui transmet BLESSE(W1) par la pince (M1) ; H va chercher W1.
  sans    : E ne dit rien ; H balaie la carte jusqu'à voir W1.
  perfect : H connaît W1 d'emblée (borne : message instantané et gratuit).

Mesure : pas jusqu'à W1 sauvé, W2 sauvé (la fin = le plus grand des deux). Une partie par appel :

    python perf/signaux/bout_en_bout.py avec|sans|perfect [graine]
"""
from __future__ import annotations

import math
import sys

import numpy as np

from banc import Banc, box, brake, goto, pose
from canal_pince import FlagReader, FlagSender, drones_seen, wounded_seen
from proto import Msg

BASE = (-560.0, 0.0)
W1, W2 = (150.0, -170.0), (500.0, 150.0)
H_POST = (-250.0, -60.0)
WALLS = [((300, 50), (650, 50)), ((300, 50), (300, 110)), ((300, 170), (300, 250))]   # pièce est, porte y 110..170


def fetch_step(d, guess, grasp_state):
    """Va vers guess en regardant ; quand un blessé est vu à moins de 120 px de guess, vise-le ; renvoie (cmd, saisi)."""
    held = len(d.grasped_wounded_persons()) > 0
    ws = wounded_seen(d)
    x, y, th = pose(d)
    if ws:
        p = min((w[0] for w in ws), key=lambda q: math.hypot(q[0] - guess[0], q[1] - guess[1]))
        if math.hypot(p[0] - guess[0], p[1] - guess[1]) < 120.0:
            grasp_state["seen"] = p
    tgt = grasp_state.get("seen", guess)
    face = math.atan2(tgt[1] - y, tgt[0] - x)
    cmd, dist = goto(d, tgt, speed=0.7, grasp=1 if math.hypot(tgt[0] - x, tgt[1] - y) < 60 else 0, face=face)
    return cmd, held


def carry_step(d, tgt, gate=70.0):
    x, y, _ = pose(d)
    face = math.atan2(tgt[1] - y, tgt[0] - x)
    cmd, dist = goto(d, tgt, speed=0.7, grasp=1, face=face)
    return cmd, dist


class Explorer:
    def __init__(self, tell):
        self.tell, self.mode, self.k = tell, "out", 0
        self.known_w1 = None
        self.sender = None
        self.told = False
        self.wps = [(0.0, -60.0), (150.0, -50.0), (250.0, 140.0), (380.0, 140.0)]
        self.i = 0
        self.gs = {}
        self.t_tell0 = self.t_tell1 = None
        self.k_home = None

    def step(self, d):
        self.k += 1
        x, y, _ = pose(d)
        for p, _f in wounded_seen(d):                      # W1 vu au passage (le sien, loin des autres)
            if math.hypot(p[0] - W1[0], p[1] - W1[1]) < 60 and self.known_w1 is None and self.mode == "out":
                self.known_w1 = p
        if self.mode == "out":
            c, dist = goto(d, self.wps[self.i], speed=0.8, face=math.atan2(self.wps[self.i][1] - y, self.wps[self.i][0] - x))
            if dist < 25:
                self.i += 1
                if self.i >= len(self.wps):
                    self.mode, self.gs = "take", {}
            return c
        if self.mode == "take":
            c, held = fetch_step(d, W2, self.gs)
            if held:
                self.mode, self.i = "back", 0
            return c
        if self.mode == "back":
            route = [(270.0, 140.0), H_POST]
            c, dist = carry_step(d, route[self.i])
            arrived = dist < 25
            if arrived and self.i < len(route) - 1:
                self.i += 1
                arrived = False
            peers = drones_seen(d)
            if (self.tell and not self.told and self.known_w1 is not None and peers
                    and min(math.hypot(q[0] - x, q[1] - y) for q in peers) < 200):
                self.mode = "tell"
                self.sender = FlagSender(Msg("BLESSE", self.known_w1[0], self.known_w1[1], 1), repeats=3, near=150.0,
                                         max_wait=160)
                self.t_tell0 = self.k
            elif arrived and self.i == len(route) - 1:
                self.mode = "home"
            return c
        if self.mode == "tell":
            c = self.sender.step(d)
            if self.sender.done:
                self.told, self.mode, self.t_tell1 = True, "home", self.k
            return c
        # home : porte jusqu'à la base, puis se range
        if self.mode == "home" and self.k > 30 and len(d.grasped_wounded_persons()) == 0 and self.k_home is not None:
            self.mode = "parked"
        if self.mode == "parked":
            return goto(d, (-420.0, -170.0), speed=0.6)[0]
        if self.k_home is None:
            self.k_home = self.k
        c, dist = carry_step(d, BASE)
        return c


class Helper:
    def __init__(self, mode):
        self.mode = mode                     # "avec" | "sans" | "perfect"
        self.reader = FlagReader()
        self.phase = "wait" if mode != "sans" else "search"
        self.target = None
        self.gs = {}
        self.k = 0
        self.t_msg = None
        # serpentin de recherche (sans message) : balaie la carte, départ vers l'est
        self.search = [(-200.0, 200.0), (200.0, 200.0), (200.0, 0.0), (-200.0, 0.0), (-200.0, -200.0), (200.0, -200.0)]
        self.si = 0
        if mode == "perfect":
            self.target, self.phase = W1, "fetch"

    def _approach(self, d, near=100.0):
        p = self.reader.focus(d)
        x, y, _ = pose(d)
        if p is None or math.hypot(p[0] - x, p[1] - y) <= near:
            return brake(d)
        dx, dy = p[0] - x, p[1] - y
        n = math.hypot(dx, dy)
        return goto(d, (p[0] - dx / n * near * 0.9, p[1] - dy / n * near * 0.9), speed=0.5)[0]

    def step(self, d):
        self.k += 1
        x, y, _ = pose(d)
        if self.phase == "wait":
            self.reader.observe(d, self.k)
            for t, m, _ in self.reader.messages:
                if m.kind == "BLESSE":
                    self.target, self.phase, self.t_msg = (m.x, m.y), "fetch", self.k
                    break
            c = self._approach(d, 100.0) if self.reader.attention() else brake(d)
            c["rotation"] = self.reader.aim(d) if self.reader.focus(d) else 0.0
            return c
        if self.phase == "search":
            ws = wounded_seen(d)
            if ws:
                p = min((w[0] for w in ws), key=lambda q: math.hypot(q[0] - x, q[1] - y))
                self.target, self.phase = p, "fetch"
                return brake(d)
            tgt = self.search[min(self.si, len(self.search) - 1)]
            c, dist = goto(d, tgt, speed=0.8, face=math.atan2(tgt[1] - y, tgt[0] - x))
            if dist < 25:
                self.si += 1
            return c
        if self.phase == "fetch":
            c, held = fetch_step(d, self.target, self.gs)
            if held:
                self.phase = "carry"
            return c
        if self.phase == "carry" and len(d.grasped_wounded_persons()) == 0 and self.k > 30:
            self.phase = "parked"
        if self.phase == "parked":
            return goto(d, (-420.0, 170.0), speed=0.6)[0]
        c, dist = carry_step(d, BASE)
        return c


def run(mode, seed=7, max_t=3200):
    b = Banc(size=(1300, 500), walls=WALLS, wounded=[W1, W2], drones=[((-500, 30), 0.0), (H_POST, 0.0)],
             rescue=((80, 120), BASE), seed=seed)
    E, H = b.drones
    E.script = Explorer(tell=(mode == "avec"))
    H.script = Helper(mode)
    done = {}

    def rec(bb):
        for n, w in ((1, bb.wounded[0]), (2, bb.wounded[1])):       # W1 = 1, W2 = 2 : retiré = sauvé
            if w.removed and n not in done:
                done[n] = bb.t
    while b.t < max_t and len(done) < 2:
        b.step(1, on_step=rec)
    out = dict(mode=mode, seed=seed, W1=done.get(1), W2=done.get(2), t_msg=H.script.t_msg,
               tell_pas=(None if E.script.t_tell0 is None or E.script.t_tell1 is None
                         else E.script.t_tell1 - E.script.t_tell0),
               sante=(E.drone_health, H.drone_health))
    b.close()
    return out


if __name__ == "__main__":
    print(run(sys.argv[1], int(sys.argv[2]) if len(sys.argv) > 2 else 7))
