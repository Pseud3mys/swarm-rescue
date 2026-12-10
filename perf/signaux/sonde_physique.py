"""Sondes physiques : ce que le simulateur permet entre drones.

1. saisir un drone avec la pince ;
2. deux drones qui tiennent le même blessé : liés ? l'un traîne-t-il l'autre ?
3. pousser un drone : ce que la victime mesure (odomètre), ce que coûte le contact (santé).
4. drapeau `grasped` : un porteur ouvre / ferme la pince pas à pas ; ce qu'un témoin lit au sémantique.

    python perf/signaux/sonde_physique.py
"""
from __future__ import annotations

import math

import numpy as np

from banc import Banc, IDLE, goto, pose


class Seq:
    """Script : liste de fonctions (d, k) -> (commande, fini?) jouées l'une après l'autre ; k = pas dans l'étape."""

    def __init__(self, *stages):
        self.stages, self.i, self.k = list(stages), 0, 0

    def step(self, d):
        if self.i >= len(self.stages):
            return dict(IDLE)
        cmd, done = self.stages[self.i](d, self.k)
        self.k += 1
        if done:
            self.i, self.k = self.i + 1, 0
        return cmd


def sonde_saisir_drone():
    b = Banc(drones=[((-100, 0), 0.0), ((0, 0), math.pi)])
    A, B = b.drones
    A.script = Seq(lambda d, k: (goto(d, (-5, 0), grasp=1, face=0.0)[0], k > 60),
                   lambda d, k: (goto(d, (-200, 0), grasp=1, face=0.0)[0], k > 80))
    b.step(60)
    contact_health = (A.drone_health, B.drone_health)
    b.step(85)
    out = dict(saisis_par_A=len(A.grasped_wounded_persons()), B_depart=(0, 0), B_fin=b.truth(B),
               A_fin=b.truth(A), sante=contact_health, sante_fin=(A.drone_health, B.drone_health))
    b.close()
    return out


def sonde_meme_blesse():
    """B saisit le blessé, A vient le saisir aussi, puis A recule : B suit-il ?"""
    b = Banc(wounded=[(0, 0)], drones=[((-120, 0), 0.0), ((30, 0), math.pi)])
    A, B = b.drones
    B.script = Seq(lambda d, k: (goto(d, (18, 0), grasp=1, face=math.pi)[0], k > 50),
                   lambda d, k: (dict(IDLE, grasper=1), False))
    A.script = Seq(lambda d, k: (dict(IDLE), k > 50),
                   lambda d, k: (goto(d, (-14, 0), grasp=1, face=0.0)[0], k > 60),
                   lambda d, k: (goto(d, (-250, 0), grasp=1, face=0.0, speed=0.6)[0], k > 150))
    log = []
    b.step(275, on_step=lambda bb: log.append((bb.t, bb.truth(A), bb.truth(B),
                                                len(A.grasped_wounded_persons()), len(B.grasped_wounded_persons()))))
    w = b.wounded[0]
    out = dict(A_tient=log[-1][3], B_tient=log[-1][4], A_fin=log[-1][1], B_fin=log[-1][2],
               blesse_fin=tuple(np.round(w.true_position(), 1)), sante=(A.drone_health, B.drone_health),
               t_double=next((t for t, _, _, a, bb in log if a and bb), None))
    b.close()
    return out


def sonde_pousser():
    """A fonce sur B immobile : B mesure-t-il le choc à l'odomètre ? coût en santé."""
    b = Banc(drones=[((-150, 0), 0.0), ((0, 0), 0.0)])
    A, B = b.drones
    A.script = Seq(lambda d, k: (goto(d, (60, 0), face=0.0, speed=0.5)[0], k > 120))
    odo = []

    def rec(bb):
        o = B.odometer_values()
        odo.append((bb.t, float(o[0]), bb.truth(B)))
    b.step(120, on_step=rec)
    moved = [(t, round(dd, 2)) for t, dd, _ in odo if dd > 0.8]
    out = dict(B_fin=odo[-1][2], pas_ou_B_bouge=moved[:6], n_pas_bouge=len(moved),
               sante=(A.drone_health, B.drone_health))
    b.close()
    return out


def sonde_drapeau():
    """A tient un blessé et joue un motif de bits (pince 1/0), C à 100 px lit le drapeau grasped au sémantique."""
    bits = [1, 0, 1, 1, 0, 0, 1, 0, 1, 1, 1, 0, 0, 0, 1, 0] * 3
    b = Banc(wounded=[(0, 0)], drones=[((30, 0), math.pi), ((0, 110), -math.pi / 2)])
    A, C = b.drones
    state = {"k": 0}

    class Play:
        def step(self, d):
            k = state["k"]
            state["k"] += 1
            if k < 60:
                return goto(d, (18, 0), grasp=1, face=math.pi)[0]
            j = k - 60
            if j < len(bits):
                return dict(IDLE, grasper=bits[j])
            return dict(IDLE, grasper=1)
    A.script = Play()
    rd = []

    def rec(bb):
        sem = C.semantic_values() or []
        wf = [s.grasped for s in sem if s.entity_type == s.entity_type.__class__.WOUNDED_PERSON]
        rd.append((bb.t, int(any(wf)) if wf else None, len(A.grasped_wounded_persons()),
                   tuple(np.round(bb.wounded[0].true_position(), 1))))
    b.step(60 + len(bits) + 20, on_step=rec)
    # le drapeau lu au pas t reflète la commande du pas t-1 (ou t-2) : on cherche le décalage
    best = None
    seen = [r[1] for r in rd]
    held = [r[2] for r in rd]
    for lag in range(0, 4):
        got = [seen[60 + j + lag] if 60 + j + lag < len(seen) else None for j in range(len(bits))]
        err = sum(1 for g, x in zip(got, bits) if g != x)
        if best is None or err < best[1]:
            best = (lag, err, got)
    hgot = None
    for lag in range(0, 4):
        g = [held[60 + j + lag] for j in range(len(bits))]
        e = sum(1 for a, x in zip(g, bits) if a != x)
        if hgot is None or e < hgot[1]:
            hgot = (lag, e)
    out = dict(bits=len(bits), decalage=best[0], erreurs_lues=best[1], tenu_vrai_err=hgot,
               blesse_debut=rd[60][3], blesse_fin=rd[-1][3], none=sum(1 for g in best[2] if g is None))
    b.close()
    return out


if __name__ == "__main__":
    for f in (sonde_saisir_drone, sonde_meme_blesse, sonde_pousser, sonde_drapeau):
        print(f.__name__, f())
