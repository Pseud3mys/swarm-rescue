"""Suivi de la route et filtre de sécurité. Version grossière (README § 7 à 9 : la cible).

- follow : vitesse voulue le long de la route (freine avant les virages et l'arrivée).
- safety : commande modifiée le moins possible pour pouvoir s'arrêter avant chaque impact lidar.
"""
from __future__ import annotations

import math

import numpy as np

BODY = 14.0           # px : corps du drone
V_MAX, V_MAX_CARRY = 11.0, 3.6
ACC, ACC_CARRY = 0.55, 0.18
DRAG = 0.95


def follow(path, pos, carrying: bool, v_cap: float = None, seen: float = None) -> np.ndarray:
    """Vitesse voulue (monde, px/pas).

    v_cap : plafond du mode ; seen : px de route déjà vus devant (pouvoir s'arrêter avant l'inconnu)."""
    vmax = V_MAX_CARRY if carrying else V_MAX
    if v_cap is not None:
        vmax = min(vmax, v_cap)
    if seen is not None:
        vmax = min(vmax, max(math.sqrt(2.0 * (0.10 if carrying else 0.30) * max(seen - 20.0, 0.0)), 2.0))
    brake = 0.10 if carrying else 0.30
    if len(path) < 2:
        d = path[-1] - pos
        n = float(np.linalg.norm(d))
        return d / max(n, 1e-6) * min(vmax, 0.12 * n)
    # point visé : premier sommet pas encore atteint
    k = 1
    while k < len(path) - 1 and np.linalg.norm(path[k] - pos) < 12.0:
        k += 1
    d = path[k] - pos
    n = float(np.linalg.norm(d))
    u = d / max(n, 1e-6)
    # plafond : ralentir avant chaque virage à venir et à l'arrivée
    v, s, prev = vmax, n, u
    for i in range(k, len(path)):
        if i + 1 < len(path):
            seg = path[i + 1] - path[i]
            m = float(np.linalg.norm(seg))
            nxt = seg / max(m, 1e-6)
            vi = 1.5 + (vmax - 1.5) * max(0.0, float(prev @ nxt)) ** 3
        else:
            m, nxt, vi = 0.0, prev, 1.0
        v = min(v, math.sqrt(vi * vi + 2.0 * brake * s))
        s, prev = s + m, nxt
        if s > 250.0:
            break
    return u * v


SWEEP = 16.0          # px : demi-largeur balayée ; au-delà, un mur longé ne limite que la vitesse de côté
SLIDE = 0.3           # le freinage enlève plus de 70 % de la vitesse voulue : glisser le long de l'obstacle


def _along_walls(P, guard):
    """P : impacts (le long de la marche, de côté). Pour chaque côté où ils forment une droite parallèle ou rasante
    (non frontale) à la marche : (normale dans (u, side), distance au mur, indices des rayons de ce mur).
    Isole la bande latérale la plus proche en cas de coin en L (entrée de couloir fin) tout en gardant les rayons du
    mur perpendiculaire comme contraintes brutes."""
    out = []
    r = np.linalg.norm(P, axis=1)
    for k in (1.0, -1.0):
        idx = np.flatnonzero((P[:, 1] * k >= BODY - 2.0) & (P[:, 0] > -35.0) & (r < 95.0))
        if len(idx) < 5 or np.ptp(P[idx, 0]) < 16.0:
            continue
        fit = idx
        slope, off = np.polyfit(P[fit, 0], P[fit, 1], 1)
        err = np.abs(P[fit, 1] - slope * P[fit, 0] - off)
        if float(np.sqrt(np.mean(err ** 2))) >= 2.5:     # coin en L (entrée de couloir) : isoler le mur latéral proche
            ys = P[idx, 1] * k
            band = ys <= float(np.percentile(ys, 15)) + 12.0
            fit = idx[band]
            if len(fit) < 5 or np.ptp(P[fit, 0]) < 16.0:
                continue
            slope, off = np.polyfit(P[fit, 0], P[fit, 1], 1)
        if abs(slope) >= 0.35 or slope * k < -0.28:      # mur frontal (> ~19°) : garder les rayons bruts
            continue
        inv = 1.0 / math.sqrt(1.0 + slope * slope)
        dist = float(abs(off) * inv)                     # distance à la droite ajustée (lisse le bruit lidar 2,5 px)
        if dist < BODY + 1.5:                            # mur trop près du corps : garder les rayons bruts
            continue
        err_all = np.abs(P[idx, 1] - slope * P[idx, 0] - off)
        inliers = idx[err_all < 4.5]
        if len(inliers) < 5 or np.ptp(P[inliers, 0]) < 16.0:
            continue
        if float(np.sqrt(np.mean(err_all[err_all < 4.5] ** 2))) < 3.0:
            nu, ns = -slope * k * inv, k * inv           # vraie normale au mur, vers le mur
            x0, x1 = float(P[inliers, 0].min()) - 3.0, float(P[inliers, 0].max()) + 3.0
            wall_rays = idx[(err_all < 6.2) & (P[idx, 0] >= x0) & (P[idx, 0] <= x1)]   # couvre ~2,5 sigma du bruit lidar (2,5 px)
            out.append((nu, ns, dist, wall_rays))
    return out


def safety(cmd_body: np.ndarray, vel_body: np.ndarray, lidar, angles, ignore, carrying: bool, soft=None) -> np.ndarray:
    """cmd, vitesse : repère du drone. Chaque rayon limite la vitesse vers lui à ce qu'on peut encore freiner.

    Deux exceptions (reprises de swarm/controller.py) : un mur qu'on longe ne limite que la vitesse vers lui, pas la
    marche ; si le freinage ôte presque toute la vitesse voulue, elle est réorientée le long de l'obstacle.
    soft : rayons sur un blessé, approchés de plus près (le toucher ne coûte rien)."""
    acc = ACC_CARRY if carrying else ACC
    brake = 0.6 * acc
    guard = BODY + 4.0
    r = np.asarray(lidar, float)
    use = np.isfinite(r) & (r < 150.0)
    if ignore is not None:
        use &= ~ignore
    if not use.any():
        return cmd_body.copy()
    N = np.stack((np.cos(angles[use]), np.sin(angles[use])), 1)
    d = r[use]
    room = d - guard
    if soft is not None:
        room = room + 4.0 * soft[use]
    N_all, room_all = N, room                     # pour la normale moyenne du glissement
    want = DRAG * vel_body + acc * cmd_body       # vitesse voulue après la commande
    speed = float(np.linalg.norm(want))
    if speed > 0.3:
        u = want / speed
        side = np.array((-u[1], u[0]))
        keep = np.ones(len(d), bool)
        extra_n, extra_room = [], []
        for nu, ns, dist, idx in _along_walls(np.stack((d * (N @ u), d * (N @ side)), 1), guard):
            keep[idx] = False
            extra_n.append(nu * u + ns * side)
            extra_room.append(dist - guard)
        if extra_n:
            N = np.vstack((N[keep], extra_n))
            room = np.concatenate((room[keep], extra_room))
    vlim = np.where(room > 0, np.sqrt(2.0 * brake * np.maximum(room, 0.0)), np.maximum(0.2 * room, -1.0))
    b = (vlim - DRAG * (N @ vel_body)) / acc      # contrainte : N u <= b

    def solve(c):
        c = c.copy()
        for _ in range(20):
            viol = N @ c - b
            i = int(np.argmax(viol))
            if viol[i] <= 1e-3:
                break
            c = c - viol[i] * N[i]
            m = float(np.linalg.norm(c))
            if m > 1.0:
                c = c / m
        return c

    out = solve(cmd_body)
    if speed > 0.5 and float((DRAG * vel_body + acc * out) @ want) / speed < SLIDE * speed:
        w = np.maximum(60.0 - (room_all + guard), 0.0)
        nm = (w[:, None] * N_all).sum(0)
        nn = float(np.linalg.norm(nm))
        if nn > 1e-6:
            tg = np.array((-nm[1], nm[0])) / nn
            if abs(float(tg @ want)) < 0.3 * speed:       # de face (autre drone) : chacun glisse à SA droite
                if float(tg @ np.array((want[1], -want[0]))) < 0.0:
                    tg = -tg
            elif float(tg @ want) < 0.0:
                tg = -tg
            slid = (tg * speed - DRAG * vel_body) / acc
            m = float(np.linalg.norm(slid))
            slid = solve(slid / m if m > 1.0 else slid)
            if float((DRAG * vel_body + acc * slid) @ tg) > float((DRAG * vel_body + acc * out) @ tg):
                out = slid
    return out
