"""Blessé collé lu dans NOTRE CARTE (pas dans un scan brut) : mêmes règles que wallmsg.py, mais
  - scan virtuel tiré dans la carte rendue : pas de bruit, ni drones ni blessés qui masquent, coins connus au-delà
    de ce que le lidar voit à cet instant ;
  - lu depuis un point de vue FIXE devant le blessé (normale de la face, VIEW px) : le nom ne dépend plus de
    l'endroit d'où passe le lecteur, ni de celui d'où le donneur a choisi ;
  - le donneur ne garde qu'un poste qui se relit à l'identique depuis ce point de vue.
Case jamais vue (L = 0) : prise pour un mur (pas de faux « sortant » au bord du connu).

    scan_carte(G, lo_occ, o) -> (portées, angles monde)
    lire_carte(G, lo_occ, w, frm) -> (nom, distance) | None
    postes_carte(G, lo_occ, pos) -> [dict(nom, p, n)]        (monde)
"""
from __future__ import annotations

import math

import numpy as np

from .wallmsg import _face, candidats, lire_scan, points_murs

N_RAYS = 181
ANGLES = np.linspace(-np.pi, np.pi, N_RAYS)
RMAX = 300.0
VIEW = (80.0, 60.0, 45.0)       # px : point de vue devant le blessé (le premier qui est libre)
_STEPS = np.arange(1.5, RMAX, 1.5)
_DIRS = np.stack((np.cos(ANGLES), np.sin(ANGLES)), 1)


def scan_carte(G, lo_occ, o, rmax=RMAX):
    """Portées d'un lidar virtuel en `o` (monde) dans la grille G : premier mur ou case jamais vue (inf au-delà
    de rmax)."""
    steps = _STEPS[_STEPS < rmax]
    P = np.asarray(o, float) + steps[None, :, None] * _DIRS[:, None, :]           # rayons x pas x 2
    c = np.floor((P - G.origin) / G.res).astype(np.int32)
    W, H = G.L.shape
    inside = (c[..., 0] >= 0) & (c[..., 0] < W) & (c[..., 1] >= 0) & (c[..., 1] < H)
    L = np.zeros(inside.shape, np.float32)
    L[inside] = G.L[c[..., 0][inside], c[..., 1][inside]]
    stop = (L > lo_occ) | (L == 0.0)
    first = np.where(stop.any(1), stop.argmax(1), -1)
    r = np.where(first >= 0, steps[np.maximum(first, 0)], np.inf)
    return r, ANGLES


def _free_at(G, lo_occ, q, clear=14.0) -> bool:
    """Aucune case mur ou inconnue à moins de `clear` px de q."""
    k = int(math.ceil(clear / G.res))
    cx, cy = np.floor((np.asarray(q, float) - G.origin) / G.res).astype(int)
    W, H = G.L.shape
    if cx - k < 0 or cy - k < 0 or cx + k >= W or cy + k >= H:
        return False
    sub = G.L[cx - k:cx + k + 1, cy - k:cy + k + 1]
    ii, jj = np.mgrid[-k:k + 1, -k:k + 1]
    disk = (ii * ii + jj * jj) * G.res * G.res <= clear * clear
    return not bool(((sub > lo_occ) | (sub == 0.0))[disk].any())


def _view(G, lo_occ, w, n):
    for d in VIEW:
        v = w + n * d
        if _free_at(G, lo_occ, v):
            return v
    return None


def normale(G, lo_occ, w, frm):
    """Normale (monde, vers l'ouvert) de la face que touche le blessé en w : vue depuis frm, sinon depuis un
    anneau de points libres autour de lui (le nom ne doit pas dépendre d'où passe le lecteur)."""
    w = np.asarray(w, float)
    pts = [] if frm is None or np.linalg.norm(np.asarray(frm, float) - w) > 150.0 else [np.asarray(frm, float)]
    pts += [o for o in (w + 50.0 * np.array((np.cos(a), np.sin(a))) for a in np.arange(8) * np.pi / 4)
            if _free_at(G, lo_occ, o, 10.0)]
    ns = []
    for o in pts:
        r, A = scan_carte(G, lo_occ, o, rmax=110.0)
        P = points_murs(r, A, w - o)
        f = _face(P, w - o)
        if f is not None:
            ns.append(f[2])
    if not ns:
        return None
    votes = [sum(float(m @ n) > 0.9 for m in ns) for n in ns]          # la face vue du plus de côtés
    best = int(np.argmax(votes))
    grp = np.array([m for m in ns if float(m @ ns[best]) > 0.9])
    n = grp.mean(0)
    return n / max(float(np.linalg.norm(n)), 1e-6)


def lire_carte(G, lo_occ, w, frm, n=None):
    """Nom du blessé en w lu dans la carte, depuis le point de vue fixe devant lui. frm : d'où on le voit ;
    n : normale de la face si on la connaît déjà."""
    w = np.asarray(w, float)
    if n is None:
        n = normale(G, lo_occ, w, np.asarray(frm, float))
    if n is None:
        return None
    v = _view(G, lo_occ, w, n)
    if v is None:
        return None
    r, A = scan_carte(G, lo_occ, v)
    return lire_scan(r, A, w - v)


class LecteurCarte:
    """Nom des blessés immobiles vus près de soi, lu dans la carte ; retenu à VOTES lectures concordantes
    (`track.msg`, votes dans `track.votes`). Une lecture par piste tous les EVERY pas."""

    VOTES = 3
    EVERY = 6
    FRESH = 3           # pas : piste mesurée il y a au plus ça (vue au sémantique : à moins de 200 px)
    FAILS = 4           # lectures vides de suite à la même place : on arrête de lire ce blessé

    def step(self, tracks, t, G, lo_occ, pos) -> None:
        for q in tracks:
            if q.kind != 1 or q.lost or getattr(q, "held", False) or getattr(q, "saved", False):
                continue
            if t - getattr(q, "read_t", -self.EVERY) < self.EVERY or q.cat == "mobile":
                continue
            if t - q.t > self.FRESH:
                continue
            votes = q.__dict__.setdefault("votes", {})
            if votes and max(votes.values()) >= self.VOTES + 3:
                continue                               # nom acquis
            w = q.at(t)
            fails = q.__dict__.get("read_fail", (0, w))
            if fails[0] >= self.FAILS and np.linalg.norm(w - fails[1]) < 15.0:
                continue                               # pas contre un mur (ou illisible) et n'a pas bougé
            q.read_t = t
            r = lire_carte(G, lo_occ, w, pos)
            if r is None:
                q.read_fail = (fails[0] + 1, w.copy())
                continue
            q.read_fail = (0, w.copy())
            votes[r[0]] = votes.get(r[0], 0) + 1
            nom, k = max(votes.items(), key=lambda e: e[1])
            if k >= self.VOTES:
                q.msg = nom


def postes_carte(G, lo_occ, pos, avoid=()):
    """Postes vus de `pos` dans la carte, gardés seulement s'ils se relisent pareil du point de vue fixe.
    avoid : points à fuir (surface du centre de secours : pas un mur, case inconnue dans la carte)."""
    pos = np.asarray(pos, float)
    av = np.array(list(avoid), float).reshape(-1, 2)
    r, A = scan_carte(G, lo_occ, pos)
    out = []
    for cd in candidats(r, A):
        if cd["nom"][0] == "bout":                     # chant : deux faces à moins de 45 px, normale incertaine
            continue
        p = pos + cd["p"]
        if len(av) and float(np.min(np.linalg.norm(av - p, axis=1))) < 60.0:
            continue
        n = cd["n"] / max(float(np.hypot(*cd["n"])), 1e-6)
        got = lire_carte(G, lo_occ, p, p + n * VIEW[0])                # comme le lecteur : normale recalculée
        if got is not None and got[0] == cd["nom"]:
            out.append(dict(nom=cd["nom"], p=p, n=n))
    return out
