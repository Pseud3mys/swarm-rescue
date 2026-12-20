"""Recalage d'un scan sur une sous-carte : mesure (x, y, cap) pour le filtre de prévision (README § 5.2).

Champ de vraisemblance : occupation (log-odds positifs, saturés) lissée par une gaussienne, à deux échelles (grossière
pour converger de plus loin, fine pour la précision). Un impact lidar au centre d'un mur connu vaut ~1.

- `match` : Gauss-Newton amorti depuis la pose prévue, avec un terme qui retient vers elle (pondéré par son
  incertitude) ; covariance = variance des résidus x H^-1, gonflée (impacts voisins corrélés), avec planchers. Une
  direction mal fixée (couloir droit, arc de cercle) garde une grande variance : le filtre n'y corrige presque rien.
- `search` : recherche par grille (positions au pas d'une case, angles au pas de `csm_dth`) sur le champ grossier,
  puis Gauss-Newton depuis la meilleure. Ne se fait pas piéger par un mauvais minimum : sert après un choc.
"""
from __future__ import annotations

import math
from typing import Optional

import cv2
import numpy as np

from .config import Params
from .gridmap import Grid


_PEAK = {}


def _single_peak(s: float, k: int) -> float:
    """Valeur du lissage au centre d'une case seule valant 1."""
    if (s, k) not in _PEAK:
        img = np.zeros((41, 41), np.float32)
        img[20, 20] = 1.0
        _PEAK[(s, k)] = float(cv2.GaussianBlur(img, (k, k), s, borderType=cv2.BORDER_CONSTANT)[20, 20])
    return _PEAK[(s, k)]


class Field:
    """Champs lissés d'une grille, recalculés quand la grille a changé (au plus tous les `period` insertions), chaque
    niveau seulement quand on le demande (le grossier ne sert qu'aux cas incertains et à la recherche)."""

    def __init__(self, params: Params, period: int = 3):
        self.p = params
        self.period = period
        self.version = -10 ** 9
        self.levels = None
        self.origin = None
        self.res = None

    def get(self, g: Grid):
        if self.levels is None or g.version - self.version >= self.period:
            self.version = g.version
            self.origin, self.res = g.origin.copy(), g.res
            self.levels = _Levels(g.hits, self.p)
        return self.levels

    def clear(self) -> None:
        self.levels = None
        self.origin = None
        self.res = None
        self.version = -10 ** 9


class _Levels:
    """levels[0] : grossier (lissage 2 x sm_blur_cells), levels[1] : fin ; tableaux (W, H, 3) = (M, gx, gy)."""

    def __init__(self, hits, p: Params):
        self.hits, self.p = hits, p
        self._c = [None, None]

    def __getitem__(self, lvl):
        if self._c[lvl] is None:
            self._c[lvl] = _build(self.hits, (2.0 if lvl == 0 else 1.0) * self.p.sm_blur_cells, self.p)
            if self._c[0] is not None and self._c[1] is not None:
                self.hits = None
        return self._c[lvl]


def _build(hits, s, p: Params):
    k = int(2 * math.ceil(3 * s) + 1)
    B = cv2.GaussianBlur(hits, (k, k), s, borderType=cv2.BORDER_CONSTANT)
    # nombre d'impacts lissé, rapporté au maximum local (fenêtre ~ 4 sigma) : chaque mur culmine à 1 en son centre, quel
    # que soit le nombre de passages ; un impact isolé reste faible (plancher h0 impacts). Les log-odds saturent sur
    # ~3 cases (bruit lidar 2,5 px) : un champ tiré d'eux est plat (mesuré).
    w = int(2 * math.ceil(2 * s) + 1)
    Mx = cv2.dilate(B, np.ones((w, w), np.uint8))
    F = np.zeros(hits.shape + (3,), np.float32)
    M = F[..., 0]
    np.divide(B, np.maximum(Mx, p.sm_h0 * _single_peak(s, k)), out=M)
    F[1:-1, :, 1] = 0.5 * (M[2:] - M[:-2])                  # gradients par case (différences centrées)
    F[:, 1:-1, 2] = 0.5 * (M[:, 2:] - M[:, :-2])
    return F


def _sample(F, origin, res, q):
    """Interpolation bilinéaire du champ F (W, H, 3) = (M, gx, gy) aux points monde q (n, 2). Gradients par px."""
    inv_r = 1.0 / res
    u = (q[:, 0] - float(origin[0])) * inv_r - 0.5
    v = (q[:, 1] - float(origin[1])) * inv_r - 0.5
    W, H = F.shape[0], F.shape[1]
    i0 = np.minimum(np.maximum(u.astype(np.intp), 0), W - 2)
    j0 = np.minimum(np.maximum(v.astype(np.intp), 0), H - 2)
    a = np.minimum(np.maximum(u - i0, 0.0), 1.0).astype(np.float32)[:, None]
    b = np.minimum(np.maximum(v - j0, 0.0), 1.0).astype(np.float32)[:, None]
    Ff = F.reshape(-1, 3)
    k = i0 * H + j0
    a1 = np.float32(1.0) - a
    b1 = np.float32(1.0) - b
    out = a1 * (b1 * Ff[k] + b * Ff[k + 1]) + a * (b1 * Ff[k + H] + b * Ff[k + H + 1])
    return out[:, 0], out[:, 1] * inv_r, out[:, 2] * inv_r


def scan_points(ranges, angles, mask, p: Params) -> Optional[np.ndarray]:
    """Impacts utilisables, repère du drone (n, 2)."""
    r = np.asarray(ranges, float)[:-1]                     # le dernier rayon (+pi) double le premier
    a = np.asarray(angles, float)[:-1]
    ok = np.isfinite(r) & (r > 20.0) & (r < p.hit_max)
    if mask is not None:
        ok &= ~np.asarray(mask, bool)[:-1]
    if ok.sum() < p.sm_min_points:
        return None
    idx = np.nonzero(ok)[0]
    if len(idx) > p.sm_max_points:                         # sous-échantillonnage régulier (impacts voisins corrélés)
        idx = idx[np.linspace(0, len(idx) - 1, p.sm_max_points).astype(int)]
    return np.stack((r[idx] * np.cos(a[idx]), r[idx] * np.sin(a[idx])), 1)


def _project(xi, pts):
    c, s = math.cos(xi[2]), math.sin(xi[2])
    q = np.empty_like(pts)
    q[:, 0] = xi[0] + c * pts[:, 0] - s * pts[:, 1]
    q[:, 1] = xi[1] + s * pts[:, 0] + c * pts[:, 1]
    return q, c, s


def match(levels, origin, res, pts, prior, p: Params, prior_sig=None, coarse_first: bool = True):
    """Gauss-Newton. `prior` = (x, y, th) ; renvoie (z, R, score) ou None."""
    x0 = np.asarray(prior, float)
    xi = x0.copy()
    sxy, sth = prior_sig if prior_sig is not None else (p.sm_prior_xy, p.sm_prior_th)
    W = np.diag((1 / sxy ** 2, 1 / sxy ** 2, 1 / sth ** 2))
    n = len(pts)
    wscale = 1.0 / p.sm_n_eff * 1.0                         # poids du terme de prior relativement aux impacts
    H = None
    for lvl in ((0, 1) if coarse_first else (1,)):
        for _ in range(p.sm_iters_coarse if lvl == 0 else p.sm_iters):
            q, c, s = _project(xi, pts)
            M, gx, gy = _sample(levels[lvl], origin, res, q)
            res_ = 1.0 - M
            dqx = -s * pts[:, 0] - c * pts[:, 1]
            dqy = c * pts[:, 0] - s * pts[:, 1]
            J = -np.stack((gx, gy, gx * dqx + gy * dqy), 1)
            H = J.T @ J
            g = J.T @ res_
            # prior : écart à la pose prévue, en unités de résidu² (sig2 typique ~0,05 par impact)
            dx = xi - x0
            dx[2] = (dx[2] + math.pi) % (2 * math.pi) - math.pi
            Hp = H + W * 0.05 * n * wscale
            gp = g + W @ dx * 0.05 * n * wscale
            Hd = Hp + 1e-3 * np.diag(np.maximum(np.diag(Hp), 1e-9))
            try:
                step = -np.linalg.solve(Hd, gp)
            except np.linalg.LinAlgError:
                return None
            step[0] = min(max(step[0], -res), res)
            step[1] = min(max(step[1], -res), res)
            step[2] = min(max(step[2], -0.02), 0.02)
            xi = xi + step
            if abs(step[2]) < 2e-5 and abs(step[0]) + abs(step[1]) < 0.02:
                break
    q, _, _ = _project(xi, pts)
    M = _sample(levels[1], origin, res, q)[0]
    score = float(np.mean(M))
    if score < p.sm_min_score:
        return None
    rf = 1.0 - M
    sig2 = max(float(np.mean(rf ** 2)), 0.01) * max(n / p.sm_n_eff, 1.0)
    try:
        R = sig2 * np.linalg.inv(H + np.diag((1e-6, 1e-6, 1e-4)))
    except np.linalg.LinAlgError:
        return None
    R = 0.5 * (R + R.T) + np.diag((p.sm_floor_xy ** 2, p.sm_floor_xy ** 2, p.sm_floor_th ** 2))
    xi[2] = (xi[2] + math.pi) % (2 * math.pi) - math.pi
    return xi, R, score


def search(levels, origin, res, pts, prior, p: Params, win_xy=None, win_th=None):
    """Recherche par grille sur le champ grossier (au plus proche, entier), puis Gauss-Newton. (z, R, score) ou None."""
    win_xy = p.csm_xy if win_xy is None else win_xy
    win_th = p.csm_th if win_th is None else win_th
    M = levels[0][..., 0]
    ths = prior[2] + np.arange(-win_th, win_th + 1e-9, p.csm_dth)
    k = int(round(win_xy / res))
    offs = np.arange(-k, k + 1)
    # léger rappel vers le prior : dans un couloir droit (plateau de score), argmax ne saute pas à offs[0] (-18 px)
    pen_xy = 2e-3 * ((offs[:, None] / max(k, 1)) ** 2 + (offs[None, :] / max(k, 1)) ** 2)
    best = (-1.0, None)
    sub = pts[:: max(1, len(pts) // 90)]                   # ~90 points suffisent pour classer
    for th in ths:
        c, s = math.cos(th), math.sin(th)
        qx = prior[0] + c * sub[:, 0] - s * sub[:, 1]
        qy = prior[1] + s * sub[:, 0] + c * sub[:, 1]
        u = np.floor((qx - origin[0]) / res).astype(int)
        v = np.floor((qy - origin[1]) / res).astype(int)
        U = u[None, None, :] + offs[:, None, None]
        V = v[None, None, :] + offs[None, :, None]
        U = np.clip(U, 0, M.shape[0] - 1)
        V = np.clip(V, 0, M.shape[1] - 1)
        pen_th = 2e-3 * ((th - prior[2]) / max(win_th, 1e-3)) ** 2
        S = M[U, V].mean(-1) - pen_xy - pen_th             # (dx, dy)
        i, j = np.unravel_index(int(np.argmax(S)), S.shape)
        if S[i, j] > best[0]:
            best = (float(S[i, j]), (prior[0] + offs[i] * res, prior[1] + offs[j] * res, th))
    if best[1] is None:
        return None
    return match(levels, origin, res, pts, best[1], p, prior_sig=(3 * res, 2 * p.csm_dth))
