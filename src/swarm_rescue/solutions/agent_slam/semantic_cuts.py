"""Carte sémantique : points critiques (portes, entrées de couloir), bouts de mur, outils de coupe (mixin de
SemanticMap, semantic.py)."""
from __future__ import annotations

import math

import cv2
import numpy as np
from skimage.morphology import skeletonize


class Cuts:
    # ------------------------------------------------------------------ points critiques
    def _critical(self, sk, D, occ3, f):
        p, r = self.p, self.p.res * f
        W, H = sk.shape
        nb = cv2.filter2D(sk.astype(np.uint8), -1, np.ones((3, 3), np.float32), borderType=cv2.BORDER_CONSTANT)
        nb = nb.astype(np.int32) - 1
        Dsk = np.where(sk, D, 1e9).astype(np.float32)
        k = 3
        mn = cv2.erode(Dsk, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * k + 1, 2 * k + 1)))
        cand = sk & (nb == 2) & (D <= p.sem_door_max) & (D <= mn + 1e-3)
        # pas de remontée nette à moins de sem_side_px (milieu de couloir, grande pièce) : écarté d'un coup
        R = int(p.sem_side_px / r)
        Dz = np.where(sk, D, 0.0).astype(np.float32)
        mx = cv2.dilate(Dz, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * R + 1, 2 * R + 1)))
        rise_map = np.maximum(p.sem_rise, p.sem_rise_frac * D)
        cand &= mx >= D + rise_map
        # un candidat par tronçon (plateau d'un couloir) : le plus étroit, puis le plus près d'une remontée
        nc, cl = cv2.connectedComponents(cand.astype(np.uint8), connectivity=8)
        cx, cy = np.nonzero(cand)
        if len(cx):
            c = cl[cx, cy]
            o = np.lexsort((-mx[cx, cy], D[cx, cy], c))
            first = np.ones(len(o), bool)
            first[1:] = c[o][1:] != c[o][:-1]
            cx, cy = cx[o][first], cy[o][first]
        found = []
        for ix, iy in zip(cx.tolist(), cy.tolist()):
            d0 = float(D[ix, iy])
            level = d0 + max(p.sem_rise, p.sem_rise_frac * d0)
            x0, x1, y0, y1 = max(ix - R, 0), min(ix + R + 1, W), max(iy - R, 0), min(iy + R + 1, H)
            w = sk[x0:x1, y0:y1]
            if not w.any():
                continue
            qx, qy = np.nonzero(w)
            vx, vy = qx + x0 - ix, qy + y0 - iy
            near = (np.abs(vx) <= 1) & (np.abs(vy) <= 1) & ((vx != 0) | (vy != 0))
            if near.sum() != 2:
                continue
            tx, ty = vx[near][0] - vx[near][1], vy[near][0] - vy[near][1]     # sens local du squelette
            n = math.hypot(tx, ty)
            proj = (vx * tx + vy * ty) / n
            dist = np.hypot(vx, vy)
            inr = dist <= R
            dq = D[qx + x0, qy + y0]
            up, narrow, dup = [], [], []
            for sgn in (1, -1):
                side = inr & (sgn * proj > 0.5)
                hi = side & (dq >= level)
                up.append(bool(hi.any()))
                dup.append(float(dist[hi].min()) if hi.any() else 1e9)
                narrow.append(float((sgn * proj[side & (dq < level)]).max()) if (side & (dq < level)).any() else 0.0)
            if up[0] and up[1]:
                kind, key = "porte", (round(d0 / r), 0)
            elif up[0] != up[1]:
                if (narrow[1] if up[0] else narrow[0]) * r < p.sem_corr_len:
                    continue
                kind, key = "couloir", (round(d0 / r), min(dup))
            else:
                continue
            o = _contacts(occ3, (ix + 0.5) * f - 0.5, (iy + 0.5) * f - 0.5, d0 / self.p.res + f)
            if o is None:
                continue
            w3 = (math.hypot(o[0][0] - o[1][0], o[0][1] - o[1][1]) - 1) * self.p.res
            if w3 < 2 * p.sem_pass_min:                   # mesuré en 3 px : on n'y passe pas (tache de bruit)
                continue
            found.append((key, ix, iy, d0, kind, o[0], o[1]))
        found.sort(key=lambda f: (f[4] != "porte", f[0]))
        kept = []
        for key, ix, iy, d0, kind, o1, o2 in found:
            ok = True
            for (jx, jy, d1, *_rest) in kept:
                if math.hypot(ix - jx, iy - jy) * r < max(2 * max(d0, d1), 30.0):
                    ok = False
                    break
            if ok:
                kept.append((ix, iy, d0, kind, o1, o2))
        return kept

    # ------------------------------------------------------------------ bouts de mur
    def _wall_tips(self, occ3, unk3, crit, full=None):
        """Fin de pièce : un mur droit s'arrête et, dans son prolongement, un mur perpendiculaire le ferme (quelle que
        soit la distance, jusqu'à sem_tip_max). La coupe prolonge le mur jusqu'à l'autre. Renvoie [(o1, o2)] en cases
        3 px. Ignoré si le prolongement traverse surtout de l'inconnu (mur d'en face pas encore vu) ou si un point
        critique coupe déjà au même endroit."""
        p, r = self.p, self.p.res
        if full is not None:
            Lf, off = full
            lo = p.lo_occ
            occ_at = lambda a, b: Lf[a, b] > lo
            unk_at = lambda a, b: np.abs(Lf[a, b]) < 0.05
            W, H = Lf.shape
        else:
            off = np.zeros(2, int)
            occ_at = lambda a, b: occ3[a, b] > 0
            unk_at = lambda a, b: unk3[a, b]
            W, H = occ3.shape
        Ww, Hw = occ3.shape
        ws = skeletonize(occ3 > 0)
        nb = cv2.filter2D(ws.astype(np.uint8), -1, np.ones((3, 3), np.float32), borderType=cv2.BORDER_CONSTANT)
        tx, ty = np.nonzero(ws & (nb == 2))                   # extrémités du squelette des murs
        Rw = int(p.sem_tip_wall / r)
        maxc = p.sem_tip_max / r
        crit_mid = [((np.asarray(c[4], float) + np.asarray(c[5], float)) / 2) + off for c in crit]
        ks = np.arange(3.0, maxc, 0.7)
        out = []
        for x, y in zip(tx.tolist(), ty.tolist()):
            x0, x1, y0, y1 = max(x - Rw, 0), min(x + Rw + 1, Ww), max(y - Rw, 0), min(y + Rw + 1, Hw)
            qx, qy = np.nonzero(ws[x0:x1, y0:y1])
            vx, vy = qx + x0 - x, qy + y0 - y
            if len(vx) < 0.6 * Rw:
                continue
            m = np.array((vx.mean(), vy.mean()))
            if np.hypot(*m) < 0.3 * Rw:                       # pas un bout : du mur des deux côtés
                continue
            C = np.cov(np.stack((vx, vy)))
            ev, evec = np.linalg.eigh(C)
            if ev[0] > 0.08 * ev[1]:                          # mur pas droit
                continue
            d = evec[:, 1] * (-1 if np.dot(evec[:, 1], m) > 0 else 1)   # vers l'extérieur du mur
            x, y = int(x + off[0]), int(y + off[1])                         # coordonnées de la carte entière
            best, straight = None, None
            for da in np.radians((-8, -4, 0, 4, 8)):
                c, s_ = math.cos(da), math.sin(da)
                u = np.array((c * d[0] - s_ * d[1], s_ * d[0] + c * d[1]))
                qx_ = np.round(x + ks * u[0]).astype(int)
                qy_ = np.round(y + ks * u[1]).astype(int)
                inside = (qx_ >= 0) & (qx_ < W) & (qy_ >= 0) & (qy_ < H)
                if not inside.all():
                    stop = int(np.argmin(inside))
                    qx_, qy_ = qx_[:stop], qy_[:stop]
                if len(qx_) == 0:
                    continue
                o = occ_at(qx_, qy_)
                if not o.any():
                    continue
                j = int(np.argmax(o))
                if j == 0 or unk_at(qx_[:j], qy_[:j]).sum() > 0.2 * j:
                    continue
                if da == 0:
                    straight = np.array((qx_[j], qy_[j]), float)       # prolongement exact du mur
                if best is None or ks[j] < best[0]:
                    best = (float(ks[j]), (int(qx_[j]), int(qy_[j])), u)
            if best is None:
                continue
            k, hit, u = best
            # le mur touché doit être à peu près perpendiculaire au mur prolongé
            hx0, hx1, hy0, hy1 = max(hit[0] - Rw, 0), min(hit[0] + Rw + 1, W), max(hit[1] - Rw, 0), min(hit[1] + Rw + 1, H)
            gx, gy = np.nonzero(occ_at(slice(hx0, hx1), slice(hy0, hy1)))
            if len(gx) < 5:
                continue
            ev2, evec2 = np.linalg.eigh(np.cov(np.stack((gx, gy)).astype(float)))
            e = evec2[:, 1]
            if abs(float(np.dot(e, u))) > 0.5:
                continue
            # bout de la coupe : à mi-chemin entre le prolongement du mur et le pied de la perpendiculaire au mur
            # touché (confondus quand les deux murs sont perpendiculaires)
            g0 = np.array((gx.mean() + hx0, gy.mean() + hy0))
            foot = g0 + float(np.dot(np.array((x, y), float) - g0, e)) * e
            q = 0.5 * (foot + (straight if straight is not None else np.array(hit, float)))
            hit = (int(round(q[0])), int(round(q[1])))
            k = math.hypot(hit[0] - x, hit[1] - y)
            o1, o2 = (x, y), hit
            mid = (np.array(o1, float) + np.array(o2, float)) / 2
            near = max(10.0, 0.3 * k)
            if any(np.hypot(*(cm - mid)) < near for cm in crit_mid) or \
                    any(np.hypot(*((np.array(a, float) + np.array(b, float)) / 2 - mid)) < near for a, b in out):
                continue
            out.append((o1, o2))
        return out


# ---------------------------------------------------------------------- outils (cases)
def _contacts(occ, cx, cy, dcell):
    """Les deux cases de mur les plus proches du point (cx, cy) (cases, réel), de part et d'autre."""
    R = int(math.ceil(dcell)) + 2
    W, H = occ.shape
    ix, iy = int(round(cx)), int(round(cy))
    x0, x1, y0, y1 = max(ix - R, 0), min(ix + R + 1, W), max(iy - R, 0), min(iy + R + 1, H)
    wx, wy = np.nonzero(occ[x0:x1, y0:y1])
    if len(wx) < 2:
        return None
    vx, vy = wx + x0 - cx, wy + y0 - cy
    d = np.hypot(vx, vy)
    i1 = int(np.argmin(d))
    cosang = (vx * vx[i1] + vy * vy[i1]) / np.maximum(d * d[i1], 1e-9)
    opp = (cosang < -0.5) & (d <= max(d[i1], 1.0) * 1.3 + 2.0)
    if not opp.any():
        return None
    # coupe la plus courte entre les deux bords (bout de mur -> mur d'en face : perpendiculaire à celui-ci)
    j = np.nonzero(opp)[0]
    i2 = int(j[np.argmin(np.hypot(vx[j] - vx[i1], vy[j] - vy[i1]))])
    same = np.nonzero(cosang > 0.5)[0]
    i1 = int(same[np.argmin(np.hypot(vx[same] - vx[i2], vy[same] - vy[i2]))])
    return (int(wx[i1] + x0), int(wy[i1] + y0)), (int(wx[i2] + x0), int(wy[i2] + y0))


def _virtual_cut(occ, c, din, max_cells):
    """Ligne perpendiculaire au sens d'entrée, du point c jusqu'aux murs de chaque côté."""
    W, H = occ.shape
    u = np.array((-din[1], din[0]))
    ends = []
    for s in (1, -1):
        q = None
        for k in range(1, int(max_cells)):
            x, y = int(round(c[0] + s * k * u[0])), int(round(c[1] + s * k * u[1]))
            if not (0 <= x < W and 0 <= y < H):
                break
            q = (x, y)
            if occ[x, y]:
                break
        if q is None:
            return None
        ends.append(q)
    return ends[0], ends[1]


def _side_label(lab, c, nrm):
    W, H = lab.shape
    for k in range(1, 6):
        x, y = int(round(c[0] + k * nrm[0])), int(round(c[1] + k * nrm[1]))
        if 0 <= x < W and 0 <= y < H and lab[x, y] > 0:
            return int(lab[x, y])
    return 0


def _cut_len(cd):
    return math.hypot(cd["o1"][0] - cd["o2"][0], cd["o1"][1] - cd["o2"][1])


def _seg_dist(c, a, b):
    a, b, c = np.asarray(a, float), np.asarray(b, float), np.asarray(c, float)
    ab = b - a
    t = float(np.clip(np.dot(c - a, ab) / max(np.dot(ab, ab), 1e-9), 0, 1))
    return float(np.linalg.norm(a + t * ab - c))


def _pos_key(pos, q: float = 15.0) -> int:
    """Identifiant tiré d'une position (cases de q px) : le même chez tous les drones pour le même passage."""
    return int(round(float(pos[0]) / q) + 1000) * 10000 + int(round(float(pos[1]) / q) + 1000)
