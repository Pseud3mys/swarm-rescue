"""Points clés de la carte : goulots (passages où deux drones ne se croisent pas) et leurs entrées.

Infrastructure commune (plan « points clés ») : croisement impossible dans un goulot (brain_avoid._can_pass, places), affichage
(debug), et plus tard points de dépose des blessés et postes. Tirés de la carte topologique (topo.TopoMap : pièces
= noyaux à plus de topo_room_core du mur étendus sans traverser les murs, reste = couloirs, passages = interfaces
entre régions, avec leur largeur), calculée sur la carte d'occupation fusionnée : les drones d'un réseau obtiennent à
peu près les mêmes goulots (identité = position).

Passages classés par largeur (couloir = région couloir ; porte = interface étroite entre deux régions) :
  - "un"   : < 2 x narrow_px (50 px) : deux drones ne s'y croisent pas -> un seul sens à la fois (brain_avoid : le moins prioritaire attend dehors) ;
  - "deux" : < 2 x wide_px (70 px) : deux drones se croisent, pas un porteur (blessé traîné) face à un autre ;
  - "large" : le reste (toutes les autres portes et couloirs, pour l'information et le debug).
Zone rendue : classe de chaque case (ONE / TWO / WIDE, 0 hors passage).
Entrées : contact de la zone du passage avec chaque région voisine (un / deux), de part et d'autre (large).
(Essais écartés, perf/chokes_map.py sur MapFinal_2025_26_02 : largeur « plus grand dégagement à 30 px » -> la pièce de
chaque côté d'une porte, 0 goulot ; ligne centrale = maximum local de la distance au mur -> artefacts le long des
murs ; ouverture morphologique -> les disques des deux pièces se rejoignent dans une porte courte.)
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Optional

import cv2
import numpy as np

from .gridmap import FREE_THR, OCC_THR
from .geom import pos_key
from .topo import CORRIDOR, TopoMap


@dataclass
class Choke:
    id: tuple                    # geom.pos_key : position du goulot (stable d'un calcul à l'autre, commune aux drones)
    kind: str                    # "couloir" | "porte"
    cls: str                     # "un" (pas de croisement) | "deux" (croisement sans porteur) | "large"
    width: float                 # px
    pos: tuple                   # (x, y) monde : milieu
    entrances: list              # [(x, y)] monde : là où le goulot débouche sur une région plus large


class _Grid:
    """Ce que TopoMap lit d'une PlanGrid (free, closed, unknown, arena, m), sans calculer de chemins."""

    def __init__(self, m):
        view = m.view()
        self.m = m
        arena = np.zeros(view.shape, bool)
        arena[:m.w0, :m.h0] = True
        occ = ((view >= OCC_THR) & arena).astype(np.uint8)
        self.arena = arena
        self.closed = cv2.morphologyEx(occ, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
        self.free = (view <= FREE_THR) & arena
        self.unknown = ~self.free & (occ == 0) & arena


ONE, TWO, WIDE = 1, 2, 3                                       # classes de case (zone des passages)
CLS = {"un": ONE, "deux": TWO, "large": WIDE}


def chokepoints(m, narrow_px: float, wide_px: float = 35.0, r_room: float = 48.0,
                prev: Optional[TopoMap] = None, root_xy=None) -> tuple:
    """(classe de chaque case : 0 hors passage, ONE / TWO / WIDE ; [Choke] (tous les passages, classés) ; TopoMap)
    sur la carte d'occupation `m`. Une case de deux passages prend la classe la plus étroite."""
    g = _Grid(m)
    topo = TopoMap(g, root_xy, r_room=r_room, prev=prev)
    lim = 2.0 * wide_px
    zone = np.zeros(topo.labels.shape, bool)
    out = []
    by_region: dict = {}
    for lk in topo.links:
        by_region.setdefault(lk.a, []).append(lk)
        by_region.setdefault(lk.b, []).append(lk)

    cid = pos_key                                               # identité = position (commune à toute la topologie)

    def pt(xy):
        return (round(float(xy[0]), 1), round(float(xy[1]), 1))

    for rid, reg in topo.regions.items():                      # couloirs étroits
        if reg.kind != CORRIDOR or reg.width >= lim or len(by_region.get(rid, ())) < 2:
            continue
        zone |= topo.labels == rid
        out.append(Choke(cid(reg.interior), "couloir", "", round(reg.width, 1), pt(reg.interior),
                         [pt(lk.pos) for lk in by_region[rid]]))
    for lk in topo.links:                                       # portes étroites (hors couloirs déjà comptés)
        if lk.width >= lim or any(topo.regions[r].kind == CORRIDOR and topo.regions[r].width < lim
                                  for r in (lk.a, lk.b)):
            continue
        ents = []
        for r in (lk.a, lk.b):                                  # de part et d'autre, vers l'intérieur de chaque région
            u = np.asarray(topo.regions[r].interior, float) - lk.pos
            n = float(np.linalg.norm(u))
            ents.append(pt(lk.pos + (u / n if n > 1e-6 else np.zeros(2)) * min(n, narrow_px + 15.0)))
        ix, iy = m.world_to_cell(lk.pos)
        rr = int(np.ceil((lk.width / 2 + m.res) / m.res))
        zone[max(int(ix[0]) - rr, 0):int(ix[0]) + rr + 1, max(int(iy[0]) - rr, 0):int(iy[0]) + rr + 1] = True
        out.append(Choke(cid(lk.pos), "porte", "", round(lk.width, 1), pt(lk.pos), ents))
    zone &= topo.labels >= 0
    chokes, zcls = _merge(m, zone, out, topo.labels, 2.0 * narrow_px)
    wide = np.zeros(zcls.shape, bool)
    for rid, reg in topo.regions.items():                      # couloirs larges : information seulement
        if reg.kind == CORRIDOR and reg.width >= lim and len(by_region.get(rid, ())) >= 2:
            cells = topo.labels == rid
            wide |= cells
            cx, cy = np.argwhere(cells).mean(axis=0)            # milieu = centre des cases du couloir
            mid = m.cell_to_world(np.array([int(round(cx))]), np.array([int(round(cy))]))[0]
            chokes.append(Choke(cid(mid), "couloir", "large", round(reg.width, 1), pt(mid),
                                [pt(lk.pos) for lk in by_region[rid]]))
    for lk in topo.links:                                       # portes larges
        if lk.width < lim or any(topo.regions[r].kind == CORRIDOR for r in (lk.a, lk.b)):
            continue
        ents = []
        for r in (lk.a, lk.b):
            u = np.asarray(topo.regions[r].interior, float) - lk.pos
            n = float(np.linalg.norm(u))
            ents.append(pt(lk.pos + (u / n if n > 1e-6 else np.zeros(2)) * min(n, narrow_px + 15.0)))
        ix, iy = m.world_to_cell(lk.pos)
        rr = int(np.ceil((lk.width / 2 + m.res) / m.res))
        wide[max(int(ix[0]) - rr, 0):int(ix[0]) + rr + 1, max(int(iy[0]) - rr, 0):int(iy[0]) + rr + 1] = True
        chokes.append(Choke(cid(lk.pos), "porte", "large", round(lk.width, 1), pt(lk.pos), ents))
    zcls[wide & (zcls == 0) & (topo.labels >= 0)] = WIDE
    # Forme réelle de chaque passage, mesurée sur la carte d'occupation : les régions de topo sont raccourcies (les
    # pièces débordent dans les bouts des couloirs : un couloir de 200 px n'en gardait que 90). Zone = rectangle mesuré.
    occ = g.closed.astype(bool)
    out, zr = [], np.zeros(zcls.shape, np.int8)
    for c in chokes:                                            # portes larges : axe tiré des « centres » des pièces,
        out.append(c if c.kind == "porte" and c.cls == "large" else _shape(m, occ, c, zr))   # souvent de biais
    keep = zr == 0                                              # passages sans axe mesurable : zone de topo
    zr[keep] = zcls[keep]
    return zr, out, topo


def _runs(m, occ, q, v, cap):
    """Distance libre depuis q dans les sens +v et -v (jusqu'à cap px), pas d'une demi-case."""
    ds = np.arange(0.0, cap + 1e-6, m.res / 2)
    out = []
    for sg in (1.0, -1.0):
        ix, iy = m.world_to_cell(q[None, :] + sg * ds[:, None] * v[None, :])
        hit = occ[ix, iy]
        k = int(np.argmax(hit)) if hit.any() else len(ds)
        out.append(float(ds[max(k - 1, 0)]))
    return out


def _shape(m, occ, c: Choke, zr) -> Choke:
    """Axe = des deux premiers contacts (côtés) ; largeur mesurée au milieu (recentré en travers) ; le passage s'étend
    le long de l'axe tant que la section reste < 1,25 x sa largeur (+ 1 case). Écrit sa classe dans zr (la plus
    étroite gagne) et renvoie le passage avec son vrai milieu et ses entrées juste au-delà des deux bouts."""
    if len(c.entrances) < 2:
        return c
    u = np.subtract(c.entrances[1], c.entrances[0]).astype(float)
    n = float(np.linalg.norm(u))
    if n < 1e-6:
        return c
    u /= n
    v = np.array((-u[1], u[0]))
    P = np.asarray(c.pos, float)
    cap = 4.0 * max(c.width, 2 * m.res)
    a, b = _runs(m, occ, P, v, cap)
    P = P + v * (a - b) / 2.0                                  # recentré en travers
    w0 = a + b
    lim = 1.25 * w0 + m.res
    ends = []
    for sg in (1.0, -1.0):
        s = 0.0
        while s < 1000.0:
            q = P + sg * (s + m.res / 2) * u
            ix, iy = m.world_to_cell(q)
            if occ[ix[0], iy[0]]:
                break
            a, b = _runs(m, occ, q, v, lim)
            if a + b >= lim:
                break
            s += m.res / 2
        ends.append(s)
    L = max((ends[0] + ends[1]) / 2.0, m.res)
    mid = P + u * (ends[0] - ends[1]) / 2.0
    ss = np.arange(-L, L + 1e-6, m.res / 2)
    tt = np.arange(-w0 / 2, w0 / 2 + 1e-6, m.res / 2)
    pts = mid[None, None, :] + ss[:, None, None] * u + tt[None, :, None] * v
    ix, iy = m.world_to_cell(pts.reshape(-1, 2))
    k = CLS[c.cls]
    free = ~occ[ix, iy]
    ix, iy = ix[free], iy[free]
    cur = zr[ix, iy]
    sel = (cur == 0) | (cur > k)
    zr[ix[sel], iy[sel]] = k
    off = L + 20.0
    ents = [(round(float(q[0]), 1), round(float(q[1]), 1)) for q in (mid - u * off, mid + u * off)]
    return Choke(c.id, c.kind, c.cls, c.width, (round(float(mid[0]), 1), round(float(mid[1]), 1)),
                 ents + list(c.entrances[2:]))


def _merge(m, zone, parts, labels, one_px: float) -> tuple:
    """Un même passage ressort en morceaux (couloirs + porte) : on regroupe ceux dont les zones sont à moins de 2 cases.
    Entrées : contact de la zone regroupée avec chaque région voisine (une par côté, >= 3 cases de contact)."""
    k5 = np.ones((5, 5), np.uint8)
    n, lab = cv2.connectedComponents(cv2.dilate(zone.astype(np.uint8), k5), connectivity=8)
    groups: dict = {}
    for c in parts:
        ix, iy = m.world_to_cell(np.asarray(c.pos, float))
        groups.setdefault(int(lab[int(ix[0]), int(iy[0])]) or -len(groups) - 1, []).append(c)
    out = []
    zcls = np.zeros(zone.shape, np.int8)
    for L, cs in groups.items():
        gz = zone & (lab == L) if L > 0 else np.zeros(zone.shape, bool)
        ents = []
        if gz.any():
            ring = (cv2.dilate(gz.astype(np.uint8), k5) > 0) & ~zone & (labels >= 0)
            for r in np.unique(labels[ring]):
                cells = np.argwhere(ring & (labels == r))
                if len(cells) >= 3:
                    cx, cy = cells.mean(axis=0)
                    xy = m.cell_to_world(np.array([int(round(cx))]), np.array([int(round(cy))]))[0]
                    ents.append((round(float(xy[0]), 1), round(float(xy[1]), 1)))
        if len(ents) < 2:
            continue                                            # ne relie pas deux régions : pas un passage
        if gz.any():                                            # milieu = centre des cases du passage (le point
            cx, cy = np.argwhere(gz).mean(axis=0)               # « intérieur » de topo est souvent décalé)
            P = m.cell_to_world(np.array([int(round(cx))]), np.array([int(round(cy))]))[0]
        else:
            P = np.mean([c.pos for c in cs], axis=0)
        ix, iy = m.world_to_cell(P)
        w = min(c.width for c in cs)
        k = ONE if w < one_px else TWO
        zcls[gz & ((zcls == 0) | (zcls > k))] = k
        out.append(Choke(("g", int(ix[0]) // 3, int(iy[0]) // 3),
                         "couloir" if any(c.kind == "couloir" for c in cs) else "porte", "un" if w < one_px else "deux",
                         w, (round(float(P[0]), 1), round(float(P[1]), 1)), ents))
    return out, zcls
