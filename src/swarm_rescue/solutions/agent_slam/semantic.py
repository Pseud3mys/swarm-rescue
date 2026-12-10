"""Carte sémantique : régions (pièces, couloirs), passages (portes, entrées de couloir, bords de zone). README § 6.

Méthode (segmentation par squelette, Bormann et al. 2016) sur la carte 3 px :
  1. espace libre = tout ce qui n'est pas mur (l'inconnu compte comme libre : une porte vers une pièce pas encore vue
     reste une porte) ; distance au mur D en chaque case ;
  2. squelette de l'espace où le drone passe (D >= sem_pass_min) ;
  3. points critiques : sur le squelette, minimum local de D, avec D qui remonte nettement des deux côtés (porte,
     étranglement) ou d'un seul côté, l'autre restant étroit sur une longueur (entrée de couloir) ;
  4. ligne de coupe : du point critique aux deux murs les plus proches, de part et d'autre ;
  5. régions = composantes de l'espace libre coupé ; petites régions recollées ; pièce ou couloir selon la forme ;
  6. bords de zone sans radio / sans GPS (vus par le drone quand le signal se coupe ou revient) : la porte la plus
     proche si elle est sur le trajet, sinon une ligne de coupe virtuelle (README § 6.4).

Identifiants stables : une région garde l'identifiant de l'ancienne région qu'elle recouvre le plus ; un passage celui
de l'ancien passage le plus proche.

Convention des grilles : [ix, iy] comme gridmap.py ; cv2 dessine en (colonne, ligne) = (iy, ix).
"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass, field
from typing import Dict, List, Optional

import cv2
import numpy as np
from scipy import ndimage
from skimage.morphology import skeletonize

from .config import Params

ZONE_KINDS = ("radio", "gps")


@dataclass
class Passage:
    id: int
    pos: np.ndarray                    # monde (px) : point critique, ou milieu du bord de zone
    width: float                       # px
    cls: str                           # « un », « deux », « large »
    ends: tuple                        # deux points monde : la ligne de coupe
    kind: str = "porte"                # porte / couloir (entrée de couloir) / zone (coupe virtuelle)
    regions: tuple = (-1, -1)          # identifiants des régions de chaque côté (-1 : inconnu)
    tags: set = field(default_factory=set)   # entree_radio, entree_gps, vers_inconnu
    # kind « bout » : fin de pièce, un mur s'arrête face à un mur perpendiculaire (coupe = son prolongement)


@dataclass
class Region:
    id: int
    kind: str                          # piece / couloir
    area: float                        # px²
    center: np.ndarray                 # monde : point le plus dégagé
    width: float                       # px : largeur typique (2 x distance au mur médiane sur le squelette)
    open: bool                         # touche l'inconnu : à explorer
    tags: set = field(default_factory=set)   # sans_radio, sans_gps


class SemanticMap:
    def __init__(self, params: Params, me: int = 0):
        self.p = params
        self.me = me
        self.passages: List[Passage] = []
        self.regions: Dict[int, Region] = {}
        self.rid: Optional[np.ndarray] = None        # identifiant de région par case (-1 : mur / rien)
        self.origin = None
        self.D: Optional[np.ndarray] = None          # distance au mur (px)
        self._next_rid = 0
        self._next_pid = 0
        self._events: Dict[str, list] = {k: [] for k in ZONE_KINDS}   # (milieu, direction vers l'intérieur)
        self._inside: Dict[str, list] = {k: [] for k in ZONE_KINDS}   # (position, dans la zone ?) espacées
        self.res = params.res * params.sem_pool                       # px par case de `rid`
        self.tsec: Dict[str, float] = {}
        self.stats: Dict[str, int] = {}
        self._state = None                                     # état par case f au dernier calcul (changements)
        self._blocks: Dict[tuple, list] = {}
        self._received: set = set()
        self.t_update = -10 ** 9
        # com (étape 4c.4) : par bloc, (cases connues, auteur) de la description gardée ; blocs décrits par moi à
        # publier ; mes propres bords de zone et points « dans la zone » (les reçus vont dans _events / _inside)
        self._bmeta: Dict[tuple, tuple] = {}
        self._to_pub: set = set()
        self._own_ev: Dict[str, list] = {k: [] for k in ZONE_KINDS}
        self._own_in: Dict[str, list] = {k: [] for k in ZONE_KINDS}
        self._pub_n: Dict[tuple, int] = {}

    # ------------------------------------------------------------------ zones (appelé à chaque pas par l'agent)
    def zone_cross(self, kind: str, a, b, entering: bool) -> None:
        """Le signal `kind` s'est coupé (entering) ou est revenu entre la pose a (pas précédent) et b."""
        a, b = np.asarray(a, float)[:2], np.asarray(b, float)[:2]
        d = b - a if entering else a - b                       # vers l'intérieur de la zone
        n = np.linalg.norm(d)
        if n < 1e-6:
            return
        self._events[kind].append(((a + b) / 2, d / n))
        self._own_ev[kind].append(self._events[kind][-1])

    def zone_inside(self, kind: str, pos, inside: bool) -> None:
        """Position du drone et état du signal (coupé = dans la zone), gardée tous les 20 px."""
        pts = self._own_in[kind]
        q = np.asarray(pos, float)[:2]
        if not pts or np.hypot(*(pts[-1][0] - q)) > 20.0 or pts[-1][1] != inside:
            pts.append((q, inside))
            self._inside[kind].append((q, inside))

    # ------------------------------------------------------------------ com de l'étage carte (étape 4c.4)
    def comm_out(self, t: int) -> list:
        """Ce que la sémantique publie [(flux, clé, données, octets)], tout dans le flux « petit » :
          - chaque bloc que j'ai décrit depuis la dernière fois, avec ses cases connues, sauf si j'en garde une
            description reçue plus renseignée (« le plus renseigné gagne », README § 10.5) ;
          - mes bords de zone (un par passage du signal), une fois ;
          - mes points « dans la zone / hors zone », par lots."""
        out = []
        for key in sorted(self._to_pub):
            n, src = self._bmeta.get(key, (0, self.me))
            if src != self.me:
                continue
            items = tuple((it["kind"], tuple(it["o1"]), tuple(it["o2"]), it["id"])
                          for it in self.export_block(key, self.origin if self.origin is not None else (0.0, 0.0)))
            out.append(("petit", ("bloc",) + tuple(key), (n, items), 8 + 30 * len(items)))
        self._to_pub.clear()
        for kind in ZONE_KINDS:
            ev, k0 = self._own_ev[kind], self._pub_n.get(("zone", kind), 0)
            for j in range(k0, len(ev)):
                out.append(("petit", ("zone", kind, j), (tuple(ev[j][0]), tuple(ev[j][1])), 24))
            self._pub_n[("zone", kind)] = len(ev)
            ins, k0 = self._own_in[kind], self._pub_n.get(("in", kind), 0)
            if len(ins) - k0 >= self.p.sem_comm_in_batch or (len(ins) > k0 and t % 100 == 0):
                pts = tuple((float(q[0]), float(q[1]), bool(b)) for q, b in ins[k0:])
                out.append(("petit", ("in", kind, k0), pts, 9 * len(pts)))
                self._pub_n[("in", kind)] = len(ins)
        return out

    def comm_in(self, it, tf=None) -> None:
        """Donnée reçue (comm_map.Item) : bloc, bord de zone ou points de zone d'un autre drone. `tf(origine, pos)`
        donne le décalage (x, y, cap) de ce drone près de pos (Slam.offset_at, étape 4c.3) ; absent : aucun."""
        kind = it.key[0]

        def move(pos):
            if tf is None:
                return np.asarray(pos, float)
            T = tf(it.origin, pos)
            c, s = math.cos(T[2]), math.sin(T[2])
            return np.array((T[0] + c * pos[0] - s * pos[1], T[1] + s * pos[0] + c * pos[1]))

        if kind == "bloc":
            key = tuple(it.key[1:])
            n, items = it.data
            cur = self._bmeta.get(key)
            if cur is not None and (n < cur[0] or n == cur[0] and it.origin >= cur[1]):
                return                                       # la mienne (ou une reçue) est au moins aussi renseignée
            if self.origin is None:
                return
            self.import_block(key, [dict(kind=k, o1=move(o1), o2=move(o2), id=pid) for k, o1, o2, pid in items],
                              self.origin)
            self._bmeta[key] = (n, it.origin)
            self._to_pub.discard(key)
        elif kind == "zone":
            mid, d = it.data
            m2 = move(mid)
            d2 = move((mid[0] + d[0], mid[1] + d[1])) - m2
            self._events[it.key[1]].append((m2, d2 / max(np.linalg.norm(d2), 1e-6)))
        elif kind == "in":
            self._inside[it.key[1]].extend((move((x, y)), b) for x, y, b in it.data)

    # ------------------------------------------------------------------ échange par blocs (radio, plus tard)
    def export_block(self, key, origin):
        """Ce qu'un bloc (bx, by) contient, en coordonnées monde : à envoyer avec les sous-cartes de la zone.
        Par passage : sorte, extrémités de la coupe (px), identifiant. Quelques dizaines d'octets par passage."""
        r3 = self.p.res
        out = []
        for cd in self._blocks.get(tuple(key), []):
            o1 = np.asarray(origin, float) + (np.asarray(cd["o1"], float) + 0.5) * r3
            o2 = np.asarray(origin, float) + (np.asarray(cd["o2"], float) + 0.5) * r3
            pid = cd.get("id")
            if pid is None:
                mid = (o1 + o2) / 2
                best = min(self.passages, key=lambda q: float(np.hypot(*(q.pos - mid))), default=None)
                pid = best.id if best is not None and np.hypot(*(best.pos - mid)) < 15.0 else None
            out.append(dict(kind=cd["kind"], o1=o1.round(1).tolist(), o2=o2.round(1).tolist(), id=pid))
        return out

    def import_block(self, key, items, origin):
        """Pose un bloc reçu tel quel (pas de recalcul) ; ses passages gardent leur identifiant. En cas de conflit
        d'identifiant avec un passage déjà connu au même endroit, le plus petit l'emporte (règle commune à tous)."""
        r3 = self.p.res
        lst = []
        for it in items:
            o1 = (np.asarray(it["o1"], float) - np.asarray(origin, float)) / r3 - 0.5
            o2 = (np.asarray(it["o2"], float) - np.asarray(origin, float)) / r3 - 0.5
            pid = it.get("id")
            mid = (np.asarray(it["o1"], float) + np.asarray(it["o2"], float)) / 2
            for q in self.passages:
                if pid is not None and np.hypot(*(q.pos - mid)) < 15.0:
                    pid = min(pid, q.id)
            lst.append(dict(kind=it["kind"], o1=tuple(o1.round().astype(int)), o2=tuple(o2.round().astype(int)),
                            id=pid))
        self._blocks[tuple(key)] = lst
        self._received.add(tuple(key))

    # ------------------------------------------------------------------ calcul
    def _lap(self, name, t0):
        t1 = time.perf_counter()
        self.tsec[name] = self.tsec.get(name, 0.0) + 1e3 * (t1 - t0)
        return t1

    def update(self, L: np.ndarray, origin, t: int = 0, dirty_boxes=None) -> None:
        """Recalcule la carte sémantique. Seuls les blocs dont l'état (libre vu / mur / inconnu) a assez changé
        depuis leur dernier calcul sont refaits (squelette, points critiques, bouts de mur), avec une marge ; les
        passages ailleurs sont gardés. `dirty_boxes` (cases 3 px, Slam.render_dirty) : on ne cherche les changements
        que là. Le recollage des régions reste global (composantes connexes)."""
        p, r3, f = self.p, self.p.res, self.p.sem_pool
        t0 = time.perf_counter()
        self.t_update = t
        origin = np.asarray(origin, float)
        r = r3 * f
        Wc, Hc = L.shape[0] // f, L.shape[1] // f
        B = p.sem_block_cells
        nbx, nby = -(-Wc // B), -(-Hc // B)
        if self._state is None or self._state.shape != (Wc, Hc):
            self._state = np.full((Wc, Hc), 2, np.int8)
            self._occ = np.zeros((Wc, Hc), np.uint8)
            self._unknown = np.ones((Wc, Hc), bool)
            self._D = np.zeros((Wc, Hc), np.float32)
            self._sk = np.zeros((Wc, Hc), bool)
            dirty_boxes = None                                # premier calcul : toute la carte
        if dirty_boxes is None:
            boxes = [(0, Wc, 0, Hc)]
        else:                                                 # boîtes 3 px -> masque de blocs -> un rectangle
            touched = np.zeros((nbx, nby), np.uint8)          # par groupe de blocs touchés (chaque case lue une fois)
            for bx0, bx1, by0, by1 in dirty_boxes:
                touched[(bx0 // f) // B:-(-(bx1 // f + 1) // B), (by0 // f) // B:-(-(by1 // f + 1) // B)] = 1
            boxes = []
            nt, _, tst, _ = cv2.connectedComponentsWithStats(touched, connectivity=8)
            for k in range(1, nt):
                ty0, tx0, th, tw = tst[k, 0], tst[k, 1], tst[k, 2], tst[k, 3]
                boxes.append((tx0 * B, min((tx0 + tw) * B, Wc), ty0 * B, min((ty0 + th) * B, Hc)))
        db = np.zeros((nbx, nby), bool)
        new_known = np.zeros((nbx, nby), np.int32)
        flips = np.zeros((nbx, nby), np.int32)
        for x0, x1, y0, y1 in boxes:
            if x1 <= x0 or y1 <= y0:
                continue
            Lb = L[x0 * f:x1 * f, y0 * f:y1 * f]
            w, h = x1 - x0, y1 - y0
            o = (Lb > p.lo_occ)[:w * f, :h * f].reshape(w, f, h, f).max(axis=(1, 3))
            u = (np.abs(Lb) < 0.05)[:w * f, :h * f].reshape(w, f, h, f).all(axis=(1, 3))
            st = o.astype(np.int8) + 2 * (u & ~o).astype(np.int8)
            old = self._state[x0:x1, y0:y1]
            nk = (old == 2) & (st != 2)
            fl = (old != 2) & (st != old)
            pw, ph = -(-w // B) * B, -(-h // B) * B
            pad = lambda a: np.pad(a, ((0, pw - w), (0, ph - h)))
            new_known[x0 // B:x0 // B + pw // B, y0 // B:y0 // B + ph // B] += \
                pad(nk).reshape(pw // B, B, ph // B, B).sum(axis=(1, 3))
            flips[x0 // B:x0 // B + pw // B, y0 // B:y0 // B + ph // B] += \
                pad(fl).reshape(pw // B, B, ph // B, B).sum(axis=(1, 3))
            self._pending = getattr(self, "_pending", {})
            self._pending[(x0, x1, y0, y1)] = st
        db = (new_known >= p.sem_block_new) | (flips >= p.sem_block_flips)
        recv = np.zeros_like(db)
        for key in self._received:                            # blocs reçus d'un autre drone : déjà décrits
            if 0 <= key[0] < nbx and 0 <= key[1] < nby:
                recv[key] = db[key]
                db[key] = False
        self._received = set()
        t0 = self._lap("changements", t0)
        self.stats["blocs_refaits"] = self.stats.get("blocs_refaits", 0) + int(db.sum())
        self.stats["blocs_recus"] = self.stats.get("blocs_recus", 0) + int(recv.sum())
        self.stats["blocs"] = self.stats.get("blocs", 0) + nbx * nby
        for mask, describe in ((db, True), (recv & ~db, False)):
            if not mask.any():
                continue
            ncl, cl, st, _ = cv2.connectedComponentsWithStats(
                cv2.dilate(mask.astype(np.uint8), np.ones((3, 3), np.uint8)) if describe else mask.astype(np.uint8),
                connectivity=8)
            # bloc reçu : grille seulement (libre, distance, squelette), marge réduite, pas de recherche de passages
            M = int(math.ceil((p.sem_side_px + 2 * p.sem_door_max) / r)) if describe else B // 2
            for k in range(1, ncl):
                # stats cv2 en (colonne, ligne) = (iy, ix) des blocs
                by0, bx0, bh, bw = st[k, 0], st[k, 1], st[k, 2], st[k, 3]
                core = (bx0 * B, min((bx0 + bw) * B, Wc), by0 * B, min((by0 + bh) * B, Hc))
                win = (max(core[0] - M, 0), min(core[1] + M, Wc), max(core[2] - M, 0), min(core[3] + M, Hc))
                self._window(L, core, win, describe)
        db = db | recv
        for (x0, x1, y0, y1), st in getattr(self, "_pending", {}).items():
            m = np.repeat(np.repeat(db, B, 0), B, 1)[x0:x1, y0:y1]
            self._state[x0:x1, y0:y1] = np.where(m, st, self._state[x0:x1, y0:y1])
        self._pending = {}
        t0 = self._lap("blocs", t0)
        occ, unknown, D, sk = self._occ, self._unknown, self._D, self._sk
        free = occ == 0

        # lignes de coupe : passages gardés, puis bords de zone (porte la plus proche, sinon coupe virtuelle)
        cut = np.zeros_like(occ)
        cands = [dict(kind=c["kind"], o1=c["o1"], o2=c["o2"], tags=set(), id=c.get("id"))
                 for lst in self._blocks.values() for c in lst]

        def line(o1, o2):                                   # extrémités en cases 3 px -> coupe en cases f
            a, b = (np.asarray(o1, float) + 0.5) / f - 0.5, (np.asarray(o2, float) + 0.5) / f - 0.5
            u = (b - a) / max(np.linalg.norm(b - a), 1e-6)  # prolongée d'une case dans chaque mur : les murs fins
            a, b = a - u, b + u                             # du SLAM laisseraient un trou au bout
            cv2.line(cut, (int(round(a[1])), int(round(a[0]))), (int(round(b[1])), int(round(b[0]))), 1, 1)

        for cd in cands:
            line(cd["o1"], cd["o2"])
        for zk in ZONE_KINDS:
            for mid, din in self._zone_clusters(zk):
                c = (mid - origin) / r
                c3 = (mid - origin) / r3
                best, bd = None, p.sem_zone_door / r3
                for cd in cands:
                    dd = _seg_dist(c3, cd["o1"], cd["o2"])
                    if dd < bd:
                        best, bd = cd, dd
                if best is not None:
                    best["tags"].add(f"entree_{zk}")
                    continue
                ends = _virtual_cut(occ, c, din, 300.0 / r)
                if ends is None:
                    continue
                o1, o2 = ((np.asarray(e, float) + 0.5) * f - 0.5 for e in ends)
                line(o1, o2)
                cands.append(dict(kind="zone", o1=o1, o2=o2, tags={f"entree_{zk}"}))
        t0 = self._lap("coupes", t0)

        # régions
        # régions sur le libre déjà vu : par l'inconnu, une région déborderait derrière un mur pas encore vu.
        # « ouverte » = bordée d'inconnu
        seen_free = free & ~unknown
        unk_edge = cv2.dilate(unknown.astype(np.uint8), np.ones((3, 3), np.uint8)).astype(bool) & seen_free
        n, lab = cv2.connectedComponents((seen_free & (cut == 0)).astype(np.uint8), connectivity=4)
        lab = lab.astype(np.int32)
        flat = lab.ravel()
        area = np.bincount(flat, minlength=n)
        known_free = np.bincount(flat, weights=(free & ~unknown).ravel(), minlength=n)
        unk = np.bincount(flat, weights=unk_edge.ravel(), minlength=n)
        real = known_free > 20                            # au moins un peu de libre vu
        real[0] = False
        parent = np.arange(n)

        def find(a):
            while parent[a] != a:
                parent[a] = parent[parent[a]]
                a = parent[a]
            return a

        # côtés de chaque coupe
        for cd in cands:
            o1, o2 = np.asarray(cd["o1"], float), np.asarray(cd["o2"], float)
            u = o2 - o1
            nrm = np.array((-u[1], u[0])) / max(np.linalg.norm(u), 1e-6)
            c = ((o1 + o2) / 2 + 0.5) / f - 0.5                     # milieu de la coupe, en cases f
            cd["sides"] = (_side_label(lab, c, nrm), _side_label(lab, c, -nrm))
        # petites régions recollées à leur voisine par le passage le plus large
        min_cells = p.sem_min_area / (r * r)
        small = np.nonzero(real & (area < min_cells))[0]
        by_side: Dict[int, list] = {}                     # région -> coupes qui la bordent
        for cd in cands:
            for sd_ in cd["sides"]:
                by_side.setdefault(int(sd_), []).append(cd)
        for a in small[np.argsort(area[small])]:
            best, bw = None, -1.0
            for cd in by_side.get(int(a), ()):
                s1, s2 = cd["sides"]
                if a in (s1, s2):
                    o = s2 if s1 == a else s1
                    if o > 0 and real[o] and find(o) != find(a):
                        w = _cut_len(cd)
                        if w > bw:
                            best, bw = o, w
            if best is not None:
                parent[find(a)] = find(best)
        roots = np.arange(n)
        for a in np.nonzero(parent != roots)[0]:
            roots[a] = find(a)
        lab = roots[lab]
        area = np.bincount(lab.ravel(), minlength=n)
        known_free = np.bincount(lab.ravel(), weights=(free & ~unknown).ravel(), minlength=n)
        unk = np.bincount(lab.ravel(), weights=unk_edge.ravel(), minlength=n)
        real = (known_free > 20) & (area >= min_cells * 0.5)
        real[0] = False
        t0 = self._lap("régions", t0)

        # identifiants stables
        new_ids = self._inherit_regions(lab, real, origin)
        rid = np.where(real[lab], new_ids[lab], -1).astype(np.int32)

        # description des régions
        idx = np.nonzero(real)[0]
        regions: Dict[int, Region] = {}
        if len(idx):
            # centre = case du squelette la plus loin des murs (le squelette est creux : pas de passe sur la carte)
            skx, sky = np.nonzero(sk)
            sl, sd = lab[skx, sky], D[skx, sky]
            so = np.argsort(sl, kind="stable")
            sl, sd, skx, sky = sl[so], sd[so], skx[so], sky[so]
            bounds = np.searchsorted(sl, idx), np.searchsorted(sl, idx, side="right")
            cen = []
            for k, a in enumerate(idx):
                i0, i1 = bounds[0][k], bounds[1][k]
                cen.append((skx[i0 + int(np.argmax(sd[i0:i1]))], sky[i0 + int(np.argmax(sd[i0:i1]))]) if i1 > i0 else None)
            lack = [a for k, a in enumerate(idx) if cen[k] is None]
            if lack:                                          # petite région sans squelette
                extra = dict(zip(lack, ndimage.maximum_position(D, lab, lack)))
                cen = [c if c is not None else extra[a] for c, a in zip(cen, idx)]
            for k, a in enumerate(idx):
                ds = sd[bounds[0][k]:bounds[1][k]]
                if len(ds) >= 3:
                    w, cvv = 2 * float(np.median(ds)), float(np.std(ds) / max(np.mean(ds), 1e-6))
                else:
                    w, cvv = 2 * float(D[cen[k]]), 1.0
                ar = float(area[a]) * r * r
                corr = ar / max(w * w, 1.0) >= p.sem_corr_elong and cvv < p.sem_corr_cv
                regions[int(new_ids[a])] = Region(int(new_ids[a]), "couloir" if corr else "piece", ar,
                                                  origin + (np.asarray(cen[k], float) + 0.5) * r, w,
                                                  bool(unk[a] > 5))
        for zk in ZONE_KINDS:
            cnt: Dict[int, list] = {}
            for q, ins in self._inside[zk]:
                c = ((q - origin) / r).astype(int)
                if 0 <= c[0] < rid.shape[0] and 0 <= c[1] < rid.shape[1] and rid[c[0], c[1]] >= 0:
                    cnt.setdefault(int(rid[c[0], c[1]]), [0, 0])[int(ins)] += 1
            for k, (n_out, n_in) in cnt.items():
                if n_in >= 2 and n_in > n_out and k in regions:
                    regions[k].tags.add(f"sans_{zk}")

        # passages
        passages = []
        for cd in cands:
            s1, s2 = (int(roots[x]) for x in cd["sides"])          # côtés recollés : leur région d'accueil
            r1 = int(new_ids[s1]) if s1 > 0 and real[s1] else -1
            r2 = int(new_ids[s2]) if s2 > 0 and real[s2] else -1
            if r1 == r2 and cd["kind"] != "zone":
                continue                                  # coupe interne (petite région recollée)
            if r1 < 0 and r2 < 0:
                continue
            w = _cut_len(cd) * r3 - r3
            o1 = origin + (np.asarray(cd["o1"], float) + 0.5) * r3
            o2 = origin + (np.asarray(cd["o2"], float) + 0.5) * r3
            pos = (o1 + o2) / 2                                    # milieu de la coupe
            cls = "un" if w < p.sem_width_one else ("deux" if w < p.sem_width_two else "large")
            tags = set(cd["tags"])
            if (r1 >= 0 and regions[r1].open) or (r2 >= 0 and regions[r2].open) or min(r1, r2) < 0:
                tags.add("vers_inconnu")
            passages.append(Passage(cd.get("id") if cd.get("id") is not None else -1, pos, w, cls, (o1, o2),
                                    cd["kind"], (r1, r2), tags))
        self._inherit_passages(passages)
        self.passages, self.regions, self.rid, self.origin, self.D = passages, regions, rid, origin, D
        self._lap("description", t0)

    def _window(self, L, core, win, describe=True):
        """Refait squelette, points critiques et bouts de mur dans la fenêtre `win` (cases f) ; garde le résultat
        dans `core` (la marge sert seulement à voir assez loin autour)."""
        p, f, r = self.p, self.p.sem_pool, self.p.res * self.p.sem_pool
        x0, x1, y0, y1 = win
        L3 = L[x0 * f:x1 * f, y0 * f:y1 * f]
        occ3 = cv2.morphologyEx((L3 > p.lo_occ).astype(np.uint8), cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
        unk3 = np.abs(L3) < 0.05
        w, h = x1 - x0, y1 - y0
        occ = occ3[:w * f, :h * f].reshape(w, f, h, f).max(axis=(1, 3))
        unknown = unk3[:w * f, :h * f].reshape(w, f, h, f).all(axis=(1, 3)) & (occ == 0)
        free = occ == 0
        D = cv2.distanceTransform(free.astype(np.uint8), cv2.DIST_L2, 5) * r
        k = 2 * int(p.sem_side_px / r) + 1
        near = cv2.dilate((free & ~unknown).astype(np.uint8), cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k)))
        sk = skeletonize((D >= p.sem_pass_min) & (near > 0))
        cx0, cx1, cy0, cy1 = core
        a, b, c, d = cx0 - x0, cx1 - x0, cy0 - y0, cy1 - y0
        self._occ[cx0:cx1, cy0:cy1] = occ[a:b, c:d]
        self._unknown[cx0:cx1, cy0:cy1] = unknown[a:b, c:d]
        self._D[cx0:cx1, cy0:cy1] = D[a:b, c:d]
        self._sk[cx0:cx1, cy0:cy1] = sk[a:b, c:d]
        if not describe:
            return
        crit = self._critical(sk, D, occ3, f)
        off = np.array((x0 * f, y0 * f))
        tips = self._wall_tips(occ3, unk3, crit, (L, off))   # rayons sur toute la carte (L brute, lue case par case)

        def in_core(o1, o2):
            m = ((np.asarray(o1, float) + np.asarray(o2, float)) / 2 + 0.5) / f - 0.5
            return cx0 <= m[0] < cx1 and cy0 <= m[1] < cy1

        B = p.sem_block_cells
        for bx in range(cx0 // B, -(-cx1 // B)):
            for by in range(cy0 // B, -(-cy1 // B)):
                self._blocks[(bx, by)] = []                     # décrit, même vide (« rien ici » se transmet aussi)
                n = int((~self._unknown[bx * B:(bx + 1) * B, by * B:(by + 1) * B]).sum())
                self._bmeta[(bx, by)] = (n, self.me)             # cases connues sur lesquelles repose la description
                self._to_pub.add((bx, by))
        keep = []
        for (ix, iy, dd, kind, o1, o2) in crit:
            o1, o2 = tuple(np.asarray(o1) + off), tuple(np.asarray(o2) + off)
            if in_core(o1, o2):
                keep.append(dict(kind=kind, o1=o1, o2=o2))
        for o1, o2 in tips:
            if in_core(o1, o2):
                keep.append(dict(kind="bout", o1=o1, o2=o2))
        for cd in keep:
            m = ((np.asarray(cd["o1"], float) + np.asarray(cd["o2"], float)) / 2 + 0.5) / f - 0.5
            self._blocks.setdefault((int(m[0]) // B, int(m[1]) // B), []).append(cd)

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

    # ------------------------------------------------------------------ zones
    def _zone_clusters(self, kind):
        out = []
        for mid, din in self._events[kind]:
            for c in out:
                if np.hypot(*(c[0] / c[2] - mid)) < self.p.sem_zone_merge:
                    c[0] += mid
                    c[1] += din
                    c[2] += 1
                    break
            else:
                out.append([mid.copy(), din.copy(), 1])
        return [(c[0] / c[2], c[1] / max(np.linalg.norm(c[1]), 1e-6)) for c in out]

    # ------------------------------------------------------------------ identifiants
    def _inherit_regions(self, lab, real, origin):
        n = len(real)
        ids = np.full(n, -1, np.int64)
        if self.rid is not None and self.rid.shape == lab.shape and np.allclose(self.origin, origin):
            ls, rs = lab[::2, ::2], self.rid[::2, ::2]          # une case sur quatre suffit pour le vote
            m = real[ls] & (rs >= 0)
            a = ls[m].astype(np.int64)
            b = rs[m].astype(np.int64)
            if len(a):
                keys, cnt = np.unique(a * (int(b.max()) + 1) + b, return_counts=True)
                na, ob = keys // (int(b.max()) + 1), keys % (int(b.max()) + 1)
                taken = set()
                for j in np.argsort(-cnt):
                    if ids[na[j]] < 0 and ob[j] not in taken:
                        ids[na[j]] = ob[j]
                        taken.add(int(ob[j]))
        for a in np.nonzero(real & (ids < 0))[0]:
            ids[a] = self._next_rid
            self._next_rid += 1
        return ids

    def _inherit_passages(self, passages):
        """Identifiant d'un passage : celui de l'ancien passage le plus proche (moins de 15 px), sinon tiré de sa
        position (clé de 15 px) : deux drones qui voient la même porte lui donnent le même identifiant. Un passage
        reçu garde le sien."""
        old = list(self.passages)
        taken = {ps.id for ps in passages if ps.id >= 0}
        for ps in sorted(passages, key=lambda q: q.width):
            if ps.id >= 0:
                continue
            best, bd = None, 15.0
            for q in old:
                if q.id in taken or q.kind != ps.kind and "zone" in (q.kind, ps.kind):
                    continue
                d = float(np.hypot(*(q.pos - ps.pos)))
                if d < bd:
                    best, bd = q, d
            if best is not None:
                ps.id = best.id
                taken.add(best.id)
            else:
                ps.id = _pos_key(ps.pos)
                while ps.id in taken:
                    ps.id += 1
                taken.add(ps.id)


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
