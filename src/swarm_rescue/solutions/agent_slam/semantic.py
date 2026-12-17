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
from .gridmap import COV_BODY
from .semantic_comm import SemanticComm, ZCELL, ZONE_KINDS, block_rank
from .semantic_regions import RegionShare
from .semantic_cuts import Cuts, _cut_len, _pos_key, _seg_dist, _side_label, _virtual_cut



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
    known: float = 0.0                 # cases 6 px de libre vues : « le plus renseigné gagne » à la fusion (semantic_regions.py)


class SemanticMap(SemanticComm, Cuts, RegionShare):
    def __init__(self, params: Params, me: int = 0, origin=None):
        self.p = params
        self.me = me
        self.passages: List[Passage] = []
        self.regions: Dict[int, Region] = {}
        self.rid: Optional[np.ndarray] = None        # identifiant de région par case (-1 : mur / rien)
        self.origin = None if origin is None else np.asarray(origin, float).copy()   # coin de la grille (dès t = 0)
        self.zone_gates = None                       # crochet : kind -> [(x, y, ux, uy)] (zones.known) ; None : les miens
        self.D: Optional[np.ndarray] = None          # distance au mur (px)
        self._next_rid = 0
        self._next_pid = 0
        self._events: Dict[str, list] = {k: [] for k in ZONE_KINDS}   # (milieu, direction vers l'intérieur)
        self._zcell: Dict[str, set] = {k: set() for k in ZONE_KINDS}  # cellules ZCELL sans signal (miennes + reçues)
        self.cov = None                              # crochet : () -> couche couverture 6 px (Slam.cov_cls, grille de rid)
        self.res = params.res * params.sem_pool                       # px par case de `rid`
        self.tsec: Dict[str, float] = {}
        self.stats: Dict[str, int] = {}
        self._state = None                                     # état par case f au dernier calcul (changements)
        self._blocks: Dict[tuple, list] = {}
        self._received: set = set()
        self.t_update = -10 ** 9
        # com (étape 4c.4) : par bloc, (open_t, cases connues, auteur, version) de la description gardée (ordre total
        # block_rank, appliqué pareil à la réception et au recalcul local) ; blocs décrits par moi à publier ; mes
        # propres bords de zone et cellules « sans signal » (par bloc publié ; les reçues vont seulement dans _zcell)
        self._bmeta: Dict[tuple, tuple] = {}
        self._open_t: Dict[tuple, int] = {}          # bloc -> pas de la dernière ouverture (mur disparu) connue
        self._force: set = set()                     # blocs à redécrire au prochain calcul (ouverture)
        self._ver = 0                                # compteur de mes descriptions
        self._to_pub: set = set()
        self._own_ev: Dict[str, list] = {k: [] for k in ZONE_KINDS}
        self._own_zc: Dict[str, dict] = {k: {} for k in ZONE_KINDS}   # bloc -> {cellule}
        self._zc_dirty: Dict[str, set] = {k: set() for k in ZONE_KINDS}
        self._zc_pub_t = -10 ** 9
        self._share_init()                           # régions partagées et fusionnées, graphe (semantic_regions.py)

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
            if f == 2:
                mo = Lb[:w * 2, :h * 2] > p.lo_occ
                o = mo[0::2, 0::2] | mo[1::2, 0::2] | mo[0::2, 1::2] | mo[1::2, 1::2]
                mu = np.abs(Lb[:w * 2, :h * 2]) < 0.05
                u = mu[0::2, 0::2] & mu[1::2, 0::2] & mu[0::2, 1::2] & mu[1::2, 1::2]
            else:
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
        for key in self._force:                               # ouverture : redécrit même si reçu (plus récent)
            if 0 <= key[0] < nbx and 0 <= key[1] < nby:
                db[key] = True
                recv[key] = False
        self._force = set()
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
                self._window(L, core, win, describe, cand=db)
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
                                                  bool(unk[a] > 5), known=float(known_free[a]))
        body = self._body_zcells(rid, origin, r)          # région -> nombre de cellules ZCELL traversées (COV_BODY)
        for zk in ZONE_KINDS:
            n_in: Dict[int, int] = {}
            for gx, gy in self._zcell[zk]:
                c = (int(((gx + 0.5) * ZCELL - origin[0]) // r), int(((gy + 0.5) * ZCELL - origin[1]) // r))
                if 0 <= c[0] < rid.shape[0] and 0 <= c[1] < rid.shape[1] and rid[c[0], c[1]] >= 0:
                    k = int(rid[c[0], c[1]])
                    n_in[k] = n_in.get(k, 0) + 1
            for k, ni in n_in.items():                    # hors zone : traversé moins dans la zone (sans plancher < 0)
                if ni >= 2 and ni > max(body.get(k, 0) - ni, 0) and k in regions:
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
        t0 = self._lap("description", t0)
        self._after_update(t)
        self._lap("fusion", t0)

    def _window(self, L, core, win, describe=True, cand=None):
        """Refait squelette, points critiques et bouts de mur dans la fenêtre `win` (cases f) ; garde le résultat
        dans `core` (la marge sert seulement à voir assez loin autour). Description des blocs : seuls sont redécrits
        les blocs candidats (`cand` : changés, non dilatés ; ou décrits par moi / pas encore décrits) dont ma nouvelle
        description bat la gardée dans l'ordre block_rank (une description reçue plus renseignée reste)."""
        p, f, r = self.p, self.p.sem_pool, self.p.res * self.p.sem_pool
        x0, x1, y0, y1 = win
        L3 = L[x0 * f:x1 * f, y0 * f:y1 * f]
        occ3 = cv2.morphologyEx((L3 > p.lo_occ).astype(np.uint8), cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
        unk3 = np.abs(L3) < 0.05
        w, h = x1 - x0, y1 - y0
        occ = occ3[:w * f, :h * f].reshape(w, f, h, f).max(axis=(1, 3))
        unknown = unk3[:w * f, :h * f].reshape(w, f, h, f).all(axis=(1, 3)) & (occ == 0)
        free = occ == 0
        # sans aucun mur dans la fenêtre, OpenCV rend une distance énorme : bornée (sinon inf x r, largeurs infinies)
        D = np.minimum(cv2.distanceTransform(free.astype(np.uint8), cv2.DIST_L2, 5), float(w + h)) * r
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
        mine = set()                                            # blocs que je redécris
        for bx in range(cx0 // B, -(-cx1 // B)):
            for by in range(cy0 // B, -(-cy1 // B)):
                key = (bx, by)
                cur = self._bmeta.get(key)
                if cand is not None and cur is not None and cur[2] != self.me and not (
                        0 <= bx < cand.shape[0] and 0 <= by < cand.shape[1] and cand[bx, by]):
                    continue                                    # reçu, voisin seulement (dilatation) : gardé
                n = int((~self._unknown[bx * B:(bx + 1) * B, by * B:(by + 1) * B]).sum())
                if cur is not None and cur[2] == self.me:
                    n = max(n, cur[1])                          # ce que j'ai vu ne s'oublie pas (ordre stable)
                meta = (self._open_t.get(key, 0), n, self.me, self._ver + 1)
                if cur is not None and block_rank(meta) < block_rank(cur):
                    continue                                    # la gardée est plus récente ou plus renseignée
                self._ver += 1
                self._blocks[key] = []                          # décrit, même vide (« rien ici » se transmet aussi)
                self._bmeta[key] = meta                         # cases connues sur lesquelles repose la description
                self._to_pub.add(key)
                mine.add(key)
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
            key = (int(m[0]) // B, int(m[1]) // B)
            if key in mine:
                self._blocks[key].append(cd)

    def note_opening(self, t: int, pos, r: float = 60.0) -> None:
        """Un mur a disparu au pas t vers `pos` (monde) : les blocs à moins de r px prennent open_t = t et seront
        redécrits (une description d'avant l'ouverture perd contre toute description d'après, block_rank)."""
        if self.origin is None:
            return
        B = self.p.sem_block_cells
        side = self.res * B
        q = (np.asarray(pos, float)[:2] - self.origin) / side
        for bx in range(int(math.floor(q[0] - r / side)), int(math.floor(q[0] + r / side)) + 1):
            for by in range(int(math.floor(q[1] - r / side)), int(math.floor(q[1] + r / side)) + 1):
                if bx < 0 or by < 0:
                    continue
                dx = max(bx - q[0], 0.0, q[0] - (bx + 1)) * side
                dy = max(by - q[1], 0.0, q[1] - (by + 1)) * side
                if math.hypot(dx, dy) > r:
                    continue
                if int(t) > self._open_t.get((bx, by), -1):
                    self._open_t[(bx, by)] = int(t)
                    self._force.add((bx, by))

    # ------------------------------------------------------------------ identifiants
    def _body_zcells(self, rid, origin, r) -> Dict[int, int]:
        """Par région, cellules ZCELL où un corps de drone est passé (cov_cls == COV_BODY, mien ou reçu) : le
        « traversé » d'où se déduit le « hors zone » (n_out = n_body - n_in). Sans crochet (bancs) : rien."""
        cov = self.cov() if self.cov is not None else None
        if cov is None or cov.shape != rid.shape:
            return {}
        ix, iy = np.nonzero((cov == COV_BODY) & (rid >= 0))
        if not len(ix):
            return {}
        gx = np.floor((origin[0] + (ix + 0.5) * r) / ZCELL).astype(np.int64)
        gy = np.floor((origin[1] + (iy + 0.5) * r) / ZCELL).astype(np.int64)
        u = np.unique(np.stack((rid[ix, iy].astype(np.int64), gx, gy), 1), axis=0)
        ks, n = np.unique(u[:, 0], return_counts=True)
        return {int(k): int(c) for k, c in zip(ks, n)}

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
