"""Com de l'étage carte côté SLAM (mixin de Slam, slam.py ; README § 10) : sous-cartes publiées et reçues, décalage par
drone (recalage croisé, coupé), pose corrigée sur la carte des autres sans GPS (cross_link)."""
from __future__ import annotations

import math

import cv2
import numpy as np

from .gridmap import _used_box
from .posegraph import compose, inverse, wrap
from .scanmatch import search


def _payload_size(q) -> int:
    return int(q.nbytes) if isinstance(q, np.ndarray) else len(q)


def _decode_crop(q, scale: float, box=None) -> np.ndarray:
    if isinstance(q, np.ndarray):
        if q.dtype == np.float32 and scale == 1.0:
            return q
        return q.astype(np.float32) * np.float32(scale)
    b = box
    arr = np.frombuffer(q, np.int8).reshape(b[1] - b[0], b[3] - b[2])
    return arr.astype(np.float32) * np.float32(scale)


class SlamComm:
    # ------------------------------------------------------------------ com (étape 4c)
    def _correction(self, s):
        a = getattr(s, "node", None)
        if not self.p.use_graph or a is None:
            return np.zeros(3)
        G = self.graph
        return compose(G.nodes[a].x, inverse(G.nodes[a].local))

    def comm_out(self, t: int, neighbors: bool = False) -> list:
        """Ce que ce drone publie [(flux, clé, données, octets)] :
          - chaque sous-carte finie non redondante, une fois (crop serré read-only partagé par référence) ;
          - si un voisin est à portée (`neighbors`), les sous-cartes EN COURS dès qu'elles ont changé et apportent
            de la nouveauté (ou déjà publiées), au plus tous les `comm_active_period` pas ;
          - les corrections qui ont bougé, tous les `comm_pose_period` pas."""
        self._drain_finished(t)
        p, out = self.p, []
        active_ok = neighbors and t - self._last_active_pub >= p.comm_active_period
        if active_ok:
            self._last_active_pub = t
        cands = list(self._fin_unpub)
        self._fin_unpub.clear()
        if active_ok:
            cands.extend(self.submaps.active)
        for s in cands:
            v = self._pub_ver.get(s.id)
            if v == ("fin",) or (not s.finished and (not active_ok or v == s.grid.version)):
                continue
            if not s.finished and s.id not in self._pub and not self._has_novelty(s, t, record=True):
                self._pub_ver[s.id] = s.grid.version
                continue
            self._pub_ver[s.id] = ("fin",) if s.finished else s.grid.version
            lc = s.grid.L_crop()
            if lc is None:
                continue
            box, q, scale = lc
            C = self._correction(s)
            cov = s.grid.cov_crop()                          # (cbox 6 px, uint8 read-only) ou None
            data = (tuple(float(v) for v in s.grid.origin), box, q, tuple(float(v) for v in C), t, cov, float(scale),
                    float(getattr(s, "pos_var", math.inf)))
            nbytes = int(q.nbytes) + (int(cov[1].nbytes) + 16 if cov is not None else 0) + 40
            out.append(("carte", ("sub", s.id), data, nbytes))
            self._pub[s.id] = C
        if t - self._last_pose_pub >= p.comm_pose_period:
            self._last_pose_pub = t
            all_s = self.submaps.all
            for sid, old in self._pub.items():
                s = all_s[sid]
                C = self._correction(s)
                if math.hypot(C[0] - old[0], C[1] - old[1]) > p.comm_pose_px or \
                        abs(wrap(C[2] - old[2])) > math.radians(p.comm_pose_deg):
                    out.append(("petit", ("pose", s.id), tuple(float(v) for v in C) + (t,), 20))
                    self._pub[sid] = C
        return out

    def comm_in(self, it) -> None:
        """Donnée reçue (net.Item) : sous-carte ou correction d'un autre drone."""
        k = (it.origin, it.key[1])
        self.remote_rev += 1
        # La correction C d'une sous-carte arrive de deux flux (« carte » avec la sous-carte, « petit » seule) : on garde
        # la plus récente d'après le pas où son propriétaire l'a publiée (C_t). Les révisions ne se comparent pas d'un
        # flux à l'autre (un compteur par flux dans net.py) : les comparer faisait ignorer des corrections pour de bon.
        # scan_t (pas de publication de la sous-carte, donc de ses scans) est gardé à part de C_t : une simple
        # correction (« pose ») ne rajeunit pas la couverture (cov_t) de cette sous-carte.
        if it.key[0] == "sub":
            origin, box, z, C, tc, *rest = it.data
            cov = rest[0] if rest else None
            scale = float(rest[1]) if len(rest) >= 2 else (self.p.comm_q if isinstance(z, (bytes, bytearray)) else 0.1)
            if isinstance(cov, (bytes, bytearray)):              # ancien format : octets seuls, boîte = box // 2
                cov = ((box[0] // 2, (box[1] + 1) // 2, box[2] // 2, (box[3] + 1) // 2), cov)
            pos_var = float(rest[2]) if len(rest) >= 3 else math.inf
            r = self.remote.get(k)
            C_t = tc
            if r is not None and r.get("C_t", -1) > tc:         # correction reçue plus récente que cette sous-carte
                C, C_t = r["C"], r["C_t"]
            self.remote[k] = dict(origin=np.array(origin), box=tuple(box), q=z, scale=scale, C=np.asarray(C, float),
                                  C_t=C_t, scan_t=tc, cov_q=cov, pos_var=pos_var)
            self._remote_dirty.add(k)
            x = self.xreg.get(k)
            if self.p.xreg_per_step and (x is None or not x["ok"]) and k not in self._xq:
                self._xq.append(k)
        elif it.key[0] == "pose":
            r = self.remote.setdefault(k, dict(origin=None, box=None, q=None, scale=0.1, C=None, C_t=-1, scan_t=-1,
                                               cov_q=None))
            if it.data[3] >= r["C_t"]:
                r["C"], r["C_t"] = np.array(it.data[:3], float), it.data[3]
                self._remote_dirty.add(k)

    # ------------------------------------------------------------------ décalage par drone (étape 4c.3)
    def _index_offsets(self) -> None:
        """Décalage mesuré de chaque sous-carte recalée : (son repère local -> mon global) ∘ inverse(sa correction).
        Rangé par origine et par sid, pour les sous-cartes du même drone qui ne recouvrent rien chez moi."""
        if not self.xreg:                                    # aucun recalage croisé : rien à ranger
            self._xoff = {}
            self._off_cache = {}
            return
        by = {}
        for k, x in self.xreg.items():
            r = self.remote.get(k)
            if not x["ok"] or r is None or r["C"] is None:
                continue
            off = compose(compose(self._correction(self.submaps.all[x["mine"]]), x["z"]), inverse(r["C"]))
            by.setdefault(k[0], []).append((k[1], off))
        self._xoff = {}
        for o, lst in by.items():
            lst.sort(key=lambda e: e[0])
            self._xoff[o] = ([e[0] for e in lst], [e[1] for e in lst])
        self._off_cache = {}

    def remote_placement(self, k):
        """(C, poids) d'une sous-carte reçue ; C = son repère local -> mon repère global.
          - recalée sur une des miennes : posée sur elle (elle suit mes propres corrections) ;
          - sinon : sa correction, plus le décalage de ses voisines recalées du même drone (interpolé entre la
            précédente et la suivante ; d'un seul côté, celui de la plus proche ; poids réduit si elle est loin) ;
          - aucune recalée chez ce drone : sa correction seule, poids réduit (`xreg_w_raw`)."""
        p, r = self.p, self.remote[k]
        x = self.xreg.get(k)
        if x is not None and x["ok"]:
            return compose(self._correction(self.submaps.all[x["mine"]]), x["z"]), p.comm_w
        e = self._xoff.get(k[0])
        if e is None:
            return r["C"], p.comm_w * p.xreg_w_raw
        sids, offs = e
        i = int(np.searchsorted(sids, k[1]))
        if i == 0 or i == len(sids):
            j = 0 if i == 0 else len(sids) - 1
            far = abs(sids[j] - k[1]) > p.xreg_far
            return compose(offs[j], r["C"]), p.comm_w * (p.xreg_w_raw if far else 1.0)
        a, b = sids[i - 1], sids[i]
        u = (k[1] - a) / max(b - a, 1)
        oa, ob = offs[i - 1], offs[i]
        off = np.array((oa[0] + u * (ob[0] - oa[0]), oa[1] + u * (ob[1] - oa[1]), oa[2] + u * wrap(ob[2] - oa[2])))
        return compose(off, r["C"]), p.comm_w

    def to_mine(self, origin, xy) -> np.ndarray:
        """LA conversion de toute position reçue d'un autre drone (balise, mémoire partagée, sémantique, cerveau) : son
        repère global -> le mien, par le décalage de sa sous-carte la plus proche (offset_at). Sans sous-carte reçue
        de lui : inchangée."""
        x, y = float(xy[0]), float(xy[1])
        if not self.xreg:                                    # sans recalage croisé, le décalage est nul : identité
            return np.array((x, y))
        T = self.offset_at(origin, (x, y))
        c, s = math.cos(T[2]), math.sin(T[2])
        return np.array((T[0] + c * x - s * y, T[1] + s * x + c * y))

    def dir_to_mine(self, origin, v, at) -> np.ndarray:
        """Direction ou vitesse reçue (repère de `origin`, mesurée près de `at`) -> mon repère : tournée seulement."""
        if not self.xreg:
            return np.array((float(v[0]), float(v[1])))
        a = self.offset_at(origin, (float(at[0]), float(at[1])))[2]
        c, s = math.cos(a), math.sin(a)
        return np.array((c * v[0] - s * v[1], s * v[0] + c * v[1]))

    def offset_at(self, origin, pos):
        """Décalage (x, y, cap) du drone `origin` près de pos (son repère global -> le mien) : celui de sa sous-carte
        reçue la plus proche. Sert aux données de l'étage carte qui ne sont pas des sous-cartes (blocs, zones).
        Sans aucun recalage croisé (xreg vide, cas par défaut xreg_per_step = 0), le décalage est nul pour tous :
        remote_placement rend sa propre correction, compose(C, C⁻¹) = identité."""
        if not self.xreg:
            return np.zeros(3)
        if getattr(self, "_oc_n", -1) != self.remote_rev:    # centres des sous-cartes reçues, par origine
            self._oc_n = self.remote_rev
            self._off_cache = {}
            tmp = {}
            res = self.p.res
            for k, r in self.remote.items():
                C = r["C"]
                b = r["box"]
                if C is None or b is None:
                    continue
                lx = float(r["origin"][0]) + 0.5 * res * (b[0] + b[1])
                ly = float(r["origin"][1]) + 0.5 * res * (b[2] + b[3])
                c, s = math.cos(float(C[2])), math.sin(float(C[2]))
                gx, gy = float(C[0]) + c * lx - s * ly, float(C[1]) + s * lx + c * ly
                o = k[0]
                if o not in tmp:
                    tmp[o] = []
                tmp[o].append((k, gx, gy))
            self._oc = tmp
        lst = self._oc.get(origin)
        if not lst:
            return np.zeros(3)
        if len(lst) == 1:
            best = lst[0][0]
        else:
            px, py = float(pos[0]), float(pos[1])
            best = lst[0][0]
            bd = (lst[0][1] - px) ** 2 + (lst[0][2] - py) ** 2
            for k, gx, gy in lst[1:]:
                d = (gx - px) ** 2 + (gy - py) ** 2
                if d < bd:
                    bd, best = d, k
        cache = getattr(self, "_off_cache", None)
        if cache is None:
            cache = self._off_cache = {}
        off = cache.get(best)
        if off is None:
            C, _ = self.remote_placement(best)
            off = cache[best] = compose(C, inverse(self.remote[best]["C"]))
        return off

    def cross_register(self, n_max: int = 1) -> int:
        """Recale au plus `n_max` sous-cartes reçues en attente sur celle des miennes qui les recouvre le plus.
        Comme une fermeture de boucle : recherche par grille autour de la pose donnée par sa correction (et le décalage
        déjà connu de ce drone), puis Gauss-Newton. Mesure z = son repère local dans mon repère local.
        Sans recouvrement, elle reste à recaler : réessayée quand elle ou ma carte a grandi."""
        done, tried, keep = 0, 0, []
        if self._xq:
            self._index_offsets()
        while self._xq and done < n_max and tried < 8 * n_max:
            k = self._xq.pop(0)
            tried += 1
            r = self.remote.get(k)
            if r is None or r["q"] is None or r["C"] is None:
                continue
            x = self.xreg.get(k)
            if x is not None and x["ok"]:
                continue
            nq = _payload_size(r["q"])
            if x is not None and nq < 1.3 * x["nq"] and not self._near_new(x):
                keep.append(k)                               # rien de neuf près d'elle depuis l'échec
                continue
            res = self._xreg_one(k, r)
            done += 1
            self.stats["xreg_try"] = self.stats.get("xreg_try", 0) + 1
            if res is None:
                self.xreg[k] = dict(ok=False, nq=nq, n_own=len(self.submaps.all), c=self._xc)
                keep.append(k)
                continue
            self.xreg[k] = dict(ok=True, mine=res[0], z=res[1], score=res[2], T0=res[3])
            self._xreg_mines.add(res[0])
            self._xreg_rev += 1
            self.stats["xreg_ok"] = self.stats.get("xreg_ok", 0) + 1
        self._xq += keep
        return done

    def _near_new(self, x) -> bool:
        """Une de mes sous-cartes créées depuis l'échec est-elle près de la sienne ?"""
        if x["c"] is None:
            return False
        for s in self.submaps.all[x["n_own"]:]:
            if getattr(s, "node", None) is None:
                continue
            a = compose(self._correction(s), s.anchor)
            if math.hypot(a[0] - x["c"][0], a[1] - x["c"][1]) < self.p.submap_half:
                return True
        return False

    def _xreg_one(self, k, r):
        p = self.p
        self._xc = None
        L = self._remote_L(r)
        b = r["box"]
        wall = np.argwhere(L[b[0]:, b[2]:] > p.lo_occ) + np.array((b[0], b[2]))
        if len(wall) < p.xreg_min_pts:
            self.stats["xw_peu_murs"] = self.stats.get("xw_peu_murs", 0) + 1; return None
        pts = r["origin"] + (wall + 0.5) * p.res             # ses murs, dans son repère local
        G0, _ = self.remote_placement(k)                     # son repère local -> mon global, avant recalage
        c = self._xc = _apply(G0, pts.mean(0, keepdims=True))[0]
        sub = pts[:: max(1, len(pts) // 60)]
        best = None
        for s in self.submaps.all:   # la mienne qui recouvre le plus de ses murs
            if getattr(s, "node", None) is None or s.n_scans < 3:
                continue
            Cm = self._correction(s)
            a = compose(Cm, s.anchor)
            if math.hypot(a[0] - c[0], a[1] - c[1]) > p.submap_half:
                continue
            T = compose(inverse(Cm), G0)
            n = int(_on(s.grid, _apply(T, sub), s.grid.hits > 0).sum())
            if best is None or n > best[0]:
                best = (n, s, T)
        if best is None or best[0] < p.xreg_min_overlap * len(sub):
            self.stats["xw_recouvre"] = self.stats.get("xw_recouvre", 0) + 1; return None
        _, s, T = best
        use = pts[_on(s.grid, _apply(T, pts), np.abs(s.grid.L) > 0.5)]   # ses murs qui tombent sur du connu chez moi
        if len(use) < p.xreg_min_pts:
            self.stats["xw_peu_connu"] = self.stats.get("xw_peu_connu", 0) + 1; return None
        if len(use) > p.xreg_max_pts:
            use = use[np.linspace(0, len(use) - 1, p.xreg_max_pts).astype(int)]
        # sous-carte en cours : champ du cache tel quel (le rafraîchir ici changerait mon propre recalage de scan)
        lv = self._get_field(s) if s.finished else s.field.levels
        if lv is None:
            return None
        res = search(lv, s.field.origin if not s.finished else s.grid.origin, p.res, use, T, p, win_xy=p.xreg_xy,
                     win_th=p.xreg_th)
        if res is None:
            self.stats["xw_echec"] = self.stats.get("xw_echec", 0) + 1; return None
        z, R, score = res
        ev = np.sqrt(np.linalg.eigvalsh(R[:2, :2]))
        self.stats.setdefault("xw_log", []).append((len(use), score, ev[0], ev[1], math.degrees(math.sqrt(R[2, 2]))))
        if score < p.xreg_min_score:
            self.stats["xw_score"] = self.stats.get("xw_score", 0) + 1; return None
        m = _apply(z, use.mean(0, keepdims=True))[0] - _apply(T, use.mean(0, keepdims=True))[0]
        if math.hypot(m[0], m[1]) > p.xreg_gate:              # saut trop grand : motif répété, pas un décalage
            self.stats["xw_saut"] = self.stats.get("xw_saut", 0) + 1; return None
        if ev[1] > p.xreg_max_sig:
            self.stats["xw_ambigu"] = self.stats.get("xw_ambigu", 0) + 1; return None
        return s.id, z, score, T

    # ------------------------------------------------------------------ recalage sur les autres drones, sans GPS
    def cross_link(self, t: int) -> bool:
        """Sans GPS : recale la sous-carte d'un drone mieux placé que moi sur ma sous-carte de référence, au plus une
        tous les `xd_period` pas. Le lien donne où devrait être mon nœud d'ancrage d'après lui : facteur de position
        absolue dans mon graphe, qui corrige ma pose à la prochaine optimisation."""
        p = self.p
        if not (p.xd_on and p.use_graph and self.remote) or self.pos_var <= 1.25 * p.pos_var_gps or \
                t - getattr(self, "_xd_t", -10 ** 9) < p.xd_period:
            return False
        s = self.submaps.reference()
        if s is None or getattr(s, "node", None) is None or s.n_scans < 5:
            return False
        self._xd_t = t
        done = self._xd_done.setdefault(s.id, {})
        if sum(v is None for v in done.values()) >= p.xd_max_links:
            return False
        k = self._link_candidate(s, done, t)
        if k is None:
            return False
        done[k] = t
        self.stats["xd_try"] = self.stats.get("xd_try", 0) + 1
        r = self.remote[k]
        win = min(max(2.5 * math.sqrt(self.pos_var + r["pos_var"]), p.xd_win[0]), p.xd_win[1])
        res = self._register_remote(r, s, win)
        if res is None:
            return False
        z, R, m = res
        a = self.graph.nodes[s.node]
        tgt = self._link_target(k, z, s.node)
        if math.hypot(tgt[0] - a.x[0], tgt[1] - a.x[1]) > win + 5.0:
            return False
        # R vaut au centre m des murs comparés (repère de ma sous-carte) : ramené à mon nœud, dans le repère global
        rot = tgt[2] - a.local[2]
        c, sn = math.cos(rot), math.sin(rot)
        J = np.eye(3)
        J[:2, :2] = ((c, -sn), (sn, c))
        lx, ly = a.local[0] - m[0], a.local[1] - m[1]
        J[:2, 2] = J[:2, :2] @ (-ly, lx)
        sth = math.radians(1.0 + 0.15 * max(math.sqrt(r["pos_var"]) - math.sqrt(p.pos_var_gps), 0.0))
        C = J @ R @ J.T + np.diag((r["pos_var"], r["pos_var"], sth ** 2))
        info = np.linalg.inv(C)
        self.graph.priors.append([s.node, tgt, info])
        self._links.append((len(self.graph.priors) - 1, k, z, s.node))
        done[k] = None
        self.pos_var = 1.0 / (1.0 / self.pos_var + 0.5 * float(info[0, 0] + info[1, 1]))
        self.stats["xd_ok"] = self.stats.get("xd_ok", 0) + 1
        return True

    def _link_candidate(self, s, done, t):
        """Clé de la sous-carte reçue à recaler sur s : proche, et d'un drone nettement mieux placé que moi."""
        p = self.p
        a = compose(self._correction(s), s.anchor)
        best, bs = None, math.inf
        for k, r in self.remote.items():
            if r["q"] is None or r["C"] is None or r["pos_var"] > p.xd_better * self.pos_var:
                continue
            if k in done and (done[k] is None or t - done[k] < p.xd_retry):
                continue
            b = r["box"]
            c = _apply(r["C"], (r["origin"] + 0.5 * p.res * np.array((b[0] + b[1], b[2] + b[3])))[None])[0]
            d = math.hypot(c[0] - a[0], c[1] - a[1])
            score = d / 50.0 + 0.5 * math.sqrt(r["pos_var"])
            if d < p.xd_radius and score < bs:
                best, bs = k, score
        return best

    def _register_remote(self, r, s, win):
        """Murs de la sous-carte reçue r recalés sur ma sous-carte s -> (z, R, m) ou None. z : son repère local -> le
        mien ; m : centre des murs comparés dans mon repère local ; R : covariance de z prise en ce point (prise à
        l'origine de son repère, une petite erreur de cap y deviendrait une grande erreur de position)."""
        p = self.p
        b = r["box"]
        L = self._remote_L(r)
        wall = np.argwhere(L[b[0]:b[1], b[2]:b[3]] > p.lo_occ) + np.array((b[0], b[2]))
        lv = self._get_field(s) if s.finished else s.field.levels
        # connu, élargi d'une case : un mur n'en fait qu'une, et un pixel d'écart l'en sortirait
        known = (np.abs(s.grid.L) > 0.5).astype(np.uint8)
        near = near_known(s.grid)
        known = cv2.dilate(known, np.ones((3, 3), np.uint8)) > 0
        cells = np.argwhere(known)
        if len(wall) < p.xd_min_pts or lv is None or not len(cells):
            return None
        pts = r["origin"] + (wall + 0.5) * p.res
        T = compose(inverse(self._correction(s)), r["C"])
        q = _apply(T, pts)
        lo, hi = (s.grid.origin + c * p.res for c in (cells.min(0), cells.max(0) + 1))
        use = pts[((q > lo - win) & (q < hi + win)).all(1)]  # murs qui peuvent tomber sur ma sous-carte
        for w, th in ((win, math.radians(6.0)), (9.0, math.radians(2.0))):   # puis seulement ceux qui y tombent
            if len(use) < p.xd_min_pts:
                return None
            if len(use) > p.xreg_max_pts:
                use = use[np.linspace(0, len(use) - 1, p.xreg_max_pts).astype(int)]
            c = np.array((*use.mean(0), 0.0))
            res = search(lv, s.grid.origin, p.res, use - c[:2], compose(T, c), p, win_xy=w, win_th=th)
            if res is None:
                return None
            zc, R, score = res
            T = compose(zc, -c)
            use = pts[_on(s.grid, _apply(T, pts), known)]
        if score < p.xd_min_score or len(use) < p.xd_min_pts:
            return None
        q = _apply(T, pts)
        q = q[_on(s.grid, q, near)]
        if len(q) > p.xreg_max_pts:
            q = q[np.linspace(0, len(q) - 1, p.xreg_max_pts).astype(int)]
        R = R.copy()
        R[:2, :2] += self._slide_cov(lv[1][..., 0], near, s.grid.origin, q, win)
        return T, R, zc[:2]

    def _slide_cov(self, M, known, origin, q, win) -> np.ndarray:
        """Covariance (2, 2) des décalages qui collent presque aussi bien que la solution, quel que soit l'endroit :
        étroite quand les murs fixent la position, large dans la direction qu'ils ne fixent pas (l'axe d'un couloir,
        par exemple). La courbure du recalage (R) ne suffit pas : elle ne voit que le voisinage de la solution, et les
        bords irréguliers des murs la font croire précise."""
        p = self.p
        n = int(win // (2 * p.res))
        o = 2 * np.arange(-n, n + 1)
        u = np.floor((q - origin) / p.res).astype(int)
        I = u[:, 0] + o[:, None]
        Jv = u[:, 1] + o[:, None]
        inside = ((I >= 0) & (I < M.shape[0]))[:, None] & ((Jv >= 0) & (Jv < M.shape[1]))[None]
        I, Jv = np.clip(I, 0, M.shape[0] - 1)[:, None], np.clip(Jv, 0, M.shape[1] - 1)[None]
        K = known[I, Jv] & inside
        nk = K.sum(-1)
        S = (M[I, Jv] * K).sum(-1) / np.maximum(nk + p.xd_slide_unknown * (len(q) - nk), 1.0)
        w = np.exp(p.xd_slide_k * np.minimum(S - S[n, n], 0.0))
        w /= w.sum()
        d = o * float(p.res)
        xy = float(d @ w @ d)
        return np.array(((float((w.sum(1) * d * d).sum()), xy), (xy, float((w.sum(0) * d * d).sum()))))

    def _link_target(self, k, z, a):
        """Pose globale de mon nœud a d'après l'autre drone : C_r ∘ z⁻¹ ∘ local_a (C_r : sa correction actuelle)."""
        return compose(compose(self.remote[k]["C"], inverse(z)), self.graph.nodes[a].local)

    def _refresh_links(self) -> None:
        """Cibles des liens recalculées avec les corrections les plus récentes des autres drones."""
        for i, k, z, a in self._links:
            if self.remote.get(k, {}).get("C") is not None:
                self.graph.priors[i][1] = self._link_target(k, z, a)

    def _remote_crop(self, r):
        return _decode_crop(r["q"], r.get("scale", 0.1), r.get("box"))

    def _remote_cov(self, r):
        """Couche couverture reçue : (tableau read-only, cbox) ou (None, None)."""
        cov = r.get("cov_q")
        if cov is None:
            return None, None
        cbox, data = cov
        cb0, cb1, cb2, cb3 = cbox
        w, h = cb1 - cb0, cb3 - cb2
        if isinstance(data, np.ndarray):
            if data.shape != (w, h):
                return None, None
            return data, tuple(cbox)
        arr = np.frombuffer(data, np.uint8)
        if arr.size != w * h:
            return None, None
        return arr.reshape(w, h), tuple(cbox)

    def _remote_L(self, r):
        b = r["box"]
        L = np.zeros((b[1], b[3]), np.float32)             # sous-carte jusqu'à sa boîte (le reste n'est pas lu)
        L[b[0]:, b[2]:] = self._remote_crop(r)
        return L


def near_known(g) -> np.ndarray:
    """Cases connues de la grille g, élargies de 3 : un mur n'y fait qu'une case, et derrière lui c'est l'inconnu."""
    return cv2.dilate((np.abs(g.L) > 0.5).astype(np.uint8), np.ones((7, 7), np.uint8)) > 0


def _apply(T, pts):
    c, s = math.cos(T[2]), math.sin(T[2])
    return np.stack((T[0] + c * pts[:, 0] - s * pts[:, 1], T[1] + s * pts[:, 0] + c * pts[:, 1]), 1)


def _on(g, q, mask):
    """Pour chaque point q (repère de la grille g) : dans la grille et sur une case de `mask`."""
    u = np.floor((q - g.origin) / g.res).astype(int)
    ok = (u[:, 0] >= 0) & (u[:, 0] < g.shape[0]) & (u[:, 1] >= 0) & (u[:, 1] < g.shape[1])
    ok[ok] = mask[u[ok, 0], u[ok, 1]]
    return ok
