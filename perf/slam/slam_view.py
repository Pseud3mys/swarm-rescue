"""Écran de debug de l'essaim agent_slam : la vue de l'agent swarm (solutions/debug_view.py) branchée sur agent_slam.

Même fenêtre et même économie de dessin que pour swarm (SwarmDebugView.update : un seul morceau de dessin par pas, le
grand panneau une fois sur trois, les petits à tour de rôle, chacun titré du pas de sa mise à jour). Seul ce qui lit
l'état d'un drone change :
  - grand panneau « Essaim » : la carte la mieux renseignée case par case (tous drones), en rose les vrais murs que
    personne n'a encore posés ; routes large (magenta) et fine (gris) ; but (croix) ; pose estimée (anneau, couleur
    = état du cerveau) reliée à la vraie (trait rouge) ; corps réel ; liens radio tels que les drones les entendent
    (net.heard) ; blessés suivis (tous drones), vrais blessés (cercles noirs) ; centre de secours ; passages de la
    carte sémantique (carrés blancs, coupe en pointillés) ; zones : entrées sans radio / GPS (jaune), soupçons
    (orange), zones mortelles (cercles rouges : confirmée, orange : possible) ; zone de dépose (turquoise : cases d'où
    un rayon sémantique a touché le centre ; foncé : sa surface touchée) ;
  - un panneau par drone : SA carte (la sienne et les sous-cartes reçues), ses routes, son but, ses blessés.

Utilisé par perf/slam/swarm_bench.py --debug-video. Vérité terrain pour l'affichage seulement.
"""
from __future__ import annotations

import math
from collections import Counter

import numpy as np

from swarm_rescue.solutions.debug_view import SwarmDebugView, _Panel
from swarm_rescue.solutions.agent_slam.zones import RED_R
from swarm_rescue.solutions.swarm.gridmap import FREE_THR, OCC_THR, VIEW_CLIP

# état du cerveau (brain.state, sinon body.kind ; « aide » : pair.helping) -> (lettre, couleur, libellé)
ROLE = {
    "depart": ("0", (0, 170, 170), "départ : attend son tour, s'écarte des autres"),
    "explore": ("E", (30, 100, 235), "explore une frontière"),
    "home": ("R", (120, 80, 200), "retour : rentre se garer (fin de partie ou essaim fini)"),
    "wounded": ("B", (225, 30, 30), "va chercher un blessé"),
    "rescue": ("P", (245, 140, 0), "porte au centre"),
    "pose": ("D", (200, 120, 40), "pose un blessé (signe)"),
    "aide": ("A", (90, 190, 0), "aide un porteur (dès qu'il est choisi, puis pousse avec lui)"),
    "temoin": ("T", (200, 0, 160), "témoin d'une zone mortelle"),
    "idle": ("I", (160, 160, 160), "idle : reste sur place, sans mission"),
}
DEAD = (60, 60, 60)
COARSE = (200, 0, 200)
W_FREE, W_MOBILE, W_HELD, W_POSED = (230, 30, 30), (230, 0, 230), (245, 140, 0), (0, 150, 0)
RESCUE = (40, 90, 230)
KILL_FILL = (220, 0, 0, 110)          # zone mortelle diffusée (diffuse.py)
NOCOM_FILL = (235, 190, 0, 80)        # zone sans radio diffusée
DROP_FACE = (0, 130, 120)             # surface du centre touchée par un rayon sémantique (drop_zone.py)
DROP_FILL = (0, 190, 170, 90)         # cases d'où elle l'a été : zone de dépose
ZONE_RGB = {"KillZone": (150, 0, 0), "NoComZone": (0, 150, 220), "NoGpsZone": (110, 110, 110)}


def _index(L, lo_occ) -> np.ndarray:
    """Log-odds agent_slam -> index de la table de couleurs de swarm (0 libre .. VIEW_CLIP inconnu .. 2 VIEW_CLIP mur)."""
    kp = np.float32(OCC_THR / max(lo_occ, 1e-3))
    kn = np.float32(-FREE_THR / 0.5)
    v = np.where(L > 0, L * kp, L * kn)
    np.clip(v, -VIEW_CLIP, VIEW_CLIP, out=v)
    v += VIEW_CLIP
    return v.astype(np.uint8)


def _circles(discs, n=24):
    """Cercles (x, y, r) en un seul tracé (NaN entre deux)."""
    a = np.linspace(0, 2 * math.pi, n + 1)
    xs, ys = [], []
    for x, y, r in discs:
        xs += list(x + r * np.cos(a)) + [np.nan]
        ys += list(y + r * np.sin(a)) + [np.nan]
    return xs, ys


class SlamDebugView(SwarmDebugView):
    def __init__(self, period: int = 1, the_map=None, info=None):
        super().__init__(period)
        self.the_map = the_map
        self.info = info                 # () -> texte ajouté au titre du grand panneau
        self._G = {}                     # me -> (pas, carte rendue) : une seule fois par pas
        self._coarse = {}                # me -> (route fine, points de la route large)
        self._truth = None
        self.sensed = None               # Recorder : (vraies poses, vrais blessés) au moment des poses estimées

    def _true_pose(self, d) -> tuple:
        """(position, cap) vrais au même instant que la pose estimée (sinon l'écart affiché contient un pas de vitesse)."""
        now = (np.array(d.true_position(), float), float(d.true_angle()))
        return now if self.sensed is None else self.sensed[0].get(id(d), now)

    # ------------------------------------------------------------------ construction
    def _geometry(self, drones):
        G = drones[0]._brain.slam.render_map()
        W, H = G.L.shape
        return (float(G.origin[0]), float(G.origin[1]), W * G.res, H * G.res), (W, H)

    def _legend_html(self, drones) -> str:
        def dot(rgb, sym="&#9679;"):
            return f"<span style='color:rgb{tuple(rgb)}'>{sym}</span>"
        roles = " ".join(f"{dot(c)} <b>{l}</b> {txt}" for l, c, txt in ROLE.values())
        drone = (f"anneau = pose estimée, carré = vrai corps, trait rouge = erreur ; &#215; but ; "
                 f"{dot(COARSE, '&#8212;')} route large, {dot((60, 60, 60), '&#8212;')} route fine ; "
                 f"{dot((0, 170, 0), '&#8212;')} lien radio entendu")
        hurt = (f"<b>&#9675;</b> vrai blessé ; cru (mémoire partagée) : {dot(W_FREE)} libre, "
                f"{dot(W_MOBILE, '&#9660;')} mobile, {dot(W_HELD)} porté, {dot(W_POSED, '&#9632;')} posé (signe), "
                f"{dot((170, 170, 170))} perdu de vue ; {dot(RESCUE, '&#9632;')} centre de secours")
        carte = ("<span style='background:rgb(240,170,170)'>&nbsp;vrai mur que personne n'a posé&nbsp;</span> ; "
                 "&#9633; passage (coupe en pointillés) ; "
                 f"{dot((230, 190, 0))}&#8212; entrée sans radio / GPS ; {dot((160, 90, 0), '&#9644;')} ligne topologique d'entrée / sortie sans radio (borne la diffusion) ; {dot((255, 120, 0), '&#8212;')} soupçon ; "
                 "cercle rouge : zone mortelle (orange : possible) ; "
                 "<span style='background:rgb(240,150,150)'>&nbsp;zone mortelle diffusée&nbsp;</span> "
                 "<span style='background:rgb(245,225,140)'>&nbsp;zone sans radio diffusée&nbsp;</span> ; "
                 "<span style='background:rgb(150,225,215)'>&nbsp;zone de dépose&nbsp;</span> "
                 f"{dot(DROP_FACE, '&#9632;')} centre touché par le sémantique ; "
                 f"vraies zones en pointillés : {dot(ZONE_RGB['KillZone'], '&#9633;')} mortelle, "
                 f"{dot(ZONE_RGB['NoComZone'], '&#9633;')} sans radio, {dot(ZONE_RGB['NoGpsZone'], '&#9633;')} sans GPS")
        return f"{roles}<br>{drone} &nbsp;|&nbsp; {hurt}<br>{carte}"

    def _true_zones(self) -> list:
        """Vraies zones de la carte [(type, (gauche, bas, droite, haut))], repère des drones (perf/slam/bb.py)."""
        out = []
        try:
            from swarm_rescue.simulation.elements.sensor_disablers import DisablerZone
            for e in getattr(self.the_map.playground, "elements", []):
                if isinstance(e, DisablerZone):
                    bb = e._pm_shapes[0].bb if hasattr(e, "_pm_shapes") else e.pm_shapes[0].bb
                    out.append((type(e).__name__, (bb.left, bb.bottom, bb.right, bb.top)))
        except Exception:
            pass
        return out

    @staticmethod
    def _zone_rgba(kill, nocom, out=None) -> np.ndarray:
        img = np.zeros(kill.shape + (4,), np.uint8) if out is None else out
        img[...] = 0
        img[nocom] = NOCOM_FILL
        img[kill] = KILL_FILL
        return img

    def _build(self, drones) -> None:
        super()._build(drones)
        import pyqtgraph as pg
        from pyqtgraph.Qt import QtCore
        from PySide6.QtCore import QRectF
        for pnl in [self._big] + self._panels:
            big = pnl is self._big
            pnl.coarse = pg.PlotDataItem([], [], connect="finite", pen=pg.mkPen((*COARSE, 170), width=2 if big else 1))
            pnl.plot.addItem(pnl.coarse)
        # zones diffusées (diffuse.py), en cases 6 px : grand panneau = union des drones, petit = celles du drone
        b0 = drones[0]._brain
        pl = b0.nav.planner
        W6, H6 = pl._zone.shape
        zrect = QRectF(float(pl.origin[0]), float(pl.origin[1]), W6 * 6.0, H6 * 6.0)
        for pnl in [self._big] + self._panels:
            pnl.zimg = pg.ImageItem(np.zeros((W6, H6, 4), np.uint8), axisOrder="col-major")
            pnl.zimg.setRect(zrect)
            pnl.zimg.setZValue(4)
            pnl.plot.addItem(pnl.zimg)
            pnl.dimg = pg.ImageItem(np.zeros((W6, H6, 4), np.uint8), axisOrder="col-major")   # zone de dépose
            pnl.dimg.setRect(zrect)
            pnl.dimg.setZValue(5)
            pnl.plot.addItem(pnl.dimg)
        # vraies zones (vérité terrain, affichage seulement) : rectangles pointillés
        self._big.truez = []
        for kind, (l, b, r, t) in self._true_zones():
            col = ZONE_RGB.get(kind, (120, 120, 120))
            it = self._big.plot.plot([l, r, r, l, l], [b, b, t, t, b],
                                     pen=pg.mkPen(col, width=2, style=QtCore.Qt.PenStyle.DashLine))
            it.setZValue(6)
            self._big.truez.append(it)
        # lignes topologiques d'entrée / sortie sans radio (passages entree_radio) : ce qui borne la diffusion
        self._big.cutlines = self._big.plot.plot([], [], connect="pairs", pen=pg.mkPen((160, 90, 0), width=4))
        self._big.cutlines.setZValue(7)
        self._big.kills = self._big.plot.plot([], [], connect="finite", pen=pg.mkPen((220, 0, 0), width=2.5))
        self._big.maybe = self._big.plot.plot([], [], connect="finite",
                                              pen=pg.mkPen((255, 140, 0), width=2, style=QtCore.Qt.PenStyle.DashLine))

    def _header(self, drones) -> str:
        b = drones[0]._brain.brain
        return f"agent agent_slam, cerveau {getattr(b, 'name', None) or type(b).__name__}"

    # ------------------------------------------------------------------ lecture de l'état d'un drone
    @staticmethod
    def _state(d) -> str:
        b = d._brain
        if b.pair is not None and b.pair.helping is not None:      # aide d'un porteur (pair.py) : le cerveau dit encore
            return "aide"                                          # « idle » ou « home », même quand elle tient le blessé
        if b.hand.state in ("tenu", "porte", "depose", "pose"):    # blessé en main : la mission du corps (porte / pose)
            return b.kind
        return getattr(b.brain, "state", None) or b.kind

    def _role(self, d):
        if d.removed or d.is_dead:
            return "X", DEAD
        l, c, _ = ROLE.get(self._state(d), ("?", (120, 120, 120), ""))
        return l, c

    def _map(self, d, t):
        me = d._brain.me
        got = self._G.get(me)
        if got is None or got[0] != t:
            got = (t, d._brain.slam.render_map())
            self._G[me] = got
        return got[1]

    def _routes(self, d):
        """(route fine, route large) ; la large refaite seulement quand la fine change."""
        nav = d._brain.nav
        if nav.goal is None or nav.path is None:
            return None, None
        me = d._brain.me
        c = self._coarse.get(me)
        if c is None or c[0] is not nav.path:
            found = nav.planner.nearest_reachable(nav.goal, 90.0)
            cells = None if found is None else np.array(nav.planner.coarse_cells(found[1]))
            pts = None if cells is None or not len(cells) else nav.planner.center(cells[:, 0], cells[:, 1])
            c = (nav.path, pts)
            self._coarse[me] = c
        return nav.path, c[1]

    @staticmethod
    def _draw_drop(panel, drones) -> None:
        """Zone de dépose ouverte (World.drop) telle que ces drones la connaissent : les cases d'où le centre a été touché au
        sémantique, et sa surface touchée, en foncé."""
        img = getattr(panel, "dimg", None)
        if img is None or not drones:
            return
        pl = drones[0]._brain.nav.planner
        rgba = np.zeros(img.image.shape, np.uint8)
        got = [d._brain.world.drop.places()[:2] for d in drones]
        for k, col in ((0, DROP_FILL), (1, (*DROP_FACE, 255))):          # les places, puis la surface par-dessus
            for g in got:
                c = np.floor((g[k] - pl.origin) / 6.0).astype(int)
                c = c[np.all((c >= 0) & (c < rgba.shape[:2]), axis=1)]
                rgba[c[:, 0], c[:, 1]] = col
        img.setImage(rgba, autoLevels=False)

    @staticmethod
    def _xy(pts):
        if pts is None or not len(pts):
            return [], []
        return list(pts[:, 0]) + [np.nan], list(pts[:, 1]) + [np.nan]

    @staticmethod
    def _stale(w, newest) -> bool:
        """Un drone n'a pas reçu la mise à jour : une source de sa croyance a une version plus récente ailleurs
        qui la met ailleurs, ou n'existe plus nulle part (annulée par un Absent, ou piste portée)."""
        if not newest:
            return False
        for k in w.sources:
            n = newest.get(k, False)
            if n is False:
                return True
            if n is not None and n[0] > w.t and math.hypot(n[1] - w.pos[0], n[2] - w.pos[1]) > 60.0:
                return True
        return False

    @staticmethod
    def _newest(drones) -> dict:
        """Source (origine, id) -> (pas, x, y, état) le plus récent connu d'un drone vivant (vue : on a le droit) ;
        une source absente de tous (annulée partout, piste portée) n'y est pas."""
        from swarm_rescue.solutions.agent_slam.tracks import WOUNDED
        out = {}
        for d in drones:
            w = d._brain.world
            for k, v in w.wounded_rx.items():
                if k not in out or v[0] > out[k][0]:
                    out[k] = (v[0], v[1], v[2], "pose" if v[4] else "libre")
            for q in d._brain.slam.tracker.tracks:
                if q.kind == WOUNDED and getattr(q, "id", None) is not None:
                    k = (w.me, q.id)
                    if k not in out or int(q.t) > out[k][0]:
                        out[k] = (int(q.t), float(q.pos[0]), float(q.pos[1]), w.track_state(q))
        return out

    def _hurt_spots(self, groups, newest=None) -> list:
        """Blessés tels qu'un drone les croit (world.Wounded : mémoire partagée, étape 2). Pour le grand panneau, les
        croyances de tous sont regroupées à moins de GATE px (tracks.py), la plus récente d'abord."""
        import pyqtgraph as pg
        from swarm_rescue.solutions.agent_slam.tracks import GATE, MOBILE, WOUNDED
        newest = newest or {}
        out, kept = [], []
        for w in sorted(groups, key=lambda w: -w.t):
            if any(np.linalg.norm(w.pos - c) < GATE for c in kept):
                continue
            if self._stale(w, newest):                       # croyance périmée : point discret, ne masque rien
                out.append({"pos": np.array(w.pos), "brush": self._brush((225, 130, 30, 70)), "symbol": "o", "size": 5,
                            "pen": pg.mkPen(None)})
                continue
            kept.append(w.pos)
            col, sym = {"pose": (W_POSED, "s"), "tenu": (W_HELD, "o"), "pris": (W_HELD, "o"),
                        "perdu": ((170, 170, 170), "o")}.get(w.state, (W_MOBILE, "t") if w.cat == MOBILE else (W_FREE, "o"))
            out.append({"pos": np.array(w.pos), "brush": self._brush(col), "symbol": sym})
        return out

    @staticmethod
    def _belief(d) -> list:
        b = d._brain
        return b.world.wounded(b.slam.tracker.tracks)

    def _truth_walls(self, G):
        if self._truth is None and self.the_map is not None:
            img = self.the_map.explored_map._map_playground
            if img is None:
                return None
            walls = (img[..., 0] if img.ndim == 3 else img) < 128
            resc = np.zeros(walls.shape, bool)
            rc = getattr(self.the_map, "_rescue_center", None)           # le centre est plein dans l'image : pas un mur
            if rc is not None:
                try:
                    bbs = [sh.cache_bb() for sh in rc._pm_shapes]
                    h_, w_ = walls.shape
                    walls = walls.copy()
                    resc[max(int(h_ / 2 - max(b.top for b in bbs)) - 3, 0):int(h_ / 2 - min(b.bottom for b in bbs)) + 3,
                         max(int(w_ / 2 + min(b.left for b in bbs)) - 3, 0):int(w_ / 2 + max(b.right for b in bbs)) + 3] = True
                    walls[resc] = False
                except Exception:
                    pass
            W, H = G.L.shape
            xy = G.cell_center(*np.mgrid[0:W, 0:H])
            col = (xy[..., 0] + walls.shape[1] / 2).astype(int)
            row = (walls.shape[0] / 2 - xy[..., 1]).astype(int)
            ok = (col >= 0) & (col < walls.shape[1]) & (row >= 0) & (row < walls.shape[0])
            self._truth = np.zeros((W, H), bool)
            self._truth[ok] = walls[row[ok], col[ok]]
            self._resc_cells = np.zeros((W, H), bool)                    # cases du vrai centre (vue seulement)
            self._resc_cells[ok] = resc[row[ok], col[ok]]
        return self._truth

    # ------------------------------------------------------------------ dessin
    def _draw_big(self, drones, t: int) -> None:
        self._draw_health(drones, t)
        big = self._big
        live = [d for d in drones if not (d.removed or d.is_dead) and d._brain.nav.pos is not None]
        best, abs_best, lo_occ = None, None, drones[0]._brain.p.lo_occ
        G0 = None
        known = None
        for d in live:                                     # case par case, la valeur la plus sûre (|log-odds| max)
            G = self._map(d, t)
            G0 = G
            abs_g = np.abs(G.L)
            if best is None:
                best = G.L.copy()
                abs_best = abs_g
                known = (abs_g > 0.5).astype(np.uint8)
            else:
                better = abs_g > abs_best
                best[better] = G.L[better]
                abs_best[better] = abs_g[better]
                known += (abs_g > 0.5)
        if best is not None:
            if not getattr(self, "_lut_one", False):       # une couleur de plus : case connue d'un seul drone
                lut = np.vstack([big.img.lut, [(200, 235, 255)]]).astype(np.uint8)
                big.img.setLookupTable(lut)
                big.img.setLevels((0, 2 * VIEW_CLIP + 1))
                self._lut_one = True
            self._truth_walls(G0)
            rc = getattr(self, "_resc_cells", None)            # centre de secours : mur dans la carte des drones (comme
            if rc is not None and rc.shape == best.shape:      # l'agent swarm), pas affiché ici
                best = np.where(rc, np.minimum(best, -VIEW_CLIP), best)
                known = np.where(rc, 2, known)
            idx = _index(best, lo_occ)
            idx[(known == 1) & (best < 0)] = 2 * VIEW_CLIP + 1
            big.img.setImage(idx, autoLevels=False)
            truth = self._truth_walls(G0)
            rgba = np.zeros(big.kill_img.image.shape, np.uint8)
            if truth is not None and truth.shape == best.shape:
                rgba[truth & ~(best > lo_occ)] = (235, 120, 120, 110)
            big.kill_img.setImage(rgba, autoLevels=False)
        self._draw_drop(big, live)
        by_id = {d._brain.me: d for d in live}
        rx, ry, cx, cy, est, pens, err, tgts, tracks, links = [], [], [], [], [], [], [], [], [], []
        gates, sus, kills, maybe = set(), {}, {}, {}
        rescue = None
        for d, lab in zip(drones, big.labels):
            b = d._brain
            if d not in live:
                lab.setText("")
                continue
            letter, col = self._role(d)
            p = b.nav.pos
            est.append(p)
            pens.append(self._pen(col))
            err += [p, self._true_pose(d)[0]]
            txt = f"{b.me}{letter}"
            if getattr(lab, "_txt", None) != txt:
                lab.setText(txt, color=col)
                lab._txt = txt
            lab.setPos(float(p[0]) + 7, float(p[1]) + 7)
            fine, coarse = self._routes(d)
            x, y = self._xy(fine)
            rx += x
            ry += y
            x, y = self._xy(coarse)
            cx += x
            cy += y
            if b.nav.goal is not None:
                tgts.append({"pos": b.nav.goal, "pen": self._pen(col), "brush": None})
            tracks += self._belief(d)
            for o in b.net.heard:                           # lien entendu : de l'émetteur vers moi
                if o in by_id and o < b.me:
                    links += [self._true_pose(by_id[o])[0], self._true_pose(d)[0]]
            z = b.zones
            for kind in ("radio", "gps"):
                gates |= {tuple(np.round(g, 1)) for g in z.gates[kind]}
            sus.update(z.suspects)
            for x_, y_, r_, conf in z.discs:
                (kills if conf else maybe)[(round(x_ / 20), round(y_ / 20))] = (x_, y_, r_)
            for x_, y_ in b.world.wrecks():
                kills[(round(x_ / 20), round(y_ / 20))] = (x_, y_, RED_R)
            if b.rescue is not None:
                rescue = b.rescue
        big.routes.setData(rx, ry)
        big.coarse.setData(cx, cy)
        big.est.setData(pos=est, pen=pens) if est else big.est.setData([])
        seg = np.array(err).reshape(-1, 2)
        big.errors.setData(seg[:, 0], seg[:, 1]) if len(seg) else big.errors.setData([], [])
        seg = np.array(links).reshape(-1, 2)
        big.links.setData(seg[:, 0], seg[:, 1]) if len(seg) else big.links.setData([], [])
        big.targets.setData(tgts)
        spots = self._hurt_spots(tracks, self._newest(live))
        if rescue is not None:
            spots.append({"pos": rescue, "brush": self._brush(RESCUE), "symbol": "s"})
        big.objects.setData(spots)
        big.true_wounded.setData(pos=self._true_wounded(drones) if self.sensed is None else self.sensed[1])
        gx, gy = [], []
        for g in gates:
            gx += [g[0], g[0] + 40 * g[2]]
            gy += [g[1], g[1] + 40 * g[3]]
        big.gates.setData(gx, gy)
        big.gate_pts.setData([g[0] for g in gates], [g[1] for g in gates])
        sx, sy = [], []
        for s in sus.values():
            sx += [s[0], s[0] + 50 * s[2]]
            sy += [s[1], s[1] + 50 * s[3]]
        big.suspects.setData(sx, sy)
        zk = zn = None
        for d in live:
            zf = getattr(d._brain, "zfield", None)
            if zf is None:
                continue
            zk = zf.kill.copy() if zk is None else (zk | zf.kill)
            zn = zf.nocom.copy() if zn is None else (zn | zf.nocom)
        if zk is not None and zk.shape == big.zimg.image.shape[:2]:
            big.zimg.setImage(self._zone_rgba(zk, zn), autoLevels=False)
        # lignes d'entrée / sortie : celles d'UN drone (celui qui en a le plus), pas l'union : chaque drone les recalcule
        # depuis les passages partagés et sa propre carte, l'union affichait toutes les variantes
        zfs = [d._brain.zfield for d in live if getattr(d._brain, "zfield", None) is not None]
        zbest = max(zfs, key=lambda z: len(z.cuts), default=None)
        cl = zbest.cuts if zbest is not None else []
        big.cutlines.setData([q[i][0] for q in cl for i in (0, 1)], [q[i][1] for q in cl for i in (0, 1)])
        big.kills.setData(*_circles(kills.values()))
        big.maybe.setData(*_circles(maybe.values()))
        sem = max((d._brain.sem for d in live), key=lambda s: len(s.passages), default=None)
        pas = sem.passages if sem is not None else []
        big.doors.setData(pos=[q.pos for q in pas]) if pas else big.doors.setData([])
        seg = np.array([e for q in pas for e in q.ends]).reshape(-1, 2)
        big.tree.setData(seg[:, 0], seg[:, 1]) if len(seg) else big.tree.setData([], [])
        dead = [d.true_position() for d in drones if d.is_dead or d.removed]
        big.dead.setData([q[0] for q in dead], [q[1] for q in dead])
        alive = [d for d in drones if not (d.removed or d.is_dead)]
        big.truth.setData(pos=np.array([self._true_pose(d)[0] for d in alive]).reshape(-1, 2))
        bx, by = [], []
        for d in alive:
            c, th = self._true_pose(d)
            R = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])
            q = c + (R @ (12.0 * np.array([[1, 1], [-1, 1], [-1, -1], [1, -1]]).T)).T
            for i in range(4):
                bx += [q[i, 0], q[(i + 1) % 4, 0]]
                by += [q[i, 1], q[(i + 1) % 4, 1]]
        big.bodies.setData(bx, by)
        errs = [float(np.linalg.norm(d._brain.nav.pos - self._true_pose(d)[0])) for d in live]
        roles = Counter(self._role(d)[0] for d in drones)
        carriers = sum(1 for d in alive if d.grasped_wounded_persons())
        extra = self.info() if self.info is not None else ""
        big.plot.setTitle(f"<b>{self._header(drones)}</b> | pas {t} | vivants {len(alive)}/{len(drones)} | porteurs {carriers} | "
                          f"err pose moy {np.mean(errs) if errs else 0:.1f}px max {max(errs, default=0):.1f}px | "
                          + " ".join(f"{k}:{v}" for k, v in sorted(roles.items())) + (f" | {extra}" if extra else ""),
                          size="10pt")

    def _draw_drone(self, panel: _Panel, d, t: int = -1) -> None:
        b = d._brain
        letter, col = self._role(d)
        if b.nav.pos is None:
            return
        G = self._map(d, t)
        panel.img.setImage(_index(G.L, b.p.lo_occ), autoLevels=False)
        self._draw_drop(panel, [d])
        panel.est.setData(pos=[b.nav.pos], pen=[self._pen(col)])
        panel.truth.setData(pos=[self._true_pose(d)[0]] if not (d.removed or d.is_dead) else [])
        fine, coarse = self._routes(d)
        panel.routes.setData(*self._xy(fine))
        panel.coarse.setData(*self._xy(coarse))
        panel.targets.setData([{"pos": b.nav.goal, "pen": self._pen(col)}] if b.nav.goal is not None else [])
        spots = self._hurt_spots(self._belief(d))
        if b.rescue is not None:
            spots.append({"pos": b.rescue, "brush": self._brush(RESCUE), "symbol": "s"})
        panel.objects.setData(spots)
        zf = getattr(b, "zfield", None)
        if zf is not None and getattr(panel, "zimg", None) is not None and zf.kill.shape == panel.zimg.image.shape[:2]:
            panel.zimg.setImage(self._zone_rgba(zf.kill, zf.nocom), autoLevels=False)
        known = float(np.mean(np.abs(G.L) > 0.5))
        e = float(np.linalg.norm(b.nav.pos - self._true_pose(d)[0])) if not d.removed else float("nan")
        name = "MORT" if (d.removed or d.is_dead) else self._state(d)
        if name == "aide":
            name = f"aide D{b.pair.helping} {b.pair.state}"
        hand = b.hand.state if b.hand.state not in ("idle", "libre", "fini", None) else ""
        nb = len(b.net.heard)
        ms = d.ms[-1] if getattr(d, "ms", None) else 0.0
        panel.plot.setTitle(f"<span style='color:rgb{col}'>D{b.me} {letter}</span> {name}{' ' + hand if hand else ''} | "
                            f"carte {100 * known:.0f}% | err {e:.0f}px | pv {d.drone_health} | radio {nb} | "
                            f"{ms:.0f} ms | pas {t}", size="8pt")


def grab(win):
    """Image BGR de la fenêtre Qt (rendu hors écran), comme perf/record_debug.py."""
    from PySide6.QtGui import QImage
    img = win.grab().toImage().convertToFormat(QImage.Format.Format_BGR888)
    w, h, bpl = img.width(), img.height(), img.bytesPerLine()
    return np.frombuffer(img.constBits(), np.uint8, count=h * bpl).reshape(h, bpl)[:, :w * 3].reshape(h, w, 3).copy()


class Recorder:
    """Vidéo de l'écran de debug : ne dessine que sur les pas capturés (t % every == 0), grand panneau + 2 petits
    à tour de rôle. MP4 fragmenté (perf/video.py) : lisible pendant l'écriture."""

    def __init__(self, the_map, path, every=2, size=(1600, 1000), info=None):
        import os
        import sys
        os.environ["QT_QPA_PLATFORM"] = "offscreen"
        if sys.platform == "win32":
            os.environ.setdefault("QT_QPA_FONTDIR", r"C:\Windows\Fonts")
        self.the_map, self.stem, self.every, self.size = the_map, os.path.splitext(path)[0], every, size
        self.view = SlamDebugView(1, the_map, info)
        self.vw = None
        self.frames = 0
        self.ms = 0.0
        self._mini = 0
        self._last = None

    def step(self, t, drones) -> None:
        import time
        from video import even, open_video
        # appelé après le déplacement du pas, alors que les poses estimées datent d'avant : on dessine la scène d'avant
        self.view.sensed, self._last = self._last, (
            {id(d): (np.array(d.true_position(), float), float(d.true_angle())) for d in drones
             if not (d.removed or d.is_dead)}, self.view._true_wounded(drones))
        if t % self.every != 0 and self.view._win is not None:
            return
        ds = [d for d in drones if getattr(d, "_brain", None) is not None and getattr(d._brain, "sense", None)]
        if not ds or all(d._brain.nav.pos is None for d in ds):
            return
        t0 = time.perf_counter()
        v = self.view
        first = v._win is None
        if first:
            v.update(ds, t)
            v._win.setFixedSize(*self.size)
            for p, d in zip(v._panels, ds):
                v._draw_drone(p, d, t)
        if t % self.every == 0:
            if not first:
                v._draw_big(ds, t)
                n = len(v._panels)
                for _ in range(min(2, n)):
                    i = self._mini % n
                    v._draw_drone(v._panels[i], ds[i], t)
                    self._mini += 1
                v._app.processEvents()
                v._restore_gl()
            fr = even(grab(v._win))
            if self.vw is None:
                self.vw = open_video(self.stem, (fr.shape[1], fr.shape[0]))
                print(f"vidéo de debug : {self.stem}.mp4 (se remplit pendant la partie, lisible en route)", flush=True)
                self.shape = fr.shape
            if fr.shape != self.shape:
                import cv2
                fr = cv2.resize(fr, (self.shape[1], self.shape[0]))
            self.vw.write(np.ascontiguousarray(fr))
            self.frames += 1
        self.ms += 1e3 * (time.perf_counter() - t0)

    def close(self, steps) -> str:
        if self.vw is not None:
            self.vw.release()
        return f"vidéo de debug : {self.frames} images, {self.ms / max(steps, 1):.0f} ms/pas de dessin"
