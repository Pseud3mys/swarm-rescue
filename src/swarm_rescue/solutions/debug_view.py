"""Fenêtre de debug : la mémoire interne (WorldModel) de chaque drone.

Une fenêtre pyqtgraph (Qt) séparée de la fenêtre du simulateur (celle-ci n'est pas modifiée) :
  - grand panneau "Essaim" : union des couches PROPRES de tous les drones (= ce que l'essaim saurait avec une
    radio parfaite), liens radio réels, routes et cibles, poses estimées reliées à la vraie position (trait rouge
    = erreur), vrais blessés (cercles noirs) et blessés tels que l'essaim les croit (fusion de toutes les pistes) ;
  - un petit panneau par drone : SA carte (sa couche + tuiles reçues), ses objets, sa route.
Couleur = mission (légende sous le grand panneau, générée depuis _ROLE : à garder cohérente avec schema.MissionKind).

Performance : un seul morceau de dessin par pas de simulation (grand panneau un pas sur trois, petits panneaux
à tour de rôle : chaque petit panneau affiche le pas de sa dernière mise à jour), carte affichée via une table de
couleurs (pas de conversion RVB), pinceaux mis en cache. Mesuré (perf/README.md) : ~30 ms/pas pour 10 drones,
~10 % d'un pas ; l'essentiel du temps est dans le code des drones.
Utilise la vérité terrain uniquement pour l'affichage. Aucun effet sur le comportement des drones.
"""
from __future__ import annotations

import os
import sys
from collections import Counter
from typing import List, Optional

import math
import numpy as np

from .swarm.gridmap import FREE_THR, OCC_THR, VIEW_CLIP
from .swarm.schema import MissionKind, ObjKind, ObjState
from .swarm.topo import CORRIDOR
from .swarm.world import fuse_tracks

# mission -> (lettre, couleur, libellé)
_ROLE = {
    MissionKind.EXPLORE: ("M", (30, 100, 235), "meneur / explore"),
    MissionKind.VERIFY: ("V", (0, 175, 200), "vérifie un voisin tu"),
    MissionKind.RELAY: ("R", (150, 60, 200), "transmet une entrée (tell)"),
    MissionKind.GOTO_WOUNDED: ("B", (225, 30, 30), "va chercher un blessé"),
    MissionKind.CARRY: ("P", (245, 140, 0), "porte un blessé"),
    MissionKind.DROP: ("D", (200, 120, 40), "dépose un blessé à la porte"),
    MissionKind.RETURN: ("H", (120, 120, 120), "retour (fin de partie)"),
    MissionKind.IDLE: ("I", (130, 130, 40), "sans tâche (garé)"),
}
_DEAD = (60, 60, 60)
_W_COLOR = {ObjState.SEEN: (230, 30, 30), ObjState.CARRIED: (245, 140, 0)}
# blessé libre selon sa classe de mouvement (world.motion_class) : mobile ou normal
# (symboles pyqtgraph : "s" carré, "t" triangle pointe en bas, "o" disque)
_W_CLASS = {"moving": ((230, 0, 230), "t"), "normal": ((230, 30, 30), "o")}
_CORRIDOR_RGB = (255, 140, 0)
_RESCUE_RGB = (40, 90, 230)


def _wounded_spot(o, cls: str, brush) -> dict:
    if o.state == ObjState.SEEN:
        col, sym = _W_CLASS[cls]
        return {"pos": o.pos, "brush": brush(col), "symbol": sym}
    return {"pos": o.pos, "brush": brush(_W_COLOR[o.state]), "symbol": "o"}


def _lut() -> np.ndarray:
    """Table de couleurs pour la vue log-odds décalée de VIEW_CLIP (index 0..2*VIEW_CLIP)."""
    v = np.arange(-VIEW_CLIP, VIEW_CLIP + 1, dtype=np.float32)
    g = np.full(v.shape, 150.0, np.float32)
    g[v < 0] = 150.0 + 105.0 * np.clip(v[v < 0] / FREE_THR, 0.0, 1.0)
    g[v > 0] = 150.0 - 150.0 * np.clip(v[v > 0] / OCC_THR, 0.0, 1.0)
    g = g.astype(np.uint8)
    return np.stack([g, g, g], axis=1)


def _topo_lut() -> np.ndarray:
    """0 transparent, 1..20 pièces (pastels), 22 couloir (orange). Les portes sont des points (big.doors)."""
    lut = np.zeros((256, 4), np.uint8)
    rng = np.random.RandomState(7)
    base = rng.randint(170, 235, (20, 1))                   # pièces : teintes neutres peu saturées (distinctes des rôles)
    lut[1:21, :3] = np.clip(base + rng.randint(-18, 18, (20, 3)), 0, 255)
    lut[1:21, 3] = 60
    lut[22] = (*_CORRIDOR_RGB, 170)                         # couloirs : bien visibles
    return lut


def _index(view: np.ndarray) -> np.ndarray:
    return (np.clip(view, -VIEW_CLIP, VIEW_CLIP) + VIEW_CLIP).astype(np.uint8)


def _legend(params) -> str:
    """Légende (HTML) : générée depuis _ROLE et les symboles réellement dessinés."""
    def dot(rgb, sym="&#9679;"):
        return f"<span style='color:rgb{tuple(rgb)}'>{sym}</span>"
    kinds = [MissionKind.EXPLORE, MissionKind.VERIFY, MissionKind.RELAY, MissionKind.GOTO_WOUNDED, MissionKind.CARRY,
             MissionKind.DROP] +         [MissionKind.RETURN, MissionKind.IDLE]
    roles = " ".join(f"{dot(_ROLE[k][1])} <b>{_ROLE[k][0]}</b> {_ROLE[k][2]}" for k in kinds)
    drones = (f"anneau = pose estimée, {dot((70, 70, 70), '&#8226;')} vraie position, trait rouge = erreur ; "
              f"&#215; cible ; trait gris = route ; vert = lien radio ; "
              f"{dot((150, 60, 200), '&#9671;')} poste relais (plan)")
    wounded = (f"<b>&#9675;</b> vrai blessé ; blessé cru : {dot(_W_CLASS['normal'][0])} vu, "
               f"{dot(_W_CLASS['moving'][0], '&#9660;')} mobile, "
               f"{dot(_W_COLOR[ObjState.CARRIED])} porté ; {dot(_RESCUE_RGB, '&#9632;')} centre de secours")
    topo = (f"&#9633; porte ; passage <span style='background:rgb(210,180,235)'>&nbsp;un drone&nbsp;</span> <span style='background:rgb(170,225,240)'>&nbsp;deux (pas de porteur en face)&nbsp;</span> <span style='background:rgb(200,235,200)'>&nbsp;large&nbsp;</span> {dot((170, 110, 230), '&#9670;')} entrée ; <span style='background:rgb(240,150,150)'>&nbsp;zone mortelle confirmée&nbsp;</span>, <span style='background:rgb(255,200,140)'>&nbsp;provisoire&nbsp;</span> ; "
            f"{dot((230, 190, 0))}&#8212; entrée / sortie sans radio (trait vers l'intérieur) ; "
            f"{dot((255, 120, 0), '&#8212;')} voisin tu d'un coup (à vérifier, sa dernière marche) ; "
            f"<b>&#215;</b> drone mort détecté ; "
            f"rectangles (vidéos) : vraies zones, jaune sans radio, gris sans GPS, rouge mortelle")
    return f"{roles}<br>{drones} &nbsp;|&nbsp; {wounded} &nbsp;|&nbsp; {topo}"


class _Panel:
    def __init__(self, plot, rect, shape, lut, big: bool = False):
        import pyqtgraph as pg
        from pyqtgraph.Qt import QtCore
        self.plot = plot
        plot.setAspectLocked(True)
        plot.hideAxis("left")
        plot.hideAxis("bottom")
        plot.setMenuEnabled(False)
        self.img = pg.ImageItem(np.full(shape, VIEW_CLIP, np.uint8), axisOrder="col-major")
        self.img.setLookupTable(lut)
        self.img.setLevels((0, 2 * VIEW_CLIP))
        self.img.setRect(rect)                    # repère monde (px), origine au centre de la carte
        plot.addItem(self.img)
        self.topo = None
        self.tree = None
        if big:                                   # surcouche topologique (pièces / portes / couloirs + arbre)
            self.topo = pg.ImageItem(np.zeros(shape, np.uint8), axisOrder="col-major")
            self.topo.setLookupTable(_topo_lut())
            self.topo.setLevels((0, 255))
            self.topo.setRect(rect)
            plot.addItem(self.topo)
            self.tree = plot.plot([], [], pen=pg.mkPen((70, 70, 70, 200), width=1.5, style=QtCore.Qt.PenStyle.DashLine),
                                  connect="pairs")
            self.doors = pg.ScatterPlotItem(size=9, symbol="s", pen=pg.mkPen((0, 0, 0), width=1.5),
                                            brush=pg.mkBrush(255, 255, 255))
            plot.addItem(self.doors)
        plot.setRange(rect, padding=0.0)          # cadrage fixe : le recadrage auto à chaque mise à jour coûte cher
        plot.disableAutoRange()
        w = 2 if big else 1
        self.links = plot.plot([], [], pen=pg.mkPen((0, 170, 0, 140), width=1), connect="pairs") if big else None
        self.routes = pg.PlotDataItem([], [], connect="finite", pen=pg.mkPen((60, 60, 60, 160), width=w))
        self.errors = plot.plot([], [], pen=pg.mkPen((220, 0, 0), width=2), connect="pairs") if big else None
        # zones mortelles : CONFIRMÉES = forme réelle (pathing.kill_mask, ne traverse pas les murs) en rouge plein ;
        # PROVISOIRES (épave possible, suspect) = cercles orange pointillés
        self.kill_img = None
        if big:
            self.kill_img = pg.ImageItem(np.zeros(shape + (4,), np.uint8), axisOrder="col-major")
            self.kill_img.setRect(rect)
            self.kill_img.setZValue(5)
            plot.addItem(self.kill_img)
        self.choke_pts = pg.ScatterPlotItem(size=11, symbol="d", pen=pg.mkPen((90, 30, 150), width=1.5),
                                            brush=pg.mkBrush(170, 110, 230)) if big else None   # entrées des goulots
        if big:
            plot.addItem(self.choke_pts)
        self.gates = plot.plot([], [], pen=pg.mkPen((200, 160, 0), width=3), connect="pairs") if big else None
        self.gate_pts = pg.ScatterPlotItem(size=9, pen=pg.mkPen((0, 0, 0), width=1), brush=pg.mkBrush(230, 190, 0))             if big else None
        if big:
            plot.addItem(self.gate_pts)
        self.suspects = plot.plot([], [], pen=pg.mkPen((255, 120, 0), width=3), connect="pairs") if big else None
        self.dead = pg.ScatterPlotItem(size=16, symbol="x", pen=pg.mkPen((0, 0, 0), width=1),
                                       brush=pg.mkBrush(0, 0, 0)) if big else None
        if big:
            plot.addItem(self.dead)
        self.slots = pg.ScatterPlotItem(size=11, pen=pg.mkPen((150, 60, 200), width=2), brush=None) if big else None
        self.true_wounded = pg.ScatterPlotItem(size=18, symbol="o", pen=pg.mkPen((0, 0, 0), width=2), brush=None) \
            if big else None
        self.objects = pg.ScatterPlotItem(size=11 if big else 8, pen=pg.mkPen((0, 0, 0), width=1))
        self.targets = pg.ScatterPlotItem(size=14 if big else 10, symbol="x")
        self.truth = pg.ScatterPlotItem(size=6, pen=None, brush=pg.mkBrush(70, 70, 70, 200))
        self.est = pg.ScatterPlotItem(size=16 if big else 12, brush=None)
        # corps réel des drones (vérité terrain) : carré orienté de 24 px (taille de l'image du drone), à la vraie position
        # et au vrai cap ; l'écart avec le cercle de la position estimée se voit, et les contacts aussi
        self.bodies = plot.plot([], [], pen=pg.mkPen((40, 40, 40), width=1.5), connect="pairs") if big else None
        plot.addItem(self.routes)
        for it in (self.true_wounded, self.slots, self.objects, self.truth, self.targets, self.est):
            if it is not None:
                plot.addItem(it)
        self.labels = []


class SwarmDebugView:
    """Singleton piloté par le premier drone (cf. SwarmDrone.display), appelé à chaque pas."""

    def __init__(self, period: int = 1):
        self.period = max(int(period), 1)
        self._key = None
        self._retired = set()
        self._retired_refs = []
        self._group = None
        self._win = None
        self._app = None
        self._big: Optional[_Panel] = None
        self._panels: List[_Panel] = []
        self._job = 0
        self._pens = {}
        self._brushes = {}
        self._topo_t = None

    # ------------------------------------------------------------------ cache Qt
    def _pen(self, color, width=3):
        import pyqtgraph as pg
        k = (color, width)
        if k not in self._pens:
            self._pens[k] = pg.mkPen(color, width=width)
        return self._pens[k]

    def _brush(self, color):
        import pyqtgraph as pg
        if color not in self._brushes:
            self._brushes[color] = pg.mkBrush(*color)
        return self._brushes[color]

    # ------------------------------------------------------------------ construction
    def _build(self, drones) -> None:
        if sys.platform == "win32":
            # Sans ça, Qt rend le processus "DPI-aware" et la fenêtre du simulateur (pyglet), jusque-là agrandie
            # par la mise à l'échelle de Windows, rétrécit d'un coup. À fixer avant la création de l'application Qt.
            os.environ.setdefault("QT_QPA_PLATFORM", "windows:dpiawareness=0")
        import pyqtgraph as pg
        from PySide6.QtCore import QRectF
        from PySide6.QtWidgets import QApplication, QGridLayout, QLabel, QWidget

        self._app = QApplication.instance() or QApplication([])
        geom = None
        if self._win is not None:                 # nouveau round : on remplace la fenêtre au même endroit
            geom = self._win.geometry()
            self._win.close()
        # Un widget de tracé PAR panneau : Qt ne repeint que celui qui a changé (avec un seul
        # GraphicsLayoutWidget, toute la fenêtre était repeinte à chaque mise à jour : ~12 ms).
        self._win = QWidget()
        self._win.setWindowTitle("Swarm - cartes internes des drones")
        self._win.setStyleSheet("background: white;")
        grid = QGridLayout(self._win)
        grid.setSpacing(2)
        (x0, y0, w0, h0), shape = self._geometry(drones)
        rect, lut = QRectF(x0, y0, w0, h0), _lut()
        ncol = min(5, len(drones))

        def plot_widget(title):
            pw = pg.PlotWidget(background="w", title=title)
            return pw, pw.getPlotItem()

        pw, item = plot_widget("Essaim")
        top = QWidget()                            # ligne du haut : grand panneau + colonne de graphes
        from PySide6.QtWidgets import QHBoxLayout
        row = QHBoxLayout(top)
        row.setContentsMargins(0, 0, 0, 0)
        row.addWidget(pw, 4)
        grid.addWidget(top, 0, 0, 1, ncol)
        self._big = _Panel(item, rect, shape, lut, big=True)
        for d in drones:
            lab = pg.TextItem("", anchor=(0, 1))
            self._big.plot.addItem(lab)
            self._big.labels.append(lab)
        # colonne de droite, comme un oscilloscope (fenêtre glissante des _HIST derniers relevés) : santé perdue
        # récemment par drone, santé perdue cumulée de l'essaim, rôles de chaque drone au fil du temps
        from PySide6.QtWidgets import QVBoxLayout
        side = QWidget()
        side.setMaximumWidth(260)
        col = QVBoxLayout(side)
        col.setContentsMargins(0, 0, 0, 0)
        ticks = [[(i, f"D{d.identifier}") for i, d in enumerate(drones)]]
        hp_pw = pg.PlotWidget(background="w")                         # barres : perdu sur la fenêtre récente
        self._hp_plot, self._hp_item, self._hp0 = hp_pw.getPlotItem(), None, {}
        self._hp_plot.getAxis("left").setTicks(ticks)
        self._hp_plot.setYRange(-0.6, len(drones) - 0.4, padding=0)
        self._hp_plot.enableAutoRange(False)
        self._hp_plot.setMouseEnabled(False, False)
        self._hp_plot.showGrid(x=True, y=False, alpha=0.3)
        tot_pw = pg.PlotWidget(background="w")                        # courbe : perdu cumulé de l'essaim
        self._tot_plot = tot_pw.getPlotItem()
        self._tot_curve = self._tot_plot.plot([], [], pen=pg.mkPen((200, 40, 40), width=2))
        self._tot_plot.setMouseEnabled(False, False)
        self._tot_plot.showGrid(x=True, y=True, alpha=0.3)
        role_pw = pg.PlotWidget(background="w", title="Rôles (une ligne par drone)")
        self._role_plot = role_pw.getPlotItem()
        self._role_img = pg.ImageItem()
        self._role_plot.addItem(self._role_img)
        self._role_plot.getAxis("left").setTicks([[(i + 0.5, f"D{d.identifier}") for i, d in enumerate(drones)]])
        self._role_plot.getAxis("bottom").setStyle(showValues=False)
        self._role_plot.setMouseEnabled(False, False)
        for w_, k_ in ((hp_pw, 3), (tot_pw, 2), (role_pw, 3)):
            col.addWidget(w_, k_)
        row.addWidget(side, 1)
        self._hist_t, self._hist_lost = [], []                         # relevés (pas, perdu cumulé de l'essaim)
        self._hp_hist = []                                             # santé par drone à chaque relevé
        self._roles = np.full((self._HIST, len(drones), 3), 255, np.uint8)   # colonne = relevé, ligne = drone
        lab = QLabel(self._legend_html(drones))
        lab.setWordWrap(True)
        grid.addWidget(lab, 1, 0, 1, ncol)
        self._panels = []
        for i, d in enumerate(drones):
            pw, item = plot_widget(f"D{d.identifier}")
            grid.addWidget(pw, 2 + i // ncol, i % ncol)
            self._panels.append(_Panel(item, rect, shape, lut))
        nrows_small = 1 + (len(drones) - 1) // ncol
        grid.setRowStretch(0, 2 * nrows_small)
        for r in range(2, 2 + nrows_small):
            grid.setRowStretch(r, 1)
        if geom is not None:
            self._win.setGeometry(geom)
        else:
            self._win.resize(1400, 950)
        self._win.show()
        self._job = 0

    def _geometry(self, drones):
        """((x, y, largeur, hauteur) de la carte en px monde, forme de la grille) : surchargé par d'autres agents."""
        m = drones[0]._brain.world.map
        return (-m.half[0], -m.half[1], m.W * m.res, m.H * m.res), (m.W, m.H)

    def _legend_html(self, drones) -> str:
        return _legend(drones[0]._brain.p)

    def _header(self, drones) -> str:
        """Agent et cerveau affichés en tête du grand panneau."""
        return f"agent swarm, cerveau {getattr(drones[0]._brain.p, 'alloc_mode', '?')}"

    # ------------------------------------------------------------------ mise à jour
    def update(self, drones, t: int) -> None:
        key = tuple(id(d) for d in drones)
        if key in self._retired:                  # ancien round dont le GUI appelle encore display() : on ignore
            return
        drones = [d for d in drones if getattr(d, "_brain", None) is not None]
        if not drones:
            return
        if key != self._key:                      # nouveau round (nouvelles instances) : on reconstruit
            if self._key is not None:
                self._retired.add(self._key)
                self._retired_refs.append(self._group)   # garde les anciens drones en vie : sinon leurs id() peuvent
                                                         # être réutilisés par le round suivant et le faire ignorer
            self._key = key
            self._group = list(drones)
            self._build(drones)
        if t % self.period == 0 and self._win.isVisible():
            # un seul morceau de dessin par appel : grand panneau 1 fois sur 3, petits panneaux à tour de rôle
            if self._job % 3 == 0:
                self._draw_big(drones, t)
            else:
                k = (self._job // 3) * 2 + (self._job % 3) - 1
                i = k % len(drones)
                self._draw_drone(self._panels[i], drones[i], t)
            self._job += 1
        self._app.processEvents()                 # fenêtre réactive à chaque pas (pas seulement quand on dessine)
        self._restore_gl()

    @staticmethod
    def _restore_gl() -> None:
        """Qt (création / fermeture de fenêtre, événements) peut laisser son propre contexte OpenGL courant :
        le simulateur (pyglet) plante alors au pas suivant ("No GL context"). On remet le sien."""
        try:
            import arcade
            arcade.get_window().switch_to()
        except Exception as e:
            print('RESTORE_GL FAIL', repr(e))

    @staticmethod
    def _role(d):
        if d.removed:
            return "X", _DEAD
        l, c, _ = _ROLE.get(d._brain.mission.kind, ("?", (120, 120, 120), ""))
        return l, c

    _HIST = 300          # relevés gardés (un relevé par dessin du grand panneau, tous les ~3 pas)
    _RECENT = 100        # relevés : fenêtre de la santé perdue « récente » par drone (~300 pas)

    def _draw_health(self, drones, t: int) -> None:
        """Colonne de droite : santé perdue RÉCENTE par drone (barres ; mort : barre grise), santé perdue cumulée de
        l'essaim (courbe glissante) et rôles de chaque drone au fil du temps (bandes de couleur, couleur = mission)."""
        import pyqtgraph as pg
        hp = []
        for i, d in enumerate(drones):
            h = float(d.drone_health)
            self._hp0.setdefault(i, max(h, 1.0))
            hp.append(np.nan if (d.is_dead or d.removed) else h)
        self._hp_hist = (self._hp_hist + [hp])[-self._RECENT:]
        lost_tot = sum(self._hp0[i] - (h if h == h else 0.0) for i, h in enumerate(hp))
        self._hist_t = (self._hist_t + [t])[-self._HIST:]
        self._hist_lost = (self._hist_lost + [lost_tot])[-self._HIST:]
        old = self._hp_hist[0]
        recent, cols = [], []
        for i, h in enumerate(hp):
            if h != h:                                  # mort
                recent.append(0.0)
                cols.append(pg.mkBrush(150, 150, 150))
            else:
                h0 = old[i] if old[i] == old[i] else h
                recent.append(max(h0 - h, 0.0))
                cols.append(pg.mkBrush(220, 60, 60))
        if self._hp_item is not None:
            self._hp_plot.removeItem(self._hp_item)
        self._hp_item = pg.BarGraphItem(x0=[0] * len(recent), y=list(range(len(recent))), height=0.7, width=recent,
                                        brushes=cols)
        self._hp_plot.addItem(self._hp_item)
        self._hp_plot.setXRange(0, max(max(recent), 3.0) * 1.05, padding=0)   # échelle sur la fenêtre : ne déborde pas
        dead = sum(1 for h in hp if h != h)
        self._hp_plot.setTitle(f"pv perdus, ~{3 * self._RECENT} derniers pas" + (f" ; morts {dead}" if dead else ""),
                               size="8pt")
        self._tot_curve.setData(self._hist_t, self._hist_lost)
        self._tot_plot.setTitle(f"essaim : {lost_tot:.0f} pv perdus", size="8pt")
        self._roles = np.roll(self._roles, -1, axis=0)
        for i, d in enumerate(drones):
            _, c = self._role(d)
            self._roles[-1, i] = c
        self._role_img.setImage(self._roles, autoLevels=False, levels=(0, 255))

    def _draw_big(self, drones, t: int) -> None:
        self._draw_health(drones, t)
        big = self._big
        alive = [d for d in drones if not d.removed]
        acc = None                                 # union : somme des couches propres
        for d in drones:
            own = d._brain.world.map.layers.get(d._brain.me)
            if own is not None:
                acc = own.astype(np.int16) if acc is None else acc + own
        if acc is not None:
            big.img.setImage(_index(acc), autoLevels=False)

        rx, ry, est, est_pens, err, tgts = [], [], [], [], [], []
        for d, lab in zip(drones, big.labels):
            b = d._brain
            if d.removed:
                lab.setText("")
                continue
            letter, col = self._role(d)
            p = b.ekf.pose().pos
            est.append(p)
            est_pens.append(self._pen(col))
            err += [p, d.true_position()]
            txt = f"{d.identifier}{letter}"
            if getattr(lab, "_txt", None) != txt:     # réécrire un texte Qt coûte cher : seulement s'il change
                lab.setText(txt, color=col)
                lab._txt = txt
            lab.setPos(float(p[0]) + 7, float(p[1]) + 7)
            if b.route is not None and len(b.route.pts):
                rx += list(b.route.pts[:, 0]) + [np.nan]
                ry += list(b.route.pts[:, 1]) + [np.nan]
            if b.mission.target is not None:
                tgts.append({"pos": b.mission.target, "pen": self._pen(col), "brush": None})
        big.routes.setData(rx, ry)
        big.est.setData(pos=est, pen=est_pens) if est else big.est.setData([])
        seg = np.array(err).reshape(-1, 2)
        big.errors.setData(seg[:, 0], seg[:, 1]) if len(seg) else big.errors.setData([], [])
        allm, conf = None, None                         # zones telles que les drones les évitent (union)
        for d in drones:
            for k, name in ((0, "kill_mask"), (1, "kill_mask_conf")):
                km = getattr(d._brain.world, name, None)
                if km is None:
                    continue
                if k == 0:
                    allm = km.copy() if allm is None else allm | km
                else:
                    conf = km.copy() if conf is None else conf | km
        rgba = np.zeros(big.kill_img.image.shape, np.uint8)
        b0 = drones[0]._brain                           # goulots (keypoints) : cases étroites + entrées
        nar = b0._narrow[1] if getattr(b0, "_narrow", None) is not None else None
        if nar is not None and nar.shape == rgba.shape[:2]:     # classe des passages : un / deux / large
            rgba[nar == 3] = (60, 170, 60, 45)
            rgba[nar == 2] = (0, 170, 210, 80)
            rgba[nar == 1] = (150, 70, 210, 110)
        ents = [e for c in getattr(b0.world, "chokes", ()) if c.cls != "large" for e in c.entrances]
        big.choke_pts.setData([e[0] for e in ents], [e[1] for e in ents])
        if allm is not None and allm.shape == rgba.shape[:2]:
            rgba[allm] = (255, 140, 0, 110)                 # provisoire (épave possible, suspect)
        if conf is not None and conf.shape == rgba.shape[:2]:
            rgba[conf] = (220, 0, 0, 140)                   # confirmée
        big.kill_img.setImage(rgba, autoLevels=False)
        gs = sorted({g for d in drones for a in d._brain.world.agents.values() for g in a.gates})  # sans radio
        sus = {o: s for d in drones for o, s in getattr(d._brain.world, "suspects", {}).items()}
        sx, sy = [], []
        for x, y, ux, uy in sus.values():               # voisin tu d'un coup : sa dernière marche (60 px)
            sx += [x - 60 * ux, x]
            sy += [y - 60 * uy, y]
        big.suspects.setData(sx, sy)
        dk = {}                                          # drones morts détectés : centre de la zone déduite
        for d in drones:
            for o, (x, y, r) in getattr(d._brain, "_kills", {}).items():
                dk[o] = (x, y)
        big.dead.setData([v[0] for v in dk.values()], [v[1] for v in dk.values()])
        gx, gy = [], []
        for x, y, ux, uy in gs:
            gx += [x, x + 40 * ux]
            gy += [y, y + 40 * uy]
        big.gates.setData(gx, gy)
        big.gate_pts.setData([g[0] for g in gs], [g[1] for g in gs])
        big.targets.setData(tgts)
        truth = np.array([d.true_position() for d in alive]).reshape(-1, 2)
        big.truth.setData(pos=truth)
        bx, by = [], []
        for d in alive:
            c, th = np.asarray(d.true_position(), float), float(d.true_angle())
            R = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])
            q = c + (R @ (12.0 * np.array([[1, 1], [-1, 1], [-1, -1], [1, -1]]).T)).T
            for i in range(4):
                bx += [q[i, 0], q[(i + 1) % 4, 0]]
                by += [q[i, 1], q[(i + 1) % 4, 1]]
        big.bodies.setData(bx, by)
        big.objects.setData(self._swarm_belief(drones))
        big.true_wounded.setData(pos=self._true_wounded(drones))

        seg = []
        for d in alive:
            if d.communicator_is_disabled():
                continue
            for c in d.communicator.comms_in_range:
                o = c.agent
                if id(d) < id(o) and not o.removed and not o.communicator_is_disabled():
                    seg += [d.true_position(), o.true_position()]
        seg = np.array(seg).reshape(-1, 2)
        big.links.setData(seg[:, 0], seg[:, 1]) if len(seg) else big.links.setData([], [])
        plan = alive[0]._brain.team.last if alive else None
        if plan is not None and plan.topo is not None and plan.t != self._topo_t:
            self._topo_t = plan.t                 # la topologie ne change qu'aux replanifications
            tp = plan.topo
            idx = np.zeros(tp.labels.shape, np.uint8)
            seg = []
            for r in tp.regions.values():
                idx[tp.labels == r.rid] = 22 if r.kind == CORRIDOR else 1 + r.rid % 20
                if r.parent >= 0:
                    lp = tp.links[r.link].pos
                    seg += [r.center, lp, lp, tp.regions[r.parent].center]
            big.topo.setImage(idx, autoLevels=False)
            big.doors.setData(pos=[l.pos for l in tp.links])           # passages (portes) = arêtes du graphe
            seg = np.array(seg).reshape(-1, 2)
            big.tree.setData(seg[:, 0], seg[:, 1]) if len(seg) else big.tree.setData([], [])
        big.slots.setData([{"pos": s.xy, "symbol": "d" if s.kind == "relay" else "star"}
                           for s in (plan.slots if plan else []) if s.kind == "relay"])

        errs = [float(np.linalg.norm(d._brain.ekf.pose().pos - d.true_position())) for d in alive]
        roles = Counter(self._role(d)[0] for d in alive)
        carriers = sum(1 for d in alive if d.grasped_wounded_persons())
        big.plot.setTitle(f"<b>{self._header(drones)}</b> | pas {t} | vivants {len(alive)}/{len(drones)} | porteurs {carriers} | "
                          f"err pose moy {np.mean(errs) if errs else 0:.1f}px max {max(errs, default=0):.1f}px | "
                          + " ".join(f"{k}:{v}" for k, v in sorted(roles.items())), size="10pt")

    def _swarm_belief(self, drones) -> list:
        """Blessés tels que l'essaim les croit : toutes les pistes de tous les drones (révision max par clé),
        regroupées et fusionnées comme le fait chaque drone. Les blessés sauvés ne sont pas affichés."""
        merged = {}
        for d in drones:
            for k, o in d._brain.world.objects.items():
                if o.kind == ObjKind.WOUNDED and (k not in merged or o.rev > merged[k].rev):
                    merged[k] = o
        spots = []
        for o in fuse_tracks(list(merged.values())):
            if o.state in _W_COLOR:
                cls = {d._brain.world.motion_class(k) for d in drones for k in o.sources if k[0] == d._brain.me}
                c = "moving" if "moving" in cls else "normal"
                spots.append(_wounded_spot(o, c, self._brush))
        return spots

    @staticmethod
    def _true_wounded(drones):
        for d in drones:
            pg = d.playground
            if pg is not None:
                from swarm_rescue.simulation.elements.wounded_person import WoundedPerson
                pts = [np.array(e.position) for e in pg.elements if isinstance(e, WoundedPerson) and not e.removed]
                return np.array(pts).reshape(-1, 2)
        return np.zeros((0, 2))

    def _draw_drone(self, panel: _Panel, d, t: int = -1) -> None:
        b = d._brain
        w = b.world
        view = w.map.view()
        panel.img.setImage(_index(view), autoLevels=False)
        letter, col = self._role(d)
        pose = b.ekf.pose()
        panel.est.setData(pos=[pose.pos], pen=[self._pen(col)])
        panel.truth.setData(pos=[d.true_position()] if not d.removed else [])
        if b.route is not None and len(b.route.pts):
            panel.routes.setData(b.route.pts[:, 0], b.route.pts[:, 1])
        else:
            panel.routes.setData([], [])
        tgt = b.mission.target
        panel.targets.setData([{"pos": tgt, "pen": self._pen(col)}] if tgt is not None else [])
        spots = []
        for o in w.objects_view():
            if o.kind == ObjKind.WOUNDED and o.state in _W_COLOR:
                spots.append(_wounded_spot(o, w.wounded_class(o), self._brush))
            elif o.kind == ObjKind.RESCUE_CENTER:
                spots.append({"pos": o.pos, "brush": self._brush(_RESCUE_RGB), "symbol": "s"})
        panel.objects.setData(spots)
        sub = view[:w.map.w0, :w.map.h0]
        known = float(np.mean((sub >= OCC_THR) | (sub <= FREE_THR)))
        err = float(np.linalg.norm(pose.pos - d.true_position())) if not d.removed else float("nan")
        name = "MORT" if d.removed else _ROLE.get(b.mission.kind, ("?", None, "?"))[2]
        panel.plot.setTitle(f"<span style='color:rgb{col}'>D{d.identifier} {letter}</span> {name} | "
                            f"carte {100 * known:.0f}% | err pose {err:.0f}px | pv {d.drone_health}"
                            + (f" | pas {t}" if t >= 0 else ""), size="8pt")
