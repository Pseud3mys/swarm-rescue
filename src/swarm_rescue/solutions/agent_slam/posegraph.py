"""Graphe de poses (README § 5.4, 5.5).

Variables :
  - un nœud par pose retenue (tous les `node_period` pas) : (x, y, th) dans le repère GLOBAL ;
  - biais du GPS (bx, by) sur chaque nœud qui a un GPS, biais de la boussole bth sur chaque nœud qui a une boussole.
Facteurs :
  - relatif entre deux nœuds (mouvement mesuré dans le repère local : prévision + recalage), ou fermeture de boucle
    (recalage sur une ancienne sous-carte), avec pondération robuste (Cauchy) pour les fermetures ;
  - GPS : gps = position + biais (bruit blanc résiduel faible) ; boussole : idem pour le cap ;
  - biais AR(1) entre deux nœuds successifs du même capteur : b_j = phi^n b_i + bruit, n = pas où le capteur marchait
    entre les deux (le biais est gelé quand il est coupé) ; a priori sur le premier biais.
C'est le modèle exact du simulateur : le graphe moyenne le biais au lieu de le subir.

Résolution : Gauss-Newton creux (scipy), quelques itérations, départ de l'estimation courante.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Optional

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.linalg import spsolve


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def compose(a, b):
    """a ∘ b (poses (x, y, th))."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return np.array((a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap(a[2] + b[2])))


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return np.array((-c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2]))


def relative(a, b):
    """a^-1 ∘ b : pose de b vue depuis a."""
    return compose(inverse(a), b)


@dataclass
class Edge:
    i: int
    j: int
    z: np.ndarray            # a^-1 ∘ b mesuré
    info: np.ndarray         # 3x3
    robust: bool = False     # fermeture de boucle : pondération de Cauchy
    kind: str = "seq"


@dataclass
class Node:
    t: int
    local: np.ndarray        # pose dans le repère local à la création
    x: np.ndarray            # pose globale (estimée)
    gps: Optional[np.ndarray] = None
    compass: Optional[float] = None
    gps_n: int = 0           # pas avec GPS depuis le nœud GPS précédent
    cmp_n: int = 0
    bgps: Optional[int] = None   # index de la variable de biais (dans le vecteur d'état)
    bcmp: Optional[int] = None


class PoseGraph:
    def __init__(self, p):
        self.p = p
        self.nodes: list[Node] = []
        self.edges: list[Edge] = []
        self.n_opt = 0
        self.bg = {}             # index de nœud -> valeur courante du biais GPS (2,)
        self.bc = {}             # index de nœud -> biais boussole

    # ------------------------------------------------------------------ construction
    def add_node(self, t, local, x0, gps=None, compass=None, gps_n=0, cmp_n=0) -> int:
        n = Node(t, np.asarray(local, float), np.asarray(x0, float), gps, compass, gps_n, cmp_n)
        self.nodes.append(n)
        k = len(self.nodes) - 1
        if gps is not None:
            prev = self._last_with(k, "gps")
            self.bg[k] = self.bg[prev] * self.p.gps_phi ** gps_n if prev is not None else np.zeros(2)
        if compass is not None:
            prev = self._last_with(k, "compass")
            self.bc[k] = self.bc[prev] * self.p.compass_phi ** cmp_n if prev is not None else 0.0
        return k

    def _last_with(self, k, what):
        for i in range(k - 1, -1, -1):
            if getattr(self.nodes[i], what) is not None:
                return i
        return None

    def add_edge(self, i, j, z, info, robust=False, kind="seq") -> None:
        self.edges.append(Edge(i, j, np.asarray(z, float), np.asarray(info, float), robust, kind))

    # ------------------------------------------------------------------ optimisation
    def optimize(self, iters: int = 4) -> None:
        p = self.p
        N = len(self.nodes)
        if N < 2:
            return
        gidx = {k: 3 * N + 2 * q for q, k in enumerate(sorted(self.bg))}
        off = 3 * N + 2 * len(gidx)
        cidx = {k: off + q for q, k in enumerate(sorted(self.bc))}
        nv = off + len(cidx)
        gps_nodes = sorted(self.bg)
        cmp_nodes = sorted(self.bc)
        for _ in range(iters):
            rows, cols, vals, b = [], [], [], np.zeros(nv)

            def add(idx, J, r, W):
                """Ajoute JᵀWJ et JᵀWr (J : liste de blocs par variable)."""
                for a, (ia, Ja) in enumerate(zip(idx, J)):
                    b[ia:ia + Ja.shape[1]] += Ja.T @ W @ r
                    for (ib, Jb) in zip(idx, J):
                        blk = Ja.T @ W @ Jb
                        rr, cc = np.meshgrid(np.arange(ia, ia + Ja.shape[1]), np.arange(ib, ib + Jb.shape[1]),
                                             indexing="ij")
                        rows.append(rr.ravel())
                        cols.append(cc.ravel())
                        vals.append(blk.ravel())

            # facteurs relatifs
            for e in self.edges:
                xi, xj = self.nodes[e.i].x, self.nodes[e.j].x
                c, s = math.cos(xi[2]), math.sin(xi[2])
                dx, dy = xj[0] - xi[0], xj[1] - xi[1]
                h = np.array((c * dx + s * dy, -s * dx + c * dy, wrap(xj[2] - xi[2])))
                r = h - e.z
                r[2] = wrap(r[2])
                Ji = np.array(((-c, -s, -s * dx + c * dy), (s, -c, -c * dx - s * dy), (0, 0, -1.0)))
                Jj = np.array(((c, s, 0), (-s, c, 0), (0, 0, 1.0)))
                W = e.info
                if e.robust:                                   # Cauchy (IRLS)
                    m2 = float(r @ W @ r)
                    W = W / (1.0 + m2 / p.loop_cauchy ** 2)
                add([3 * e.i, 3 * e.j], [Ji, Jj], r, W)
            # GPS et biais
            prev = None
            for k in gps_nodes:
                n = self.nodes[k]
                bi = gidx[k]
                r = n.x[:2] + self.bg[k] - n.gps
                add([3 * k, bi], [np.array(((1, 0, 0), (0, 1, 0.0))), np.eye(2)], r,
                    np.eye(2) / p.gps_meas_sigma_graph ** 2)
                if prev is None:
                    add([bi], [np.eye(2)], self.bg[k], np.eye(2) / p.gps_sigma ** 2)
                else:
                    f = p.gps_phi ** max(n.gps_n, 1)
                    var = p.gps_sigma ** 2 * max(1 - f * f, 1e-4)
                    r = self.bg[k] - f * self.bg[prev]
                    add([gidx[prev], bi], [-f * np.eye(2), np.eye(2)], r, np.eye(2) / var)
                prev = k
            prev = None
            for k in cmp_nodes:
                n = self.nodes[k]
                ci = cidx[k]
                r = np.array([wrap(n.x[2] + self.bc[k] - n.compass)])
                add([3 * k, ci], [np.array(((0, 0, 1.0),)), np.eye(1)], r,
                    np.eye(1) / p.compass_meas_sigma_graph ** 2)
                if prev is None:
                    add([ci], [np.eye(1)], np.array([self.bc[k]]), np.eye(1) / p.compass_sigma ** 2)
                else:
                    f = p.compass_phi ** max(n.cmp_n, 1)
                    var = p.compass_sigma ** 2 * max(1 - f * f, 1e-4)
                    r = np.array([self.bc[k] - f * self.bc[prev]])
                    add([cidx[prev], ci], [-f * np.eye(1), np.eye(1)], r, np.eye(1) / var)
                prev = k
            # jauge : a priori faible sur le premier nœud (sans GPS ni boussole, sinon le système est singulier)
            add([0], [np.eye(3)], self.nodes[0].x - self.nodes[0].local, np.diag((1e-4, 1e-4, 1e-2)))
            H = coo_matrix((np.concatenate(vals), (np.concatenate(rows), np.concatenate(cols))), shape=(nv, nv)).tocsc()
            H = H + coo_matrix((np.full(nv, 1e-6), (np.arange(nv), np.arange(nv))), shape=(nv, nv)).tocsc()
            dx = -spsolve(H, b)
            for k, n in enumerate(self.nodes):
                n.x = n.x + dx[3 * k:3 * k + 3]
                n.x[2] = wrap(n.x[2])
            for k in gps_nodes:
                self.bg[k] = self.bg[k] + dx[gidx[k]:gidx[k] + 2]
            for k in cmp_nodes:
                self.bc[k] = self.bc[k] + dx[cidx[k]]
            if np.abs(dx[:3 * N]).max() < 1e-3:
                break
        self.n_opt += 1
