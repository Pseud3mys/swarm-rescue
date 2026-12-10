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
        """Gauss-Newton creux ; assemblage vectorisé par type de facteur (blocs JᵀWJ par einsum)."""
        p = self.p
        N = len(self.nodes)
        if N < 2:
            return
        gps_nodes = np.array(sorted(self.bg), int)
        cmp_nodes = np.array(sorted(self.bc), int)
        gidx = {int(k): 3 * N + 2 * q for q, k in enumerate(gps_nodes)}
        off = 3 * N + 2 * len(gps_nodes)
        cidx = {int(k): off + q for q, k in enumerate(cmp_nodes)}
        nv = off + len(cmp_nodes)
        E = self.edges
        ei = np.array([e.i for e in E], int)
        ej = np.array([e.j for e in E], int)
        ez = np.array([e.z for e in E], float).reshape(-1, 3)
        einfo = np.array([e.info for e in E], float).reshape(-1, 3, 3)
        erob = np.array([e.robust for e in E], bool)
        for _ in range(iters):
            X = np.array([n.x for n in self.nodes])
            rows, cols, vals = [], [], []
            b = np.zeros(nv)

            def block(idx_list, J_list, r, W):
                """Facteurs vectorisés : idx_list[k] (F,) premier indice de la variable k, J_list[k] (F, m, dk),
                r (F, m), W (F, m, m)."""
                WJ = [np.einsum("fab,fbc->fac", W, J) for J in J_list]
                Wr = np.einsum("fab,fb->fa", W, r)
                for ka, (ia, Ja) in enumerate(zip(idx_list, J_list)):
                    da = Ja.shape[2]
                    np.add.at(b, ia[:, None] + np.arange(da)[None, :], np.einsum("fma,fm->fa", Ja, Wr))
                    for kb, (ib, Jb) in enumerate(zip(idx_list, J_list)):
                        db = Jb.shape[2]
                        blk = np.einsum("fma,fmb->fab", Ja, WJ[kb])
                        rr = ia[:, None, None] + np.arange(da)[None, :, None] + 0 * np.arange(db)[None, None, :]
                        cc = ib[:, None, None] + 0 * np.arange(da)[None, :, None] + np.arange(db)[None, None, :]
                        rows.append(rr.ravel())
                        cols.append(cc.ravel())
                        vals.append(blk.ravel())

            if len(E):
                xi, xj = X[ei], X[ej]
                c, s = np.cos(xi[:, 2]), np.sin(xi[:, 2])
                dx, dy = xj[:, 0] - xi[:, 0], xj[:, 1] - xi[:, 1]
                h = np.stack((c * dx + s * dy, -s * dx + c * dy, wrap(xj[:, 2] - xi[:, 2])), 1)
                r = h - ez
                r[:, 2] = wrap(r[:, 2])
                F = len(E)
                Ji = np.zeros((F, 3, 3))
                Ji[:, 0, 0], Ji[:, 0, 1], Ji[:, 0, 2] = -c, -s, -s * dx + c * dy
                Ji[:, 1, 0], Ji[:, 1, 1], Ji[:, 1, 2] = s, -c, -c * dx - s * dy
                Ji[:, 2, 2] = -1.0
                Jj = np.zeros((F, 3, 3))
                Jj[:, 0, 0], Jj[:, 0, 1] = c, s
                Jj[:, 1, 0], Jj[:, 1, 1] = -s, c
                Jj[:, 2, 2] = 1.0
                W = einfo.copy()
                if erob.any():                                 # Cauchy (IRLS) sur les fermetures de boucle
                    m2 = np.einsum("fa,fab,fb->f", r, einfo, r)
                    W[erob] /= (1.0 + m2[erob] / p.loop_cauchy ** 2)[:, None, None]
                block([3 * ei, 3 * ej], [Ji, Jj], r, W)
            if len(gps_nodes):
                G = len(gps_nodes)
                bg = np.array([self.bg[int(k)] for k in gps_nodes])
                z = np.array([self.nodes[int(k)].gps for k in gps_nodes])
                r = X[gps_nodes, :2] + bg - z
                Jx = np.zeros((G, 2, 3))
                Jx[:, 0, 0] = Jx[:, 1, 1] = 1.0
                Jb = np.broadcast_to(np.eye(2), (G, 2, 2)).copy()
                bi = np.array([gidx[int(k)] for k in gps_nodes])
                block([3 * gps_nodes, bi], [Jx, Jb], r, np.broadcast_to(np.eye(2) / p.gps_meas_sigma_graph ** 2, (G, 2, 2)))
                block([bi[:1]], [Jb[:1]], bg[:1], (np.eye(2) / p.gps_sigma ** 2)[None])
                if G > 1:
                    n_ = np.array([max(self.nodes[int(k)].gps_n, 1) for k in gps_nodes[1:]], float)
                    f = p.gps_phi ** n_
                    var = p.gps_sigma ** 2 * np.maximum(1 - f * f, 1e-4)
                    r = bg[1:] - f[:, None] * bg[:-1]
                    Jp = -f[:, None, None] * np.eye(2)[None]
                    block([bi[:-1], bi[1:]], [Jp, Jb[1:]], r, np.eye(2)[None] / var[:, None, None])
            if len(cmp_nodes):
                C = len(cmp_nodes)
                bc = np.array([self.bc[int(k)] for k in cmp_nodes])
                z = np.array([self.nodes[int(k)].compass for k in cmp_nodes])
                r = wrap(X[cmp_nodes, 2] + bc - z)[:, None]
                Jx = np.zeros((C, 1, 3))
                Jx[:, 0, 2] = 1.0
                Jb = np.ones((C, 1, 1))
                ci = np.array([cidx[int(k)] for k in cmp_nodes])
                block([3 * cmp_nodes, ci], [Jx, Jb], r,
                      np.full((C, 1, 1), 1.0 / p.compass_meas_sigma_graph ** 2))
                block([ci[:1]], [Jb[:1]], bc[:1, None], np.full((1, 1, 1), 1.0 / p.compass_sigma ** 2))
                if C > 1:
                    n_ = np.array([max(self.nodes[int(k)].cmp_n, 1) for k in cmp_nodes[1:]], float)
                    f = p.compass_phi ** n_
                    var = p.compass_sigma ** 2 * np.maximum(1 - f * f, 1e-4)
                    r = (bc[1:] - f * bc[:-1])[:, None]
                    block([ci[:-1], ci[1:]], [-f[:, None, None], Jb[1:]], r, (1.0 / var)[:, None, None])
            # jauge : a priori faible sur le premier nœud (sans GPS ni boussole, sinon le système est singulier)
            block([np.array([0])], [np.eye(3)[None]], (X[0] - self.nodes[0].local)[None],
                  np.diag((1e-4, 1e-4, 1e-2))[None])
            rows.append(np.arange(nv))
            cols.append(np.arange(nv))
            vals.append(np.full(nv, 1e-6))
            H = coo_matrix((np.concatenate(vals), (np.concatenate(rows), np.concatenate(cols))), shape=(nv, nv)).tocsc()
            dx = -spsolve(H, b)
            for k, n in enumerate(self.nodes):
                n.x = n.x + dx[3 * k:3 * k + 3]
                n.x[2] = wrap(n.x[2])
            for k in gps_nodes:
                self.bg[int(k)] = self.bg[int(k)] + dx[gidx[int(k)]:gidx[int(k)] + 2]
            for k in cmp_nodes:
                self.bc[int(k)] = self.bc[int(k)] + dx[cidx[int(k)]]
            if np.abs(dx[:3 * N]).max() < 1e-3:
                break
        self.n_opt += 1
