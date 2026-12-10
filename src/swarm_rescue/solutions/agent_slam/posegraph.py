"""Graphe de poses (README § 5.4, 5.5).

Variables :
  - un nœud par pose retenue (tous les `node_period` pas) : (x, y, th) dans le repère GLOBAL ;
  - biais du GPS (bx, by) sur chaque nœud qui a un GPS, biais de la boussole bth sur chaque nœud qui a une boussole.
Facteurs :
  - relatif entre deux nœuds (mouvement mesuré dans le repère local : prévision + recalage), ou fermeture de boucle
    (recalage sur une ancienne sous-carte), avec pondération robuste (Cauchy) pour les fermetures ;
  - GPS : gps = position + biais (bruit blanc résiduel faible) ; boussole : idem pour le cap ;
  - position absolue d'un nœud donnée par un autre drone (`priors`, étape 4d) : sa sous-carte recalée sur la mienne,
    placée par son propre graphe (ancré à son GPS, biais indépendant du mien) ; pondération robuste (Cauchy) ;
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
        self.priors: list = []   # [index de nœud, cible (3,), info 3x3] : positions absolues venues d'autres drones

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
    def optimize(self, iters: int = 4, window: int = 0) -> None:
        """Gauss-Newton creux ; assemblage vectorisé par type de facteur (blocs JᵀWJ par einsum).

        `window` > 0 : seuls les `window` derniers nœuds (et leurs biais) bougent ; les plus anciens sont fixés, mais les
        facteurs qui les relient à la fenêtre comptent (une fermeture de boucle sur un vieux nœud recale le présent sur
        la vieille carte). Coût borné quelle que soit la durée de la partie."""
        p = self.p
        N = len(self.nodes)
        if N < 2:
            return
        n0 = max(0, N - window) if window else 0
        nf = N - n0
        gps_all = np.array(sorted(self.bg), int)
        cmp_all = np.array(sorted(self.bc), int)
        g_free = gps_all[gps_all >= n0]
        c_free = cmp_all[cmp_all >= n0]
        off_g = 3 * nf
        off_c = off_g + 2 * len(g_free)
        nv = off_c + len(c_free)
        gpos = {int(k): off_g + 2 * q for q, k in enumerate(g_free)}
        cpos = {int(k): off_c + q for q, k in enumerate(c_free)}

        def nid(k):
            k = np.asarray(k, int)
            return np.where(k >= n0, 3 * (k - n0), -1)

        E = [e for e in self.edges if e.i >= n0 or e.j >= n0]
        ei = np.array([e.i for e in E], int)
        ej = np.array([e.j for e in E], int)
        ez = np.array([e.z for e in E], float).reshape(-1, 3)
        einfo = np.array([e.info for e in E], float).reshape(-1, 3, 3)
        erob = np.array([e.robust for e in E], bool)

        def chain(all_nodes, free):
            """Nœud précédent de la chaîne de biais (éventuellement fixé, avant la fenêtre ; -1 : premier)."""
            prev = []
            for k in free:
                q = int(np.searchsorted(all_nodes, k))
                prev.append(int(all_nodes[q - 1]) if q > 0 else -1)
            return np.array(prev, int)
        g_prev = chain(gps_all, g_free)
        c_prev = chain(cmp_all, c_free)

        for _ in range(iters):
            X = np.array([n.x for n in self.nodes])
            rows, cols, vals = [], [], []
            b = np.zeros(nv)

            def block(idx_list, J_list, r, W):
                """idx_list[k] (F,) premier indice de la variable k (-1 : fixée), J_list[k] (F, m, dk), r (F, m),
                W (F, m, m)."""
                WJ = [np.einsum("fab,fbc->fac", W, J) for J in J_list]
                Wr = np.einsum("fab,fb->fa", W, r)
                for ia, Ja in zip(idx_list, J_list):
                    ma = ia >= 0
                    if not ma.any():
                        continue
                    da = Ja.shape[2]
                    np.add.at(b, ia[ma, None] + np.arange(da)[None, :], np.einsum("fma,fm->fa", Ja[ma], Wr[ma]))
                    for kb, (ib, Jb) in enumerate(zip(idx_list, J_list)):
                        m = ma & (ib >= 0)
                        if not m.any():
                            continue
                        db = Jb.shape[2]
                        blk = np.einsum("fma,fmb->fab", Ja[m], WJ[kb][m])
                        rr = np.broadcast_to(ia[m, None, None] + np.arange(da)[None, :, None], blk.shape)
                        cc = np.broadcast_to(ib[m, None, None] + np.arange(db)[None, None, :], blk.shape)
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
                block([nid(ei), nid(ej)], [Ji, Jj], r, W)
            if len(g_free):
                G = len(g_free)
                bg = np.array([self.bg[int(k)] for k in g_free])
                z = np.array([self.nodes[int(k)].gps for k in g_free])
                r = X[g_free, :2] + bg - z
                Jx = np.zeros((G, 2, 3))
                Jx[:, 0, 0] = Jx[:, 1, 1] = 1.0
                Jb = np.broadcast_to(np.eye(2), (G, 2, 2)).copy()
                bi = np.array([gpos[int(k)] for k in g_free])
                block([nid(g_free), bi], [Jx, Jb], r, np.broadcast_to(np.eye(2) / p.gps_meas_sigma_graph ** 2, (G, 2, 2)))
                first = g_prev < 0
                if first.any():                                # a priori sur le premier biais de la partie
                    block([bi[first]], [Jb[first]], bg[first],
                          np.broadcast_to(np.eye(2) / p.gps_sigma ** 2, (int(first.sum()), 2, 2)))
                m = ~first
                if m.any():
                    n_ = np.array([max(self.nodes[int(k)].gps_n, 1) for k in g_free[m]], float)
                    f = p.gps_phi ** n_
                    var = p.gps_sigma ** 2 * np.maximum(1 - f * f, 1e-4)
                    bprev = np.array([self.bg[int(k)] for k in g_prev[m]])
                    r = bg[m] - f[:, None] * bprev
                    iprev = np.array([gpos.get(int(k), -1) for k in g_prev[m]])
                    Jp = -f[:, None, None] * np.eye(2)[None]
                    block([iprev, bi[m]], [Jp, Jb[m]], r, np.eye(2)[None] / var[:, None, None])
            if len(c_free):
                C = len(c_free)
                bc = np.array([self.bc[int(k)] for k in c_free])
                z = np.array([self.nodes[int(k)].compass for k in c_free])
                r = wrap(X[c_free, 2] + bc - z)[:, None]
                Jx = np.zeros((C, 1, 3))
                Jx[:, 0, 2] = 1.0
                Jb = np.ones((C, 1, 1))
                ci = np.array([cpos[int(k)] for k in c_free])
                block([nid(c_free), ci], [Jx, Jb], r, np.full((C, 1, 1), 1.0 / p.compass_meas_sigma_graph ** 2))
                first = c_prev < 0
                if first.any():
                    block([ci[first]], [Jb[first]], bc[first, None],
                          np.full((int(first.sum()), 1, 1), 1.0 / p.compass_sigma ** 2))
                m = ~first
                if m.any():
                    n_ = np.array([max(self.nodes[int(k)].cmp_n, 1) for k in c_free[m]], float)
                    f = p.compass_phi ** n_
                    var = p.compass_sigma ** 2 * np.maximum(1 - f * f, 1e-4)
                    bprev = np.array([self.bc[int(k)] for k in c_prev[m]])
                    r = (bc[m] - f * bprev)[:, None]
                    iprev = np.array([cpos.get(int(k), -1) for k in c_prev[m]])
                    block([iprev, ci[m]], [-f[:, None, None], Jb[m]], r, (1.0 / var)[:, None, None])
            P_ = [q for q in self.priors if q[0] >= n0]
            if P_:                                             # positions données par d'autres drones (Cauchy)
                pk = np.array([q[0] for q in P_], int)
                r = X[pk] - np.array([q[1] for q in P_], float)
                r[:, 2] = wrap(r[:, 2])
                W = np.array([q[2] for q in P_], float)
                m2 = np.einsum("fa,fab,fb->f", r, W, r)
                W = W / (1.0 + m2 / p.loop_cauchy ** 2)[:, None, None]
                block([nid(pk)], [np.broadcast_to(np.eye(3), (len(P_), 3, 3)).copy()], r, W)
            if n0 == 0:   # jauge : a priori faible sur le premier nœud (sans GPS ni boussole, sinon singulier)
                block([np.array([0])], [np.eye(3)[None]], (X[0] - self.nodes[0].local)[None],
                      np.diag((1e-4, 1e-4, 1e-2))[None])
            rows.append(np.arange(nv))
            cols.append(np.arange(nv))
            vals.append(np.full(nv, 1e-6))
            H = coo_matrix((np.concatenate(vals), (np.concatenate(rows), np.concatenate(cols))), shape=(nv, nv)).tocsc()
            d = -spsolve(H, b)
            for k in range(n0, N):
                n = self.nodes[k]
                n.x = n.x + d[3 * (k - n0):3 * (k - n0) + 3]
                n.x[2] = wrap(n.x[2])
            for k in g_free:
                self.bg[int(k)] = self.bg[int(k)] + d[gpos[int(k)]:gpos[int(k)] + 2]
            for k in c_free:
                self.bc[int(k)] = self.bc[int(k)] + d[cpos[int(k)]]
            if np.abs(d[:3 * nf]).max() < 1e-3:
                break
        self.n_opt += 1

    def loop_residual(self, e: Edge) -> float:
        """Écart (Mahalanobis²) d'une fermeture de boucle à l'estimation courante : grand = la vieille carte doit bouger."""
        r = relative(self.nodes[e.i].x, self.nodes[e.j].x) - e.z
        r[2] = wrap(r[2])
        return float(r @ e.info @ r)
