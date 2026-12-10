"""Variante RESTREINTE du modèle réel : les mêmes règles, avec seulement ce que le vrai agent saura (2026-12-10).

    python perf/modele_restreint.py                       # V8, V9mf2, puis les deux restreintes (radio 250)
    python perf/modele_restreint.py --sans retard         # lever une restriction (connu, retard, pistes)
    python perf/modele_restreint.py --versions V9mf3 --seul   # restreintes seulement (2 parties à la fois par défaut)

Tout est ici : rien n'est modifié dans perf/modele/. Restrictions :
  connu   arbre depuis la base et distances de décision sur les seules cases vues par le groupe ; une branche est finie
          quand il n'y reste ni frontière ni rond à confirmer (au lieu de « moins de 20 cases pas vues ») ; pas de
          chemin critique (tb=0 : il faut le nombre de cases inconnues) ; le blessé posé ne dit rien (rmsg=0).
  retard  l'état des autres et les blessés arrivent avec LAT_ETAT pas de retard, la carte avec LAT_CARTE ; chaque
          drone refait la décision du groupe avec ses données et n'en applique que SA part.
  pistes  un blessé n'a pas de numéro : posé ailleurs, c'est un nouveau blessé pour qui n'a pas su ; l'ancienne place
          reste dans sa liste tant que personne ne l'a revue.
Ce qui reste idéalisé : les déplacements suivent les vrais chemins ; la route d'un blessé annoncé est connue ; la
distance vers un point pas encore sur ma carte (cible d'un coéquipier, surtout pour les postes) est la vraie ; la garde
« moins de 30 cases inconnues depuis 300 pas » de relais.py n'est pas remplacée ; pas de collisions ni de zones.
"""
from __future__ import annotations

import argparse
import collections
import os
import sys
from concurrent.futures import ProcessPoolExecutor

import cv2
import numpy as np
from scipy.sparse import diags
from scipy.sparse.csgraph import dijkstra

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import reference as R  # noqa: E402
from reference import DT, HAND, ND, ROOT, SEM  # noqa: E402

from modele import decision  # noqa: E402
from modele.monde import arena, borne, cost  # noqa: E402
from modele.partie import Partie  # noqa: E402
from modele.reglages import MAPS, P0, VERSIONS  # noqa: E402

LAT_ETAT, LAT_CARTE = 5, 40             # pas (README de agent_slam, § 10 : 2 pas par saut ; une sous-carte tous les 30)
TOUTES = ("connu", "retard", "pistes")


# ---------------------------------------------------------------------- la carte connue
class Vue:
    """La carte `base` réduite aux cases connues, pour ce que la décision lit : bdist, bpred, distances, champs."""

    def __init__(self, base, connu, stats):
        self.base, self.stats = base, stats
        self._arbre(connu)
        isolees = np.flatnonzero(connu & ~np.isfinite(self.bdist))
        if len(isolees):                            # case vue mais reliée à rien (rayons discrets) : sa route est ajoutée
            for a in isolees:
                a = int(base.bpred[a])
                while a >= 0 and not connu[a]:
                    connu[a] = True
                    a = int(base.bpred[a])
            self._arbre(connu)
        self._f = collections.OrderedDict()
        self._niv_rt = None                         # relais.py garde là les niveaux de l'arbre
        self.latt = np.arange(len(connu))           # monde.dist lit ldist[latt[a], latt[b]]
        self.ldist = self

    def _arbre(self, connu):
        k = connu.astype(np.float64)
        D = diags(k) @ self.base.g @ diags(k)
        D.eliminate_zeros()
        self.D = D.tocsr()
        src = np.flatnonzero((self.base.bdist == 0) & connu)
        self.bdist, self.bpred, _ = dijkstra(self.D, directed=False, indices=src, return_predecessors=True, min_only=True)

    def __getattr__(self, nom):                     # tout le reste (murs, positions, ce qu'on voit) : la vraie carte
        return getattr(self.base, nom)

    def field(self, c):
        if c not in self._f:
            d, p = dijkstra(self.D, directed=False, indices=c, return_predecessors=True)
            self._f[c] = (d.astype(np.float32), p.astype(np.int32))
        return self._f[c]

    def __getitem__(self, ab):                      # distance a -> b
        a, b = int(ab[0]), int(ab[1])
        if a in self._f and b not in self._f:
            a, b = b, a
        d = float(self.field(b)[0][a])
        if not np.isfinite(d):                      # position d'un autre pas encore sur ma carte
            self.stats["repli : distance hors carte connue"] += 1
            d = float(self.base.ldist[self.base.latt[a], self.base.latt[b]])
        return d


# ---------------------------------------------------------------------- la partie
class Restreinte(Partie):
    def __init__(self, Z, p, rng=250.0, seed=0, regles=TOUTES):
        if "connu" in regles:
            p = dict(p, tb=0, rmsg=0)
        super().__init__(Z, p, rng=rng, seed=seed)
        self.regles = set(regles)
        self.nw0 = self.nw
        self.reel = list(range(self.nw))            # piste -> vrai blessé
        if "pistes" in self.regles:                 # place pour les nouvelles pistes
            K = self.nw * 8
            large = lambda a, v: np.concatenate([a, np.full((self.nd, K - self.nw0), v, a.dtype)], axis=1)
            self.stat, self.gone, self.gver = large(self.stat, 0), large(self.gone, False), large(self.gver, 0)
            self.wpos, self.tsu = large(self.wpos, 0), large(self.tsu, np.inf)
            self.own_id, self.own_t = large(self.own_id, -1), large(self.own_t, np.inf)
            if self.know:
                self.kw = np.zeros((self.nd, self.nd, K), bool)
        self.histo = collections.deque(maxlen=LAT_CARTE // DT + 1)
        self.vues, self.cache = [None] * self.nd, collections.OrderedDict()

    def fini(self):
        return len(self.saved) + len(self.lostw) >= self.nw0 and self.t97 is not None

    # ------------------------------------------------------------------ radio en retard
    def mettre_en_commun(self, gs):
        if not self.regles & {"retard", "pistes"}:
            return super().mettre_en_commun(gs)
        t, last, n = self.t, self.last, self.nw
        for i in range(self.nd):
            if i not in self.dead:
                last[i][i] = (t, self.pos[i], self.st[i], self.tgt[i], self.q_of[i])
        self.histo.append((self.seen.copy(), self.stat[:, :n].copy(), self.gone[:, :n].copy(),
                           self.gver[:, :n].copy(), self.wpos[:, :n].copy(), [list(x) for x in last]))
        retard = "retard" in self.regles
        age = lambda lat: self.histo[max(len(self.histo) - 1 - (lat // DT if retard else 0), 0)]
        carte, etat = age(LAT_CARTE)[0], age(LAT_ETAT)
        _, stat, gone, gver, wpos, vieux = etat
        m = stat.shape[1]
        for g in gs:
            for i in g:
                for j in g:
                    if i == j:
                        continue
                    self.seen[i] |= carte[j]
                    self.stat[i, :m] = np.maximum(self.stat[i, :m], stat[j])
                    plus = gver[j] > self.gver[i, :m]
                    egal = gver[j] == self.gver[i, :m]
                    self.gone[i, :m] = np.where(plus, gone[j], self.gone[i, :m] | (egal & gone[j]))
                    self.wpos[i, :m] = np.where(plus, wpos[j], self.wpos[i, :m])
                    self.gver[i, :m] = np.maximum(self.gver[i, :m], gver[j])
                    for k in range(self.nd):
                        if vieux[j][k][0] > last[i][k][0]:
                            last[i][k] = vieux[j][k]
        if self.know:
            for g in gs:
                for i in g:
                    self.ks[i, i] = self.seen[i]
                    self.kw[i, i] = self.stat[i] == 2
        self.tsu[(self.stat == 2) & np.isinf(self.tsu)] = t

    # ------------------------------------------------------------------ pistes
    def deposer(self, i):
        if "pistes" not in self.regles or self.nw >= self.stat.shape[1]:
            return super().deposer(i)
        q, c, k, t = self.q_of[i], self.pos[i], self.nw, self.t
        self.nw = k + 1
        self.W.append(c)                            # l'ancienne piste reste « prise » : la revoir vide l'efface
        self.wcell = set(self.W)
        self.near.append(np.isin(np.arange(self.N), self.Z.see(c, SEM)))
        self.reel.append(self.reel[q])
        self.found[k], self.finder[k] = self.found[q], self.finder[q]
        self.stat[i, k], self.tsu[i, k] = 2, t
        self.wpos[:, k] = c
        self.st[i], self.q_of[i], self.tgt[i], self.busy[i] = "IDLE", None, c, t + HAND
        self.gkey = None
        self.stats["relais topo : déposes"] += 1

    # ------------------------------------------------------------------ décision
    def vue(self, i):
        """Carte connue du drone i (partagée entre ceux qui ont les mêmes cases)."""
        s = self.seen[i]
        n = int(s.sum())
        base = self.ar
        qs = np.flatnonzero((self.stat[i, :self.nw] >= 1) & ~self.gone[i, :self.nw])
        cibles = [int(self.wpos[i, q]) for q in qs]
        old = self.vues[i]
        if old is not None and old[1].base is base and n == old[0] and all(np.isfinite(old[1].bdist[c]) for c in cibles):
            return old[1]                           # une carte ne perd jamais de cases : même nombre = même carte
        cle = (s.tobytes(), tuple(cibles), id(base))
        v = self.cache.get(cle)
        if v is None:
            nx, ny = base.nx, base.ny
            connu = (cv2.dilate(s.reshape(nx, ny).astype(np.uint8), np.ones((3, 3), np.uint8)) > 0).ravel() & base.reach
            for c in cibles:                        # la route d'un blessé annoncé avant sa carte
                a = c
                while a >= 0 and not connu[a]:
                    connu[a] = True
                    a = int(base.bpred[a])
            v = self.cache[cle] = Vue(base, connu, self.stats)
            self.stats["arbre connu refait"] += 1
            if len(self.cache) > 20:
                self.cache.popitem(last=False)
        self.vues[i] = (n, v)
        return v

    def une_decision(self, g):
        base, p = self.ar, self.p
        if "connu" in self.regles:
            self.ar = self.vue(g[0])
        decision.decide(self, g)
        self.ar = base

    def decider(self, gs):
        if "retard" not in self.regles:
            for g in gs:
                self.une_decision(g)
            return
        etat = ("pos", "st", "tgt", "q_of", "relayeur")
        garde = {a: list(getattr(self, a)) for a in etat}
        dest, last = dict(self.dest), [list(x) for x in self.last]
        parts = {}
        for g in gs:
            for i in g:
                for j in g:
                    if j != i and last[i][j][2] != "DEAD":
                        _, self.pos[j], self.st[j], self.tgt[j], self.q_of[j] = last[i][j]
                self.une_decision([i] + [j for j in g if j != i])
                parts[i] = (self.st[i], self.tgt[i], self.q_of[i], self.relayeur[i], self.dest.get(i))
                for a in etat:
                    getattr(self, a)[:] = garde[a]
                self.dest = dict(dest)
                self.last = [list(x) for x in last]
        for i, (st, tgt, q, rel, d) in parts.items():
            self.st[i], self.tgt[i], self.q_of[i], self.relayeur[i] = st, tgt, q, rel
            if d is None:
                self.dest.pop(i, None)
            else:
                self.dest[i] = d


def relais_restreint(vrai):
    """relais.py avec une branche finie quand elle n'a plus ni frontière ni rond (son option fbr, pour le relais seul :
    l'exploration ne la voit pas)."""
    def f(P, g, pred=None):
        if "connu" not in getattr(P, "regles", ()):
            return vrai(P, g, pred)
        p = P.p
        P.p = dict(p, fbr=1)
        try:
            vrai(P, g, pred)
        finally:
            P.p = p
    return f


decision.relais = relais_restreint(decision.relais)


# ---------------------------------------------------------------------- boucle et mesures
def jouer(P):
    """Comme partie.run, avec en plus : changements de mission et drones sur le même blessé."""
    Z = P.Z
    while not P.fini() and P.t < Z.limit:
        event = P.capter()
        gs, _ = P.groups()
        P.mettre_en_commun(gs)
        st, pos, tgt = P.st, P.pos, P.tgt
        if event or gs != P.gkey or any(st[i] == "EXPLORE" and pos[i] == tgt[i] for i in range(P.nd)) \
                or any(P.busy[i] == P.t for i in range(P.nd)):
            avant = list(st)
            if isinstance(P, Restreinte):
                P.decider(gs)
            else:
                for g in gs:
                    decision.decide(P, g)
            P.stats["~bascules explorer / blessé"] += sum(
                1 for a, b in zip(avant, st) if {a, b} == {"EXPLORE", "GOTO_WOUNDED"})
        P.gkey = gs
        P.suivre_affectations()
        reel = getattr(P, "reel", None)
        sur = [reel[P.q_of[i]] if reel else P.q_of[i] for i in range(P.nd)
               if st[i] in ("GOTO_WOUNDED", "CARRY", "PORTE") and P.q_of[i] is not None]
        P.stats["~pas-drones en doublon sur un blessé"] += DT * (len(sur) - len(set(sur)))
        avant = [(st[i], P.q_of[i]) for i in range(P.nd)]
        P.bouger()
        P.stats["~trajets vers un blessé déjà parti"] += sum(
            1 for i in range(P.nd) if avant[i][0] == "GOTO_WOUNDED" and st[i] == "IDLE")
        P.t += DT
    return P.resultat()


_A = {}


def job(a):
    nom, carte, seed, regles = a
    if carte not in _A:
        _A[carte] = arena(carte)
    ar = _A[carte]
    p = dict(P0, **VERSIONS[nom])
    P = Restreinte(ar, p, seed=seed, regles=regles) if regles else Partie(ar, p, seed=seed)
    r = jouer(P)
    s = r["saved"].values()
    last = max(s) if len(r["saved"]) == len(ar.wounded) else 1.2 * ar.limit
    return dict(ratio=last / borne(ar)[0], last=last, note=cost(ar, r), score=r["score"], manque=len(ar.wounded) - len(r["saved"]),
                stats=r["stats"])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("maps", nargs="*")
    ap.add_argument("--versions", nargs="*", default=["V8", "V9mf2"])
    ap.add_argument("--sans", nargs="*", default=[], choices=TOUTES, help="restrictions levées")
    ap.add_argument("--seeds", type=int, default=3)
    ap.add_argument("--seul", action="store_true", help="sans les parties normales (déjà mesurées)")
    ap.add_argument("--workers", type=int, default=2)
    a = ap.parse_args()
    os.chdir(ROOT)
    maps = a.maps or MAPS
    for m in maps:
        arena(m)
    regles = tuple(r for r in TOUTES if r not in a.sans)
    cas = ([] if a.seul else [(v, ()) for v in a.versions]) + [(v, regles) for v in a.versions]
    J = [(v, m, s, g) for v, g in cas for m in maps for s in range(a.seeds)]
    with ProcessPoolExecutor(a.workers) as ex:
        res = dict(zip(J, ex.map(job, J)))
    print(f"radio 250, {len(maps)} cartes x {a.seeds} graines ; restreint = {', '.join(regles)}\n")
    print(f"{'':22s}{'dernier/oracle':>15s}{'note':>8s}{'score':>7s}{'non sauvés':>12s}")
    for v, g in cas:
        L = [[res[v, m, s, g] for s in range(a.seeds)] for m in maps]
        O = [o for x in L for o in x]
        nom = v + (" restreint" if g else "")
        print(f"{nom:22s}{np.mean([np.mean([o['ratio'] for o in x]) for x in L]):15.3f}"
              f"{np.mean([o['note'] for o in O]):8.3f}{np.mean([o['score'] for o in O]):7.1f}{sum(o['manque'] for o in O):12d}")
    print("\nDernier ramené (pas), par carte :")
    for m in maps:
        print(f"  {m:28s}" + "".join(f"  {v}{' r' if g else ''} {np.mean([res[v, m, s, g]['last'] for s in range(a.seeds)]):5.0f}"
                                     for v, g in cas))
    cles = ["~bascules explorer / blessé", "~pas-drones en doublon sur un blessé", "~trajets vers un blessé déjà parti",
            "relais topo : déposes", "repli : distance hors carte connue", "arbre connu refait"]
    print("\nPar partie :")
    for v, g in cas:
        O = [res[v, m, s, g] for m in maps for s in range(a.seeds)]
        print(f"  {v + (' restreint' if g else ''):22s}"
              + ", ".join(f"{k.lstrip('~')} {np.mean([o['stats'].get(k, 0) for o in O]):.0f}" for k in cles))


if __name__ == "__main__":
    main()
