"""Une partie : l'état de l'essaim et la boucle pas à pas (capteurs, radio, décisions, déplacements, mort).

Mesures propres au modèle (en plus du sauvetage) :
  temps de chaque blessé = découverte + latence d'information + attente + aller + retour
    découverte  pas où quelqu'un le voit (sémantique)
    latence     jusqu'à ce que le drone qui l'a porté le sache (0 s'il l'a trouvé lui-même)
    attente     jusqu'à ce que ce drone parte le chercher (occupé ailleurs, ou décision de le laisser)
    aller       jusqu'à la prise ;   retour : jusqu'à la dépose (incompressible)
  cohésion : taille moyenne du groupe radio d'un drone, âge moyen de ce qu'un drone sait d'un autre, nombre de groupes,
             part des blessés « sus tard » (latence > TARD pas)
"""
from __future__ import annotations

import collections

import numpy as np

import reference as R
from reference import DT, HAND, ND, SEM, SPEED

from .monde import field, path, points

TARD = 100                                                  # latence d'information au-delà de laquelle un blessé est « su tard »
PARTS = ("découverte", "latence", "attente", "aller", "retour")


class Partie:
    """État d'une partie. Chaque drone i a SA carte (seen[i]), SES blessés (stat[i] : 0 inconnu, 1 rond vu au lidar,
    2 confirmé ; gone[i] : sait qu'il n'est plus là) et ce qu'il sait des autres (last[i][j] = (pas, case, mission,
    cible, blessé)). Avec la prédiction ou la navette : ce que i croit que j sait (ks : cases vues, kw : blessés)."""

    def __init__(self, Z, p, v=SPEED["mesuree"], rng=250.0, seed=0, rec=None, log=None, nd=ND):
        self.Z, self.p, self.rng, self.rec, self.log, self.nd = Z, p, rng, rec, log, nd
        self.ar = Z.open if getattr(Z, "open", None) is not None else Z      # pas de zone mortelle jusqu'au premier mort
        self.v0, self.v1, self.v2 = v
        self.N, self.nw = Z.nx * Z.ny, len(Z.wounded)
        self.jit = 1.0 + 0.04 * np.random.default_rng(seed).standard_normal(nd)    # chaque drone un peu plus ou moins rapide
        self.starts = list(Z.starts[:nd])
        self.W = [c for _, c, _ in Z.wounded]
        self.near = [np.isin(np.arange(self.N), Z.see(c, SEM)) for c in self.W]
        self.pos, self.st, self.tgt, self.q_of = list(self.starts), ["IDLE"] * nd, list(self.starts), [None] * nd
        self.acc, self.busy, self.trav = [0.0] * nd, [0] * nd, [0.0] * nd
        self.seen = np.zeros((nd, self.N), bool)
        self.stat = np.zeros((nd, self.nw), int)
        self.gone = np.zeros((nd, self.nw), bool)
        self.gver = np.zeros((nd, self.nw), int)            # version de « pris » (relais : le blessé déposé redevient libre)
        self.wpos = np.tile(np.array(self.W, int), (nd, 1))  # où le drone i croit le blessé q (déplacé par les relais) ;
                                                            # suit la version gver la plus récente qu'il connaît
        self.dest = {}                                      # relais topo (rt) : drone -> case de dépose du blessé qu'il va prendre
        self.ustable = {}                                   # relais topo (finir) : groupe -> (cases inconnues, depuis quand)
        self.msgcells = {}                                  # salles (V10) : drone -> cases de la branche finie (message)
        self.deposes = set()                                # salles (V10) : blessés posés à un croisement
        self.culog = []                                     # logcu : (pas, fin prévue des inconnus, cases inconnues)
        self.salle_explo = {}                               # salles (V10) : drone -> salle de sa dernière cible d'exploration
        self.msg = {}                                       # rmsg : blessé posé -> cases de la branche finie d'où il vient
        self.last = [[(0, self.starts[j], "IDLE", self.starts[j], None) for j in range(nd)] for _ in range(nd)]
        self.taken, self.found, self.saved = {}, {}, {}
        self.dead, self.lostw = set(), set()
        self.world, self.dup, self.fresh = np.zeros(self.N, bool), 0, 0
        self.tvu = np.full(self.N, np.inf)                   # premier pas où quelqu'un a vu la case (diagnostic)
        self.laissees = []                                  # frontières laissées : (cases inconnues, pas d'arrivée prévu)
        self.share, self.t97, self.gkey, self.t, self.tlast = collections.Counter(), None, None, 0, None
        self.nr = int(Z.reach.sum())
        self.know = bool(p.get("pred") or p.get("nav") or p.get("tb"))
        if self.know:
            self.ks = np.zeros((nd, nd, self.N), bool)
            self.kw = np.zeros((nd, nd, self.nw), bool)
        self.nav = {}                                       # navette m -> (destinataire j, case de rencontre, pas prévu)
        self.stats = collections.Counter()
        # mesures : temps de chaque blessé, cohésion
        self.tsu = np.full((nd, self.nw), np.inf)           # pas où le drone i a su le blessé q (confirmé)
        self.aff_cur = [None] * nd                          # (blessé, pas du départ) de chaque va-chercher en cours
        self.aff = {}                                       # blessé -> (porteur, pas où il est parti le chercher)
        self.coh = collections.Counter()
        self.finder = {}                                    # blessé -> drone qui l'a trouvé
        self.own_id = np.full((nd, self.nw), -1)            # tb=1 : groupe responsable d'un blessé laissé (un de ses drones)
        self.own_t = np.full((nd, self.nw), np.inf)         #        et depuis quand (le plus ancien l'emporte)
        self.nn, self.ne = np.zeros(nd), np.zeros(nd)
        self.relayeur = [False] * nd                        # relais : porteur qui explorait (il confiera son blessé)       # cases nouvelles (pour lui) et pas passés à explorer, par drone
        self.wcell = set(self.W)

    # ------------------------------------------------------------------ radio
    def groups(self):
        """Groupes reliés (de proche en proche, à rng px au plus) et matrice des liens."""
        P = np.array([self.ar.px[c] for c in self.pos], float)
        A = np.hypot(P[:, None, 0] - P[None, :, 0], P[:, None, 1] - P[None, :, 1]) <= self.rng
        A[list(self.dead)], A[:, list(self.dead)] = False, False
        out, left = [], set(range(self.nd)) - self.dead
        while left:
            g, todo = [], [min(left)]
            left.discard(todo[0])
            while todo:
                i = todo.pop()
                g.append(i)
                n = [j for j in left if A[i, j]]
                left.difference_update(n)
                todo += n
            out.append(sorted(g))
        return out, A

    def mettre_en_commun(self, gs):
        """Chaque groupe met tout en commun : carte, blessés, et le plus récent de ce qu'on sait des absents."""
        t, last = self.t, self.last
        if self.p.get("carte_parfaite"):                    # contrôle : toutes les cartes partagées à chaque pas
            self.seen[:] = self.world
            self.stat[:] = np.maximum(self.stat, (self.stat.max(0) >= 1)[None, :])   # ronds vus au lidar aussi
        for g in gs:
            for i in g:
                last[i][i] = (t, self.pos[i], self.st[i], self.tgt[i], self.q_of[i])
            if len(g) > 1:
                k = np.argmin(self.own_t[g], 0)                 # responsable : le plus ancien engagement connu
                ar_ = np.arange(self.nw)
                self.own_id[g] = self.own_id[g][k, ar_]
                self.own_t[g] = self.own_t[g][k, ar_]
                self.seen[g] = self.seen[g].any(0)
                self.stat[g] = self.stat[g].max(0)
                v = self.gver[g].max(0)                         # la nouvelle la plus récente l'emporte
                self.gone[g] = (self.gone[g] & (self.gver[g] == v)).any(0)
                kv = np.argmax(self.gver[g], 0)                 # et la position qui va avec
                self.wpos[g] = self.wpos[g][kv, np.arange(self.nw)]
                self.gver[g] = v
                for j in range(self.nd):
                    b = max((last[i][j] for i in g), key=lambda x: x[0])
                    for i in g:
                        last[i][j] = b
            if self.know:                                   # ce que chacun sait que les autres savent
                ix = np.ix_(g, g)
                self.ks[ix] = self.seen[g[0]]
                self.kw[ix] = self.stat[g[0]] == 2
                if len(g) > 1:
                    out = [k for k in range(self.nd) if k not in g]
                    self.ks[np.ix_(g, out)] = self.ks[np.ix_(g, out)].any(0)
                    self.kw[np.ix_(g, out)] = self.kw[np.ix_(g, out)].any(0)
        m = (self.stat == 2) & np.isinf(self.tsu)
        self.tsu[m] = t

    def mesurer_cohesion(self, gs):
        alive = [i for i in range(self.nd) if i not in self.dead]
        if len(alive) < 2:
            return
        c = self.coh
        c["n"] += 1
        c["groupe"] += sum(len(g) ** 2 for g in gs) / len(alive)
        c["groupes"] += len(gs)
        c["seul"] += sum(1 for g in gs if len(g) == 1) / len(alive)
        c["age"] += sum(self.t - self.last[i][j][0] for i in alive for j in alive if i != j) / (len(alive) * (len(alive) - 1))

    # ------------------------------------------------------------------ capteurs
    def capter(self):
        """Lidar (carte) et sémantique (blessés). Renvoie vrai si un blessé est apparu (décision à prendre)."""
        event = self.t % 25 == 0
        st, seen, stat, W = self.st, self.seen, self.stat, self.W
        for i in range(self.nd):
            if i in self.dead:
                continue
            vis = self.ar.see(self.pos[i])
            new = vis[~seen[i, vis]]
            if st[i] == "EXPLORE":
                self.ne[i] += DT
                self.nn[i] += len(new)
            if len(new):
                if st[i] == "EXPLORE":                      # cases nouvelles pour moi : déjà vues par un autre ?
                    self.dup += int(self.world[new].sum())
                    self.fresh += int((~self.world[new]).sum())
                seen[i, new] = True
                self.tvu[new] = np.minimum(self.tvu[new], self.t)
                self.world[new] = True
            for q in range(self.nw):
                if self.near[q][self.pos[i]]:
                    m = self.msg.get(q)
                    if m is not None and q not in self.taken and not seen[i, m].all():   # message lu : branche finie
                        seen[i, m] = True
                        self.stats["relais topo : messages lus"] += 1
                        event = True
                    if q in self.taken:
                        self.gone[i, q] = True
                    elif stat[i, q] < 2:
                        stat[i, q] = 2
                        self.wpos[i, q] = W[q]
                        if q not in self.found:
                            self.found[q], self.finder[q] = self.t, i
                        event = True
                    elif self.gone[i, q] or self.wpos[i, q] != W[q]:   # revu ailleurs ou libre (déposé par un relais)
                        self.gone[i, q], self.wpos[i, q] = False, W[q]
                        self.gver[i, q] = self.gver[:, q].max()          # je le vois : je sais le plus récent
                        event = True
                elif stat[i, q] == 0 and q not in self.taken and seen[i, W[q]] and W[q] in new:
                    stat[i, q] = 1
                    self.wpos[i, q] = W[q]
                    event = True
        if self.t97 is None and (self.world & self.Z.reach).sum() >= 0.97 * self.nr:
            self.t97 = self.t
        return event

    # ------------------------------------------------------------------ déplacements
    def suivre_affectations(self):
        for i in range(self.nd):
            if self.st[i] == "GOTO_WOUNDED":
                if self.aff_cur[i] is None or self.aff_cur[i][0] != self.q_of[i]:
                    self.aff_cur[i] = (self.q_of[i], self.t)
            elif self.st[i] != "CARRY":
                self.aff_cur[i] = None

    def bouger(self):
        Z, ar, st, pos, tgt, q_of, t = self.Z, self.ar, self.st, self.pos, self.tgt, self.q_of, self.t
        for i in range(self.nd):
            self.share[st[i]] += 1
            if st[i] == "EXPLORE" and tgt[i] in self.wcell:
                self.share["EXPLORE vers rond à confirmer"] += 1
            elif st[i] == "EXPLORE":                        # cible encore inconnue de quelqu'un ? sinon : faux front
                a, b = ar.ij[tgt[i]]
                blk = (~self.world & Z.reach).reshape(ar.nx, ar.ny)[max(a - 3, 0):a + 4, max(b - 3, 0):b + 4]
                self.share["EXPLORE vers faux front" if not blk.any() else "EXPLORE vers vrai front"] += 1
            if self.busy[i] > t or i in self.dead:
                continue
            f = (ar.bdist, ar.bpred) if st[i] == "CARRY" else field(ar, tgt[i])
            sp = self.v0 if st[i] == "EXPLORE" else self.v2 if st[i] in ("CARRY", "PORTE") else self.v1
            self.acc[i] = R.move(ar, pos, i, f, self.acc[i] + sp * self.jit[i] * DT, 0.0, self.trav)
            if st[i] == "GOTO_WOUNDED" and pos[i] == tgt[i]:
                q = q_of[i]
                if q in self.taken or self.W[q] != tgt[i]:      # pris, ou plus là (déplacé par un relais que j'ignore)
                    # « disparu » seulement si je le croyais ici : si j'ai appris entre-temps qu'il a été posé ailleurs
                    # (wpos), je le savais déjà ; le marquer disparu l'effaçait pour tout le groupe (2026-12-09 : F02 g2
                    # et F03 g1 en radio 250, un blessé posé jamais repris, tous les drones libres jusqu'à la limite)
                    if q in self.taken or self.wpos[i, q] == tgt[i]:
                        self.gone[i, q] = True
                    st[i], q_of[i], self.busy[i] = "IDLE", None, t + DT
                    self.dest.pop(i, None)
                else:
                    a = self.aff_cur[i]
                    self.aff[q] = (i, a[1] if a is not None and a[0] == q else t)
                    self.taken[q], self.gone[i, q], st[i], self.busy[i] = t, True, "CARRY", t + HAND
                    d = self.dest.pop(i, None)
                    if d is not None:                           # relais topo : vers le croisement, pas vers la base
                        st[i], tgt[i] = "PORTE", d
            elif st[i] == "PORTE" and pos[i] == tgt[i]:
                self.deposer(i)
            elif st[i] == "CARRY" and self.p.get("relais") and self.relayeur[i] and self.relayer(i):
                pass
            elif st[i] == "CARRY" and ar.bpred[pos[i]] < 0:
                self.saved[q_of[i]] = t + HAND
                self.tlast = t + HAND
                st[i], q_of[i], tgt[i], self.busy[i] = "IDLE", None, self.starts[i], t + HAND
            if ar is not Z and Z.killc[pos[i]]:             # zone mortelle : mort, connue de tous
                self.mourir(i)
        if self.dead and self.ar is not Z:                  # la zone est connue : chemins de la vraie carte
            self.ar = Z
            ok = np.flatnonzero(Z.reach)
            for i in range(self.nd):
                if i in self.dead:
                    continue
                if not Z.reach[pos[i]]:
                    pos[i] = int(ok[np.argmin(np.hypot(*(Z.px[ok] - Z.px[pos[i]]).T))])
                if st[i] == "PORTE" and not np.isfinite(Z.field(tgt[i])[0][pos[i]]):
                    st[i] = "CARRY"                         # croisement devenu inaccessible : à la base
                elif st[i] not in ("CARRY", "PORTE") and not np.isfinite(Z.field(tgt[i])[0][pos[i]]):
                    st[i], tgt[i], q_of[i] = "IDLE", pos[i], None
                    self.dest.pop(i, None)
            self.gkey = None

    def deposer(self, i):
        """Relais topo (rt) : le porteur pose le blessé au croisement (sa cible) ; le blessé redevient libre, connu là par
        le porteur (version gver suivante : son groupe l'apprend au prochain échange, les autres au contact)."""
        t, q, c = self.t, self.q_of[i], self.pos[i]
        self.deposes.add(q)
        if self.p.get("rmsg"):                              # le blessé laissé dit « la branche d'où je viens est finie »
            from .relais import message
            m = self.msgcells.pop(i) if i in self.msgcells else message(self, i, self.W[q], c)
            if m is not None and len(m):
                self.msg[q] = m
                self.stats["relais topo : messages posés"] += 1
        self.W[q] = c
        self.wcell = set(self.W)
        self.near[q] = np.isin(np.arange(self.N), self.Z.see(c, SEM))
        del self.taken[q]
        self.gver[i, q] = self.gver[:, q].max() + 1
        self.gone[i, q], self.stat[i, q], self.wpos[i, q] = False, 2, c
        self.st[i], self.q_of[i], self.tgt[i], self.busy[i] = "IDLE", None, c, t + HAND
        self.gkey = None
        self.stats["relais topo : déposes"] += 1

    def relayer(self, i):
        """Relais (V5) : l'explorateur qui porte un blessé le dépose dès qu'un drone libre est à portée radio, le lui
        confie et retourne explorer (s'il reste de l'inconnu dans sa carte). Le blessé déposé est connu à sa nouvelle
        place ; le drone libre vient le prendre."""
        t, pos, ar = self.t, self.pos, self.ar
        if (ar.reach & ~self.seen[i]).sum() < 30:
            return False
        P0 = ar.px[pos[i]]
        free = [j for j in range(self.nd) if j != i and j not in self.dead and self.st[j] in ("IDLE", "RELAY")
                and self.busy[j] <= t and np.hypot(*(ar.px[pos[j]] - P0)) <= self.rng]
        if not free:
            return False
        j = min(free, key=lambda j: np.hypot(*(ar.px[pos[j]] - P0)))
        q, c = self.q_of[i], pos[i]
        self.W[q] = c
        self.wcell = set(self.W)
        self.near[q] = np.isin(np.arange(self.N), self.Z.see(c, SEM))
        del self.taken[q]
        self.gone[[i, j], q] = False
        self.gver[[i, j], q] = self.gver[:, q].max() + 1
        self.wpos[[i, j], q] = c
        self.stat[[i, j], q] = 2
        self.st[i], self.q_of[i], self.tgt[i], self.busy[i] = "IDLE", None, pos[i], t + HAND
        self.relayeur[i] = False
        self.st[j], self.tgt[j], self.q_of[j] = "GOTO_WOUNDED", c, q
        self.gkey = None                                    # nouvelle décision au pas suivant
        self.stats["relais : blessé confié"] += 1
        return True

    def mourir(self, i):
        if self.log is not None:
            self.log.death(self.t, i, self.pos[i], self.st[i])
        self.dead.add(i)
        self.dest.pop(i, None)
        if self.st[i] in ("CARRY", "PORTE"):
            self.lostw.add(self.q_of[i])
            self.gone[:, self.q_of[i]] = True
        self.st[i], self.q_of[i], self.tgt[i] = "DEAD", None, self.pos[i]
        self.nav.pop(i, None)
        for j in range(self.nd):
            self.last[j][i] = (self.t, self.pos[i], "DEAD", self.pos[i], None)

    # ------------------------------------------------------------------ boucle
    def fini(self):
        return len(self.saved) + len(self.lostw) >= self.nw and self.t97 is not None

    def enregistrer(self, A):
        ar, i_dead = self.ar, self.dead
        # blessés pour le dessin : W = case vraie (déplacée par les déposes) ; crus = {q: {case: nb de drones}} ce que
        # chaque drone vivant croit libre (stat 2, pas « disparu »), à la place qu'il croit (wpos)
        crus = {}
        for i in range(self.nd):
            if i in i_dead:
                continue
            for q in np.flatnonzero((self.stat[i] == 2) & ~self.gone[i]):
                c = int(self.wpos[i, q])
                crus.setdefault(int(q), {})[c] = crus.get(int(q), {}).get(c, 0) + 1
        self.rec.append(dict(t=self.t, pos=list(self.pos), kind=list(self.st), tgt=list(self.tgt), A=A.copy(),
                             world=np.packbits(self.world), own=np.packbits(self.seen.sum(0) == 1),
                             path=[path(ar, self.pos[i], self.st[i], self.tgt[i]) if i not in i_dead else
                                   np.array([ar.px[self.pos[i]]]) for i in range(self.nd)],
                             found=set(self.found), taken=set(self.taken), saved=len(self.saved),
                             W=list(self.W), crus=crus))

    def temps_blesses(self):
        """{blessé : (découverte, latence, attente, aller, retour)} pour les blessés sauvés (en pas)."""
        out = {}
        for q, ts in self.saved.items():
            i, ta = self.aff[q]
            su = min(float(self.tsu[i, q]), ta)
            out[q] = (self.found[q], su - self.found[q], ta - su, self.taken[q] - ta, ts - self.taken[q])
        return out

    def resultat(self):
        n = sum(v for k, v in self.share.items() if "front" not in k and "rond" not in k)
        cov = float((self.world & self.Z.reach).sum()) / self.nr
        pts = points(self.Z, self.saved, cov, len(self.dead), self.tlast, self.nd)
        sc = sum(pts.values())
        dup = self.dup / max(self.dup + self.fresh, 1)
        if self.laissees:                                   # la prédiction avait-elle raison ?
            ok = [float(np.mean(self.tvu[u] <= T)) >= self.p["pq"] for u, T in self.laissees]
            self.stats["frontière laissée : vraiment vue à temps %"] = round(100 * float(np.mean(ok)))
        tb = self.temps_blesses()
        parts = {k: float(np.mean([x[n_] for x in tb.values()])) for n_, k in enumerate(PARTS)} if tb else {}
        qd = max(self.saved, key=self.saved.get) if self.saved else None
        dern = dict(zip(PARTS, tb[qd])) if qd is not None else {}
        c, k = self.coh, max(self.coh["n"], 1)
        coh = dict(groupe=c["groupe"] / k, groupes=c["groupes"] / k, seul=100 * c["seul"] / k, age=c["age"] / k,
                   tard=100 * float(np.mean([x[1] > TARD for x in tb.values()])) if tb else 0.0,
                   trouveur=100 * float(np.mean([self.aff[q][0] == self.finder.get(q) for q in tb])) if tb else 0.0)
        if self.log is not None:
            self.log.result = self.log.finish(self.t, list(self.saved.values()), self.nw, cov, len(self.dead), sc)
            S = self.log.result["summary"]
            S["explo_double"] = round(100 * dup, 1)
            S["modele_stats"] = dict(self.stats)
            S["par_blesse"] = {str(q): [round(float(x)) for x in v] + [int(self.saved[q])] for q, v in tb.items()}
            S["cohesion"] = {k_: round(float(v), 2) for k_, v in coh.items()}
        return dict(found=self.found, taken=self.taken, saved=self.saved, end=self.t, t97=self.t97, dup=dup,
                    dead=len(self.dead), lostw=len(self.lostw), score=sc, pts=pts, stats=dict(self.stats), parts=parts, dern=dern,
                    coh=coh, share={k_: round(100 * x / n) for k_, x in self.share.items()}, dist=sum(self.trav))


def run(Z, p, v=SPEED["mesuree"], rng=250.0, seed=0, rec=None, log=None, nd=ND):
    """Joue une partie ; rec : images pour la vidéo ; log : modele.monde.Logger ; nd : nombre de drones."""
    from .decision import decide
    P = Partie(Z, p, v, rng, seed, rec, log, nd)
    while not P.fini() and P.t < Z.limit:
        event = P.capter()
        gs, A = P.groups()
        P.mettre_en_commun(gs)
        P.mesurer_cohesion(gs)
        st, pos, tgt = P.st, P.pos, P.tgt
        if event or gs != P.gkey or any(st[i] == "EXPLORE" and pos[i] == tgt[i] for i in range(P.nd)) \
                or any(P.busy[i] == P.t for i in range(P.nd)):
            for g in gs:
                decide(P, g)
        P.gkey = gs
        P.suivre_affectations()
        if rec is not None:
            P.enregistrer(A)
        P.bouger()
        if log is not None:
            log.step(P.t, P.pos, P.st, P.tgt, [P.W[q] for q in P.found if q not in P.taken],
                     float((P.world & Z.reach).sum()) / P.nr)
        P.t += DT
    return P.resultat()
