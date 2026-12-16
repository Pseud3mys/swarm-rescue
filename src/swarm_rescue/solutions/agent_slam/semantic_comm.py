"""Carte sémantique : bords de zone vus par le drone, et com de l'étage carte (mixin de SemanticMap, semantic.py ;
étape 4c.4).

Blocs (flux « petit », clé ("bloc", bx, by), données (open_t, n, ver, passages)) : CRDT à ordre total strict
block_rank = (open_t, n, -origine, ver), appliqué pareil à la réception (comm_in) et au recalcul local
(SemanticMap._window) : la description gardée est la max ; deux drones qui ont reçu les mêmes descriptions gardent
la même, quel que soit l'ordre d'arrivée.
  - open_t : pas de la dernière ouverture (mur disparu) connue dans le bloc : une description d'après l'ouverture bat
    toute description d'avant, même plus renseignée ;
  - n : cases connues sur lesquelles repose la description (« le plus renseigné gagne ») ;
  - origine : à égalité, le plus petit identifiant ; ver : à égalité, la plus récente du même auteur.

Bords de zone : lus dans zones.py (crochet zone_gates = Zones.known : les miens et ceux reçus par world.py) ; plus de
canal « zone » à part (doublon de world « porte »)."""
from __future__ import annotations

import math

import numpy as np

ZONE_KINDS = ("radio", "gps")


def block_rank(meta) -> tuple:
    """Ordre total des descriptions de bloc : meta = (open_t, n, origine, ver) -> clé croissante."""
    open_t, n, origin, ver = meta
    return (open_t, n, -origin, ver)


class SemanticComm:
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
          - chaque bloc que j'ai décrit depuis la dernière fois (open_t, cases connues, version), sauf si j'en garde
            une description reçue qui la bat (block_rank) ;
          - mes points « dans la zone / hors zone », par lots."""
        out = []
        for key in sorted(self._to_pub):
            meta = self._bmeta.get(key)
            if meta is None or meta[2] != self.me:
                continue
            items = tuple((it["kind"], tuple(it["o1"]), tuple(it["o2"]), it["id"])
                          for it in self.export_block(key, self.origin if self.origin is not None else (0.0, 0.0)))
            out.append(("petit", ("bloc",) + tuple(key), (meta[0], meta[1], meta[3], items), 12 + 30 * len(items)))
        self._to_pub.clear()
        for kind in ZONE_KINDS:
            ins, k0 = self._own_in[kind], self._pub_n.get(("in", kind), 0)
            if len(ins) - k0 >= self.p.sem_comm_in_batch or (len(ins) > k0 and t % 100 == 0):
                pts = tuple((float(q[0]), float(q[1]), bool(b)) for q, b in ins[k0:])
                out.append(("petit", ("in", kind, k0), pts, 9 * len(pts)))
                self._pub_n[("in", kind)] = len(ins)
        return out

    def comm_in(self, it, fr=None) -> None:
        """Donnée reçue (net.Item) : bloc ou points de zone d'un autre drone. fr : la conversion commune des positions
        reçues (Slam.to_mine) ; absente : aucune."""
        kind = it.key[0]

        def move(pos):
            return np.asarray(pos, float) if fr is None else fr.to_mine(it.origin, pos)

        if kind == "bloc":
            key = tuple(it.key[1:])
            open_t, n, ver, items = it.data
            if open_t > self._open_t.get(key, -1):
                self._open_t[key] = int(open_t)              # ouverture apprise : mes prochaines descriptions la portent
            meta = (int(open_t), int(n), int(it.origin), int(ver))
            cur = self._bmeta.get(key)
            if cur is not None and block_rank(meta) <= block_rank(cur):
                return                                       # la gardée (mienne ou reçue) la bat
            if self.origin is None:
                return
            self.import_block(key, [dict(kind=k, o1=move(o1), o2=move(o2), id=pid) for k, o1, o2, pid in items],
                              self.origin)
            self._bmeta[key] = meta
            self._to_pub.discard(key)
            self._force.discard(key)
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


    # ------------------------------------------------------------------ zones
    def _zone_clusters(self, kind):
        """Bords de zone (milieu, direction vers l'intérieur), regroupés à moins de sem_zone_merge px. Source : le
        crochet zone_gates (zones.py : mes passages et ceux reçus) ; sans crochet (bancs) : mes propres événements."""
        if self.zone_gates is not None:
            src = [(np.array(g[:2], float), np.array(g[2:4], float)) for g in self.zone_gates(kind)]
        else:
            src = self._events[kind]
        out = []
        for mid, din in src:
            for c in out:
                if np.hypot(*(c[0] / c[2] - mid)) < self.p.sem_zone_merge:
                    c[0] += mid
                    c[1] += din
                    c[2] += 1
                    break
            else:
                out.append([mid.copy(), din.copy(), 1])
        return [(c[0] / c[2], c[1] / max(np.linalg.norm(c[1]), 1e-6)) for c in out]
