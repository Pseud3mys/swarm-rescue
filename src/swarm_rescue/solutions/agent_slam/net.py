"""Com de bas niveau d'agent_slam (PLAN_CERVEAU.md, étape 1). Remplace comm_map.py.

Ce fichier ne connaît ni la carte ni le cerveau : des clés, des révisions, des octets.

Principe (repris de swarm/comms.py et de comm_map.py) :
  - chaque donnée a un propriétaire (`origin`) et une révision, un compteur du propriétaire PAR FLUX ; pour une même
    clé, la révision la plus haute gagne : ordre d'arrivée et doublons ne changent rien ;
  - résumé = par flux, `known[o]` : j'ai tout ce que `o` a publié jusqu'à cette révision (une donnée remplacée depuis
    compte comme reçue : sa remplaçante a une révision plus haute) ;
  - chaque pas, j'envoie à mes voisins ce qui leur manque d'après LEUR dernier résumé, par révisions croissantes, avec
    la plage (lo, hi] déclarée complète ; le receveur n'avance known[o] que si la plage prolonge ce qu'il a ;
  - tout drone relaie tout.

Corrigé par rapport à comm_map.py :
  - curseur : en attendant l'accusé, je continue une plage au lieu de la renvoyer SEULEMENT si les voisins en retard
    m'ont été entendus récemment (2 pas). Avant, le curseur avançait à chaque pas même sur des paquets perdus et ce qu'ils
    contenaient ne repartait qu'une fois le flux à sec ;
  - un seul relais par origine vers un voisin en retard : parmi moi et les voisins qu'il entend, celui qui en sait le
    plus (puis le propriétaire, puis le plus petit identifiant). Si le voisin n'avance plus pendant STALL pas, tout le monde reprend ;
  - un compteur de révisions par flux ; pas de limite au nombre de drones ;
  - accusés : pour mes données, la plus haute révision qu'un voisin a déclarée reçue (`acked`).

Socle unifié (docs/AUDIT_UNIFICATION_AGENT_SLAM.md, § 3.1) :
  - chaque Item porte `t` (pas global de publication) et `ttl` (None : permanent ; périmé dès t_now - t >= ttl) ;
  - compaction `purge(t)` tous les PURGE_EVERY pas : les périmés quittent le store ; `known` et les compteurs de
    révision ne reculent jamais, et `build` annonce la plage (base, known] même quand rien n'est à envoyer (tout est
    périmé ou remplacé) : un voisin en retard rattrape en un paquet, sans STALL ;
  - anti-résurrection à la réception : rejet de ce qui est de moi, périmé, déjà couvert par known, ou pas plus récent ;
  - distribution déclarative : `subscribe(préfixe, handler, ready=, priority=)` puis `dispatch()` (par priorité ;
    file coalescée par clé tant que l'abonné n'est pas prêt) ; le reste va à `default_handler`.

Flux, par priorité dans le paquet : « etat » (états relayés, blessés, canal du cerveau), « petit » (sémantique, bords
de zone, corrections de sous-cartes), « carte » (sous-cartes compressées).

Chaque paquet porte aussi une balise directe, jamais relayée : la pose et l'état de l'émetteur à ce pas, et qui il a
entendu. Paquet figé (dataclass gelée, tuples) : le simulateur le donne tel quel aux receveurs.
"""
from __future__ import annotations

import bisect
from dataclasses import dataclass
from typing import Iterable

STREAMS = ("etat", "petit", "carte")
HEADER = 48                      # octets : en-tête et balise
COOLDOWN = 3                     # pas : délai d'accusé (paquet fait au pas k, lu à k+1, son résumé revient à k+2)
STALL = 8                        # pas sans progrès d'un voisin en retard : tout le monde le sert
PEER_TTL = 5                     # pas : un voisin entendu depuis moins que ça est « à portée »
PURGE_EVERY = 20                 # pas entre deux compactions du store (données périmées retirées)


@dataclass(frozen=True)
class Item:
    origin: int
    stream: str
    key: tuple
    rev: int              # strictement croissant par (origin, stream)
    data: object          # figé : tuple ou bytes
    size: int = 0         # octets : estimation pour les statistiques seulement (la radio du simulateur n'a pas de plafond)
    t: int = 0            # pas de simulation (global) de la publication
    ttl: int | None = None   # None : permanent ; sinon périmé dès que t_now - t >= ttl (purgé, jamais relayé ni ressuscité)

    def expired(self, t_now: int) -> bool:
        return self.ttl is not None and t_now - self.t >= self.ttl


@dataclass(frozen=True)
class Beacon:
    t: int
    x: float
    y: float
    vx: float
    vy: float
    carrying: bool
    gps: bool             # pose ancrée au GPS (False : zone sans GPS)


@dataclass(frozen=True)
class Packet:
    sender: int
    t: int
    beacon: Beacon | None
    heard: tuple          # émetteurs entendus au dernier ingest
    known: tuple          # par flux : ((origine, révision), ...)
    items: tuple
    ranges: tuple         # ((flux, origine, lo, hi), ...)
    size: int


class Net:
    def __init__(self, me: int, budget: int = 10 ** 9):
        self.me = me
        self.budget = budget
        self.t = 0                                      # dernier pas vu (ingest / build) : horodatage par défaut
        self._purged = 0                                # pas de la dernière compaction
        self._subs: list = []                           # (priorité, ordre, préfixe, handler, ready)
        self._pending: dict = {}                        # (abonné, flux, origine, clé) -> Item : attend que l'abonné soit prêt
        self.default_handler = None                     # données sans abonné (ex. canal du cerveau)
        self.store = {s: {} for s in STREAMS}          # flux -> origine -> {clé: Item}
        self._revs = {s: {} for s in STREAMS}          # flux -> origine -> révisions triées (périmées sautées)
        self._rk = {s: {} for s in STREAMS}            # flux -> origine -> {révision: clé}
        self.known = {s: {} for s in STREAMS}          # flux -> origine -> révision complète
        self._rev = {s: 0 for s in STREAMS}
        self._peers: dict = {}                          # émetteur -> (pas, résumé {flux: {origine: rév}}, heard)
        self._progress: dict = {}                       # (flux, voisin, origine) -> (rév connue, pas du dernier progrès)
        self._cursor: dict = {}                         # (flux, origine) -> (dernière révision envoyée, pas)
        self.heard: set = set()                         # émetteurs entendus au dernier ingest
        self.beacons: dict = {}                         # émetteur -> Beacon (direct)
        self.acked = {s: 0 for s in STREAMS}            # mes données : plus haute révision reçue par un voisin
        self._new: list = []
        self.stats = {"paquets": 0, "octets": 0, "max": 0, "recus": 0, "doublons": 0, "items_envoyes": 0}

    # ------------------------------------------------------------------ mes données
    def publish(self, stream: str, key: tuple, data, size: int = 0, *, t: int | None = None,
                ttl: int | None = None) -> int:
        """Publie (ou remplace) ma donnée `key` ; -> sa révision. t : pas de publication (défaut : dernier pas vu) ;
        ttl : durée de vie en pas (None : permanent)."""
        self._rev[stream] += 1
        it = Item(self.me, stream, tuple(key), self._rev[stream], data, int(size),
                  int(self.t if t is None else t), ttl)
        self._put(it)
        self.known[stream][self.me] = it.rev
        return it.rev

    def get(self, stream: str, origin: int, key: tuple):
        """La donnée gardée pour (origine, clé), ou None."""
        return self.store[stream].get(origin, {}).get(tuple(key))

    # ------------------------------------------------------------------ compaction
    def purge(self, t: int) -> int:
        """Retire du store les données périmées (ttl) et reconstruit l'index des révisions. `known` et les compteurs
        de révision ne reculent jamais : une plage dont les données ont toutes disparu reste annonçable (build).
        -> nombre de données retirées."""
        n = 0
        for s in STREAMS:
            for o, d in self.store[s].items():
                dead = [k for k, it in d.items() if it.expired(t)]
                if not dead:
                    continue
                for k in dead:
                    del d[k]
                n += len(dead)
                live = {x.rev: x.key for x in d.values()}
                self._revs[s][o] = sorted(live)
                self._rk[s][o] = live
        for key in [k for k, it in self._pending.items() if it.expired(t)]:
            del self._pending[key]
        self._purged = t
        self.stats["purges"] = self.stats.get("purges", 0) + n
        return n

    def _maybe_purge(self, t: int) -> None:
        if t - self._purged >= PURGE_EVERY:
            self.purge(t)

    def _put(self, it: Item) -> None:
        d = self.store[it.stream].setdefault(it.origin, {})
        d[it.key] = it
        revs = self._revs[it.stream].setdefault(it.origin, [])
        rk = self._rk[it.stream].setdefault(it.origin, {})
        if not revs or revs[-1] < it.rev:
            revs.append(it.rev)
        else:
            bisect.insort(revs, it.rev)
        rk[it.rev] = it.key
        if len(revs) > 2 * len(d) + 64:                 # entrées périmées : on compacte
            live = {x.rev: x.key for x in d.values()}
            self._revs[it.stream][it.origin] = sorted(live)
            self._rk[it.stream][it.origin] = live

    def _held(self, s: str, o: int) -> int:
        revs = self._revs[s].get(o)
        return max(revs[-1] if revs else 0, self.known[s].get(o, 0))

    def _after(self, s: str, o: int, base: int, t: int | None = None) -> list:
        """Mes données de l'origine o, révision > base, par révisions croissantes (périmées au pas t sautées)."""
        revs = self._revs[s].get(o)
        if not revs:
            return []
        d, rk = self.store[s][o], self._rk[s][o]
        out = []
        for rev in revs[bisect.bisect_right(revs, base):]:
            it = d.get(rk.get(rev))
            if it is not None and it.rev == rev and (t is None or not it.expired(t)):
                out.append(it)
        return out

    # ------------------------------------------------------------------ réception
    def ingest(self, packets: Iterable[Packet], t: int) -> None:
        """Paquets reçus. Une donnée est rejetée (anti-résurrection, RAM O(1)) si elle est de moi, périmée, déjà
        couverte par known (je l'ai eue, ou sa remplaçante, même purgée depuis) ou pas plus récente que la mienne."""
        self.t = max(self.t, int(t))
        self._maybe_purge(t)
        self.heard = set()
        for pk in packets:
            if not isinstance(pk, Packet) or pk.sender == self.me:
                continue
            self.heard.add(pk.sender)
            summary = {s: dict(k) for s, k in zip(STREAMS, pk.known)}
            self._peers[pk.sender] = (t, summary, set(pk.heard))
            if pk.beacon is not None:
                self.beacons[pk.sender] = pk.beacon
            for s in STREAMS:
                a = summary[s].get(self.me, 0)
                if a > self.acked[s]:
                    self.acked[s] = a
            for it in pk.items:
                old = self.store[it.stream].get(it.origin, {}).get(it.key)
                if (it.origin == self.me or (old is not None and old.rev >= it.rev) or it.expired(t)
                        or it.rev <= self.known[it.stream].get(it.origin, 0)):
                    self.stats["doublons"] += 1
                    continue
                self._put(it)
                self._new.append(it)
                self.stats["recus"] += 1
            for s, o, lo, hi in pk.ranges:
                k = self.known[s].get(o, 0)
                if lo <= k < hi:
                    self.known[s][o] = hi

    def neighbors(self, t: int) -> list:
        """Émetteurs entendus il y a au plus PEER_TTL pas."""
        return [s for s, (tk, _, _) in self._peers.items() if t - tk <= PEER_TTL]

    def take_new(self) -> list:
        out, self._new = self._new, []
        return out

    # ------------------------------------------------------------------ distribution aux modules
    def subscribe(self, prefix: tuple, handler, *, ready=None, priority: int = 10) -> None:
        """`handler(item)` reçoit chaque donnée nouvelle dont la clé commence par `prefix`, par priorité croissante
        (0 : SLAM, 1 : mémoire partagée, 2 : sémantique, 3 : cerveau / crochets), à égalité dans l'ordre
        d'abonnement. Plusieurs abonnés peuvent recevoir la même donnée. `ready()` faux : la donnée attend dans une
        file coalescée (une par (flux, origine, clé), la plus haute révision) et part dès qu'il devient vrai."""
        self._subs.append((int(priority), len(self._subs), tuple(prefix), handler, ready))
        self._subs.sort(key=lambda e: (e[0], e[1]))

    def dispatch(self) -> int:
        """Distribue les données nouvelles (take_new) et celles en attente devenues livrables. Une donnée sans
        abonné va à `default_handler` (s'il existe). -> nombre de livraisons."""
        new = self.take_new()
        if not self._subs:
            if self.default_handler is not None:
                for it in new:
                    self.default_handler(it)
            return len(new)
        ready_now = {}

        def is_ready(sub):
            r = sub[4]
            if r is None:
                return True
            i = sub[1]
            if i not in ready_now:
                ready_now[i] = bool(r())
            return ready_now[i]

        jobs = []                                       # (priorité, rang, ordre, handler, item)
        subs = {sub[1]: sub for sub in self._subs}
        waiting, self._pending = self._pending, {}
        rank = 0
        for (i, *_), it in waiting.items():             # en attente : seulement l'abonné qui n'était pas prêt
            sub = subs[i]
            if is_ready(sub):
                jobs.append((sub[0], rank, i, sub[3], it))
                rank += 1
            else:
                self._pending[(i, it.stream, it.origin, it.key)] = it
        for it in new:
            matched = False
            for sub in self._subs:
                pfx = sub[2]
                if it.key[:len(pfx)] != pfx:
                    continue
                matched = True
                if not is_ready(sub):
                    k = (sub[1], it.stream, it.origin, it.key)
                    old = self._pending.get(k)
                    if old is None or old.rev < it.rev:
                        self._pending[k] = it
                    continue
                jobs.append((sub[0], rank, sub[1], sub[3], it))
            if not matched and self.default_handler is not None:
                jobs.append((10 ** 6, rank, 0, self.default_handler, it))
            rank += 1
        jobs.sort(key=lambda j: (j[0], j[1], j[2]))
        for _, _, _, h, it in jobs:
            h(it)
        return len(jobs)

    # ------------------------------------------------------------------ émission
    def _lagging(self, s: str, fresh: dict, t: int, hp_fresh=None) -> list:
        """[(priorité, origine, base)] : origines en retard chez un voisin dont je suis le relais désigné."""
        me = self.me
        revs_s = self._revs[s]
        known_s = self.known[s]
        origins = set(revs_s)
        origins.update(known_s)
        H = {}
        for o in origins:
            rv = revs_s.get(o)
            kv = known_s.get(o, 0)
            H[o] = rv[-1] if (rv and rv[-1] > kv) else kv
        prog_d = self._progress
        has_prog = bool(prog_d)
        need: dict = {}
        for P, (tP, summ, hp) in fresh.items():
            kP = summ[s]
            q_list = hp_fresh[P] if hp_fresh is not None else [q for q in hp if q in fresh and q != P]
            linked_P = t - tP <= 1
            for o, h in H.items():
                k = kP.get(o, 0)
                if k >= h:
                    if has_prog:
                        prog_d.pop((s, P, o), None)
                    continue
                key = (s, P, o)
                prog = prog_d.get(key)
                if prog is None or k > prog[0]:
                    prog = prog_d[key] = (k, t)
                    has_prog = True
                # relais désigné : parmi moi et ses voisins (qu'il entend et que j'entends), celui qui en sait le plus
                if t - prog[1] <= STALL and q_list:
                    mine = (h, me == o, -me)            # à égalité : le propriétaire, puis le plus petit identifiant
                    if any((fresh[q][1][s].get(o, 0), q == o, -q) > mine for q in q_list):
                        continue
                lst = need.get(o)
                if lst is None:
                    need[o] = [(k, linked_P)]
                else:
                    lst.append((k, linked_P))
        out = []
        for o, lst in need.items():
            base = min(k for k, _ in lst)
            if all(linked for _, linked in lst):            # lien établi : continuer la plage déjà partie
                cur = self._cursor.get((s, o))
                if cur is not None and t - cur[1] < COOLDOWN and cur[0] > base:
                    if cur[0] >= H[o]:
                        continue                            # tout est parti : on attend l'accusé
                    base = cur[0]
            out.append((0 if o == me else 1, -len(lst), o, base))
        out.sort()
        return [(p, o, b) for p, _, o, b in out]

    def build(self, t: int, beacon: Beacon | None = None) -> Packet:
        self.t = max(self.t, int(t))
        self._maybe_purge(t)
        fresh = {P: v for P, v in self._peers.items() if t - v[0] <= PEER_TTL}
        items, ranges = [], []
        left = self.budget - HEADER
        if fresh:
            hp_fresh = {P: [q for q in v[2] if q in fresh and q != P] for P, v in fresh.items()}
            for s in STREAMS:
                if left <= 0:
                    break
                for _, o, base in self._lagging(s, fresh, t, hp_fresh):
                    if left <= 0:
                        break
                    sent = []
                    todo = self._after(s, o, base, t)
                    for it in todo:
                        if it.size > left and (sent or items):
                            break                           # trop gros pour ce paquet : au suivant
                        sent.append(it)
                        left -= it.size
                    k_o = self.known[s].get(o, 0)
                    if len(sent) == len(todo):
                        # tout ce que je garde au-delà de base est parti (ou rien : périmé / remplacé depuis) :
                        # la plage va jusqu'à ce que je connais sans trou, même sans donnée (anti-STALL)
                        hi = k_o
                    else:                                   # plage complète : jamais au-delà de ce qui est parti
                        hi = min(sent[-1].rev, k_o)
                    if hi > base:
                        ranges.append((s, o, base, hi))
                    if sent:
                        items += sent
                        self._cursor[(s, o)] = (sent[-1].rev, t)
                    elif hi > base:
                        self._cursor[(s, o)] = (hi, t)
        known = tuple(tuple(sorted(self.known[s].items())) for s in STREAMS)
        size = HEADER + sum(it.size for it in items) + 16 * len(ranges) + 6 * sum(len(k) for k in known)
        self.stats["paquets"] += 1
        self.stats["octets"] += size
        self.stats["max"] = max(self.stats["max"], size)
        self.stats["items_envoyes"] += len(items)
        return Packet(self.me, t, beacon, tuple(sorted(self.heard)), known, tuple(items), tuple(ranges), size)
