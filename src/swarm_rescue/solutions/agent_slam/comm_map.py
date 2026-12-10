"""Com de l'étage carte (README § 10.7, étape 4c) : sous-cartes, leurs corrections, sémantique, zones.

D'autres étages de com viendront au-dessus (position et trajet, étape 7c ; tâches, étape 8), dans leurs propres
fichiers ; ils pourront reprendre la classe `Comm`.

Repris de l'ancien agent (`swarm/comms.py`, `schema.py`), allégé :
  - chaque donnée a un propriétaire (`origin`) et une révision : un compteur du propriétaire, unique et croissant.
    Pour une même clé, la révision la plus haute gagne : ordre d'arrivée, doublons et pertes ne changent rien ;
  - résumé = vecteur de versions : `known[o]` = j'ai tout ce que `o` a publié jusqu'à la révision known[o] (une donnée
    remplacée depuis compte comme reçue : sa remplaçante a une révision plus haute) ;
  - chaque pas, j'envoie à mes voisins ce qui leur manque d'après LEUR dernier résumé, par révisions croissantes, avec
    la plage (lo, hi] déclarée complète ; le receveur n'avance known[o] que si la plage prolonge ce qu'il a ;
  - en attendant l'accusé (le résumé du voisin : 2 pas aller-retour, paquet fabriqué dans define_message_for_all), je continue une plage au lieu de la renvoyer ;
  - tout drone relaie tout.

Deux flux, chacun avec son vecteur : « petit » (poses des sous-cartes, entrées de zone, blocs de sémantique) passe
toujours en premier ; « carte » (sous-cartes compressées) prend le reste du budget du paquet.

Ce fichier ne connaît ni la carte ni le SLAM : des clés, des révisions, des octets.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Iterable

import numpy as np

MAX_ORIGINS = 16
STREAMS = ("petit", "carte")
HEADER = 16 + len(STREAMS) * MAX_ORIGINS * 4        # octets : en-tête + résumé


@dataclass(frozen=True)
class Item:
    origin: int
    stream: str
    key: tuple
    rev: int
    data: object          # figé : tuple ou bytes
    size: int             # octets (estimation de la taille sur une vraie radio)


@dataclass(frozen=True)
class Packet:
    sender: int
    t: int
    known: tuple          # par flux : tuple de MAX_ORIGINS entiers
    items: tuple
    ranges: tuple         # ((flux, origine, lo, hi), ...)
    size: int


class Comm:
    def __init__(self, me: int, budget: int = 4000, cooldown: int = 2, peer_ttl: int = 5):
        self.me = me
        self.budget = budget
        self.cooldown = cooldown
        self.peer_ttl = peer_ttl
        self.store = {s: {} for s in STREAMS}          # flux -> origine -> {clé: Item}
        self.known = {s: np.zeros(MAX_ORIGINS, np.int64) for s in STREAMS}
        self._rev = 0
        self._peers: dict = {}                          # émetteur -> (pas, résumé)
        self._cursor: dict = {}                         # (flux, origine) -> (dernière révision envoyée, pas)
        self._new: list = []                            # données reçues, pas encore prises par l'agent
        self.stats = {"paquets": 0, "octets": 0, "max": 0, "recus": 0, "doublons": 0}

    # ------------------------------------------------------------------ mes données
    def publish(self, stream: str, key: tuple, data, size: int) -> None:
        self._rev += 1
        it = Item(self.me, stream, tuple(key), self._rev, data, int(size))
        self.store[stream].setdefault(self.me, {})[it.key] = it
        self.known[stream][self.me] = self._rev

    # ------------------------------------------------------------------ réception
    def ingest(self, packets: Iterable[Packet], t: int) -> None:
        for pk in packets:
            if pk.sender == self.me:
                continue
            self._peers[pk.sender] = (t, pk.known)
            for it in pk.items:
                d = self.store[it.stream].setdefault(it.origin, {})
                old = d.get(it.key)
                if it.origin == self.me or (old is not None and old.rev >= it.rev):
                    self.stats["doublons"] += 1
                    continue
                d[it.key] = it
                self._new.append(it)
                self.stats["recus"] += 1
            for s, o, lo, hi in pk.ranges:
                if lo <= self.known[s][o] < hi:
                    self.known[s][o] = hi

    def neighbors(self, t: int) -> bool:
        """Un voisin entendu récemment (au plus `peer_ttl` pas) ?"""
        return any(t - tk <= self.peer_ttl for tk, _ in self._peers.values())

    def take_new(self) -> list:
        out, self._new = self._new, []
        return out

    # ------------------------------------------------------------------ émission
    def build(self, t: int) -> Packet:
        fresh = [k for s_, (tk, k) in self._peers.items() if t - tk <= self.peer_ttl]
        items, ranges = [], []
        left = self.budget - HEADER
        for si, s in enumerate(STREAMS):
            if not fresh or left <= 0:
                break
            mine = self.known[s]
            held = mine.copy()
            for o, d in self.store[s].items():
                if d:
                    held[o] = max(held[o], max(it.rev for it in d.values()))
            K = np.array([k[si] for k in fresh], np.int64)
            lag = K < held[None, :]
            if not lag.any():
                continue
            # origines en retard chez au moins un voisin : la mienne d'abord, puis celles qui manquent au plus de voisins
            order = sorted(np.nonzero(lag.any(axis=0))[0].tolist(), key=lambda o: (o != self.me, -int(lag[:, o].sum())))
            for o in order:
                if left <= 0:
                    break
                base = int(K[lag[:, o], o].min())
                cur = self._cursor.get((s, o))
                if cur is not None and t - cur[1] < self.cooldown and cur[0] > base:
                    base = cur[0]                       # plage déjà partie : on attend l'accusé, on continue
                todo = sorted((it for it in self.store[s].get(o, {}).values() if it.rev > base), key=lambda it: it.rev)
                if not todo:
                    continue
                sent = []
                for it in todo:
                    if it.size > left and sent:
                        break
                    if it.size > left and items:          # trop gros pour ce paquet : au suivant
                        break
                    sent.append(it)
                    left -= it.size
                if not sent:
                    continue
                items += sent
                hi = min(sent[-1].rev, int(mine[o]))
                if hi > base:
                    ranges.append((s, o, base, hi))
                self._cursor[(s, o)] = (sent[-1].rev, t)
        size = HEADER + sum(it.size for it in items) + 16 * len(ranges)
        self.stats["paquets"] += 1
        self.stats["octets"] += size
        self.stats["max"] = max(self.stats["max"], size)
        return Packet(self.me, t, tuple(tuple(int(v) for v in self.known[s]) for s in STREAMS), tuple(items),
                      tuple(ranges), size)
