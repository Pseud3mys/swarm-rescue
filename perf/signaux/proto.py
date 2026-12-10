"""Vocabulaire commun à tous les canaux sans radio, et trame binaire.

Un message = 27 bits : type (3) | x (8) | y (8) | n (3) | contrôle (5). Positions en cases de 16 px autour du centre
de la carte (+-2048 px : assez pour 3400 x 2200). La trame ajoute un préambule de 8 bits qu'un porteur ne produit
jamais par hasard (un porteur normal garde la pince fermée : drapeau toujours à 1).
"""
from __future__ import annotations

from dataclasses import dataclass

TYPES = ["BLESSE",      # blessé à prendre en (x, y) ; n = nombre au même endroit
         "PRIS",        # je m'en occupe : (x, y) = blessé ou zone visée
         "ZONE_VIDE",   # zone explorée en entier, rien à prendre ; (x, y) = son entrée
         "ZONE_RESTE",  # zone explorée, il reste n blessés ; (x, y) = le plus proche de l'entrée
         "QUESTION",    # que sais-tu ? (réponse attendue)
         "OK",          # reçu
         "SUIS_MOI",    # viens avec moi vers (x, y)
         "DANGER"]      # zone mortelle en (x, y)

CELL = 16.0
PREAMBLE = [1, 1, 0, 0, 1, 0, 1, 0]
NBITS = 3 + 8 + 8 + 3 + 5


@dataclass(frozen=True)
class Msg:
    kind: str
    x: float = 0.0
    y: float = 0.0
    n: int = 0

    def same(self, o: "Msg") -> bool:
        return (self.kind == o.kind and abs(self.x - o.x) <= CELL and abs(self.y - o.y) <= CELL
                and self.n == o.n)


def _bits(v: int, k: int) -> list[int]:
    return [(v >> (k - 1 - i)) & 1 for i in range(k)]


def _int(b: list[int]) -> int:
    v = 0
    for x in b:
        v = (v << 1) | x
    return v


def crc5(bits: list[int]) -> list[int]:
    """CRC-5 (polynôme x^5 + x^2 + 1)."""
    reg = 0
    for b in bits:
        top = ((reg >> 4) & 1) ^ b
        reg = ((reg << 1) & 0x1F) ^ (0x05 if top else 0)
    return _bits(reg, 5)


def encode(m: Msg) -> list[int]:
    cx = max(0, min(255, int(round(m.x / CELL)) + 128))
    cy = max(0, min(255, int(round(m.y / CELL)) + 128))
    body = _bits(TYPES.index(m.kind), 3) + _bits(cx, 8) + _bits(cy, 8) + _bits(max(0, min(7, m.n)), 3)
    return body + crc5(body)


def decode(bits: list[int]):
    if len(bits) != NBITS or any(b not in (0, 1) for b in bits):
        return None
    body, chk = bits[:-5], bits[-5:]
    if crc5(body) != chk:
        return None
    k = _int(body[0:3])
    return Msg(TYPES[k], (_int(body[3:11]) - 128) * CELL, (_int(body[11:19]) - 128) * CELL, _int(body[19:22]))


def frame(m: Msg) -> list[int]:
    return PREAMBLE + encode(m)


class StreamDecoder:
    """Cherche des trames dans une suite de symboles (0, 1 ou None = pas lu). Une trame = préambule exact puis 27 bits
    lus ; un symbole manquant dans la trame la fait rejeter (pas de devinette)."""

    def __init__(self):
        self.buf: list = []
        self.got: list[tuple[int, Msg]] = []

    def push(self, t: int, sym) -> Msg | None:
        self.buf.append(sym)
        L = len(PREAMBLE) + NBITS
        if len(self.buf) > 4 * L:
            self.buf = self.buf[-2 * L:]
        if len(self.buf) < L:
            return None
        w = self.buf[-L:]
        if w[:len(PREAMBLE)] != PREAMBLE:
            return None
        m = decode(w[len(PREAMBLE):])
        if m is not None:
            self.got.append((t, m))
        return m
