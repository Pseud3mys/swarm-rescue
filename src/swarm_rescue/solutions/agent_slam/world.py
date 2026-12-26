"""Mémoire partagée d'un drone (PLAN_CERVEAU.md, étape 2) : ce que l'essaim sait des blessés, des drones, du centre de
secours et des épaves, construit sur net.py (flux « etat », relayé par tous, dernière version par clé).

Ce que chaque drone publie (clé -> données), en SON repère global (corrigé à la réception par Slam.to_mine) :
  ("drone",)            (pas, x, y, mission, porte)                   tous les DRONE_EVERY pas
  ("w_pres", id)        (x, y, catégorie, tag)                         Present : ma piste de blessé confirmée
                                                                       (n >= KEEP_N, ou posée par moi : tag), Item.t =
                                                                       dernier pas où je l'ai vu (jamais le pas d'envoi) ;
                                                                       republiée si elle bouge de MOVE px, change de
                                                                       catégorie / tag, ou tous les WOUNDED_EVERY pas revue
                                                                       None : retirée (ma piste n'existe plus : saisie,
                                                                       annulée par un Absent, fondue dans un doublon)
  ("w_abs", gx, gy, dur) (x, y, r, kind)                               Absent : plus de blessé là au pas Item.t ; case de
                                                                       ABS_Q px ; dur = kind annule toutes les catégories
  ("secours",)          (x, y)                                         quand il change de plus de MOVE px
  ("centre",)           (x0, y0, x1, y1)                               boîte des points de sa surface vus par mon
                                                                       sémantique, à chaque changement : corps plein, rien à explorer
                                                                       dedans (frontiers.py)
  ("depose",)           octets (drop_zone.DropZone.pack)               ma zone de dépose ouverte : cases d'où mon
                                                                       sémantique a touché le centre ; tous les PUB_EVERY
                                                                       pas si elle a grandi
  ("epave", (x, y), n)  (pas de la coupure, x, y, numéro du mort, r)   épave confirmée (zones.py), une fois par mort ;
                                                                       numéro None : inconnu ; r : rayon de son disque
  ("oranges",)          [(x, y, pas, r)]                               mes épaves possibles (orange), remplacées à chaque
                                                                       changement
  ("vide", x, y)        (x, y)                                         place orange vue vide au pas Item.t
  ("porte", kind, x, y) (x, y, ux, uy)                                 passage sans radio / sans GPS (zones.gates), une fois
  ("home",)             (x, y)                                         ma place de départ (zone de retour), une fois
  ("closed", gx, gy)    (x, y)                                         frontière fermée (atteinte, restée frontière) ; case
                                                                       de CLOSED_Q px ; horodatée par Item.t
  ("opening", gx, gy)   (x, y, longueur)                               mur disparu (slam.openings) ; annule toute frontière
                                                                       fermée plus ancienne à moins de OPEN_R px (net.py,
                                                                       patron P3 : fait / anti-fait horodatés, permanents)
  ("soupcons",)         [(origine, x, y, ux, uy, pas)]                 mes soupçons en cours, remplacés à chaque changement

Blessés (docs/AUDIT_UNIFICATION_AGENT_SLAM.md, § 4.3, patron P3) : au sol, un blessé est présent (Present) ou absent
(Absent) ; porté, il n'est nulle part au sol (le porteur l'a retiré de ses pistes et l'annonce dans `carrying`).
Un Present (t_p, p, cat) est annulé par un Absent (t_a, a, r, kind) si t_p < t_a et |p - a| < r, et :
  - kind "taken"      : saisi là (par moi, ou vu porté par un autre près de ma piste) -> toutes catégories ;
  - kind "empty_far"  : place vue vide au sémantique (wfusion.sem_sees_empty, EMPTY_N vues) -> « fixe » seulement (un mobile
                        a pu juste s'écarter : prudence, mieux vaut un candidat de trop qu'un blessé oublié) ;
  - kind "empty_site" : visite sur place, aucun blessé vu autour -> toutes catégories.
(t_p < t_a strict : un blessé vu au même pas que l'Absent est un autre, juste à côté.)
Plus d'états « tenu / pris / sauve / oublie », ni d'ancres : la saisie annule toutes les annonces d'avant ; une pose
(relais, chute) est une piste neuve, vue après la saisie, donc plus récente que l'Absent. Une livraison au centre
ne publie rien.

apply_absent : un seul point d'entrée (le mien ou un reçu) : gardé (index par case), annonces annulées purgées de
wounded_rx, et l'agent prévenu (on_absent : mes pistes, ma cible). wounded() est pur (aucune écriture d'état) et
mis en cache par pas et version. Fusion : par fraîcheur, à moins de GATE px ; la plus récente donne la position et
l'étiquette, la catégorie la plus prudente (mobile > fixe > ?) l'emporte. Même résultat chez tous ceux qui ont les
mêmes données.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from . import wfusion as wf
from .drop_zone import DropZone
from .tracks import FIXED, GATE, KEEP_N, MOBILE, UNKNOWN, V_WOUNDED, WOUNDED

DRONE_EVERY = 10        # pas entre deux annonces de ma position
WOUNDED_EVERY = 100     # pas : une piste inchangée est republiée (preuve qu'elle tient)
MOVE = 15.0             # px : un blessé (ou le centre) qui a bougé d'autant est republié
STALE = 60              # pas sans nouvelle d'un drone (direct ou relayé) : muet, pour le crochet Zones.missing
CLOSED_Q = 20.0         # px : case d'une frontière fermée ou d'une ouverture (clé de publication)
OPEN_R = 120.0          # px : une ouverture plus récente rouvre les frontières fermées à moins de ça
ABS_Q = 20.0            # px : case d'un Absent (clé de publication, index)
R_TAKE = wf.R_TAKE        # px : rayon d'un Absent « taken » à ma saisie (annonces du groupe saisi retirées à part, wfusion)
MERGE_MAX = 100.0       # px : écart au plus entre deux annonces d'un même blessé mobile (il a marché V_WOUNDED x ecart de pas)
R_TAKEN_SEEN = 25.0     # px : rayon d'un Absent « taken » vu (blessé porté par un autre, sur ma piste)
R_EMPTY_FAR = 30.0      # px : rayon d'un Absent « empty_far » (place vue vide de loin, multi-rayons)
R_EMPTY_SITE = 50.0     # px : rayon d'un Absent « empty_site » (visite sur place)
HARD = ("taken", "empty_site")      # Absent qui annulent toutes les catégories (empty_far : « fixe » seulement)
_R_MAX = max(R_TAKE, R_TAKEN_SEEN, R_EMPTY_FAR, R_EMPTY_SITE)


def cancels(t_p, p, cat, a) -> bool:
    """L'Absent a = (t_a, x, y, r, kind) annule-t-il un Present (t_p, p, cat) ? (règle P3, la même partout)."""
    t_a, x, y, r, kind = a
    return t_p < t_a and math.hypot(p[0] - x, p[1] - y) < r and (kind in HARD or cat == FIXED)


def box_of(pts, box=None):
    """Plus petite boîte (x0, y0, x1, y1), au px, qui contient les points (x, y) et la boîte `box` ; None : rien."""
    pts = [(p[0], p[1]) for p in pts] + ([] if box is None else [box[:2], box[2:]])
    if not pts:
        return None
    x, y = zip(*pts)
    return tuple(float(round(v)) for v in (min(x), min(y), max(x), max(y)))


def drop_cancelled(tracks, a) -> list:
    """Pistes de blessés (tracks.Track) que l'Absent a annule (même règle que pour les Present reçus)."""
    return [q for q in tracks if q.kind == WOUNDED and cancels(int(q.t), q.pos, q.cat, a)]


def _merge_gate(g, t_old, cat) -> float:
    """Écart au plus entre la position d'un groupe (la plus fraîche) et une annonce plus ancienne pour que ce soit le
    même blessé : GATE ; deux annonces de blessé mobile (~1 px/pas) : plus large du chemin qu'il a pu faire entre les
    deux (comme Tracker pour mes pistes perdues). Sans ça l'ancienne annonce d'un mobile qui a marché reste un fantôme
    tant que personne ne la visite (F02 : 21 visées sur des places d'où le blessé était parti)."""
    if g.cat != MOBILE or cat != MOBILE:
        return GATE
    return min(GATE + V_WOUNDED * max(g.t - t_old, 0), MERGE_MAX)


@dataclass
class Wounded:
    """Un blessé au sol tel que l'essaim le croit (Present non annulé)."""
    pos: np.ndarray
    t: int                              # dernier pas où quelqu'un l'a vu
    cat: str
    sources: list = field(default_factory=list)   # [(origine, id)]
    mine: object = None                 # ma piste (tracks.Track) s'il en fait partie
    tag: object = None                  # None | "relais" | "mur" : posé là exprès (métadonnée pour le cerveau)

    @property
    def state(self) -> str:
        """Résumé lisible (journal, vue) : « pose » (posé exprès), « perdu » (ma piste ne le voit plus), « libre »."""
        if self.tag is not None:
            return "pose"
        return "perdu" if self.mine is not None and self.mine.lost else "libre"


class World:
    def __init__(self, me: int):
        self.me = me
        self.home = None                # ma place de départ (posée par l'agent) : publiée une fois
        self.drones: dict = {}          # origine -> (pas, x, y, mission, porte), en mon repère
        self.wounded_rx: dict = {}      # (origine, id) -> (pas vu, x, y, cat, tag) : Present reçus non annulés
        self.rescue_rx: dict = {}       # origine -> (x, y)
        self.drop = DropZone()          # zone de dépose ouverte : la mienne et les reçues
        self.centre_rx: dict = {}       # origine -> (x0, y0, x1, y1) : boîte du centre de secours vue par lui
        self.wrecks_rx: dict = {}       # (origine, clé) -> (pas de la coupure, x, y, numéro du mort ou None, rayon)
        self.oranges_rx: dict = {}      # origine -> [(x, y, pas, rayon)] : épaves possibles vues par les autres
        self.empties_rx: dict = {}      # (origine, clé) -> (pas, x, y) : places orange vues vides par les autres
        self._pub_w: dict = {}          # id -> (pas vu publié, x, y, cat, tag)
        self.absents: dict = {}         # (gx, gy) -> {(origine, dur): (pas, x, y, r, kind)} : Absent (miens + reçus)
        self._pub_a: list = []          # mes Absent à publier : (clé, données, pas)
        self._pub_pres: list = []       # mes Present à publier : (clé, données, pas vu)
        self._wver = 0                  # version de wounded_rx / absents (cache de wounded())
        self._wcache = None             # (clé, groupes) : wounded()
        self.on_absent = None           # crochet de l'agent : on_absent((pas, x, y, r, kind)) (pistes, cible)
        self._pub_r = None
        self._pub_ce = None             # boîte du centre publiée
        self._pub_wrecks: set = set()
        self.gates_rx: dict = {}        # (origine, kind, x, y) -> (x, y, ux, uy), en mon repère
        self.homes_rx: dict = {}        # origine -> (x, y) : places de départ (la mienne comprise), en mon repère
        self.closed_rx: dict = {}       # (origine, gx, gy) -> (pas, x, y) : frontières fermées (les miennes comprises)
        self.open_rx: dict = {}         # (origine, gx, gy) -> (pas, x, y, longueur) : ouvertures (les miennes comprises)
        self._pub_home = None
        self._pub_c: list = []          # mes frontières fermées / ouvertures à publier : (clé, données, pas)
        self._pub_open: dict = {}       # indice dans slam.openings -> (clé, pas, milieu) déjà publiés
        self._closed_cache = None       # (version, points) : closed_points
        self._cver = 0                  # version de closed_rx / open_rx
        self.suspects_rx: dict = {}     # origine de l'annonceur -> [(suspect, x, y, ux, uy, pas)], en mon repère
        self._pub_g: set = set()
        self._pub_s = None
        self._pub_o: tuple = ()
        self._n_empty = 0
        self._last_drone = -10 ** 9

    # ------------------------------------------------------------------ réception
    def comm_in(self, it, fr=None) -> bool:
        """Donnée du flux « etat » de l'agent ; False si elle n'est pas pour moi. fr : la conversion commune des
        positions reçues (Slam.to_mine / dir_to_mine) ; None : aucune."""
        k = it.key[0]

        def move(x, y):
            if fr is None:
                return float(x), float(y)
            p = fr.to_mine(it.origin, (x, y))
            return float(p[0]), float(p[1])

        def gate(x, y, ux, uy):                        # passage : position déplacée, direction tournée
            if fr is None:
                return float(x), float(y), float(ux), float(uy)
            u = fr.dir_to_mine(it.origin, (ux, uy), (x, y))
            return (*move(x, y), float(u[0]), float(u[1]))

        if k == "drone":
            t, x, y, kind, carrying, *rest = it.data
            old = self.drones.get(it.origin)
            if old is not None and old[0] > t:          # relais en retard : une nouvelle plus ancienne ne remplace pas
                return True                             # la dernière (zones.py : faux « nouvelle de lui »)
            self.drones[it.origin] = (t, *move(x, y), kind, carrying, bool(rest[0]) if rest else True)
        elif k == "w_pres":
            src = (it.origin, it.key[1])
            if it.data is None:                            # retirée par son auteur (piste saisie, annulée, fondue)
                if self.wounded_rx.pop(src, None) is not None:
                    self._wver += 1
                return True
            x, y, cat, tag = it.data
            p = move(x, y)
            if self.cancelled(int(it.t), p, cat):          # déjà annulé (Absent reçu avant lui) : rien à garder
                if self.wounded_rx.pop(src, None) is not None:
                    self._wver += 1
                return True
            self.wounded_rx[src] = (int(it.t), *p, cat, tag)
            self._wver += 1
        elif k == "w_abs":
            x, y, r, kind = it.data
            self._absent(it.origin, int(it.t), move(x, y), float(r), str(kind))
        elif k == "secours":
            self.rescue_rx[it.origin] = move(*it.data)
        elif k == "centre":
            self.centre_rx[it.origin] = (*move(*it.data[:2]), *move(*it.data[2:]))
        elif k == "depose":
            self.drop.receive(it.origin, it.data, move)
        elif k == "epave":
            t, x, y, who, r = it.data
            self.wrecks_rx[(it.origin, *it.key[1:])] = (t, *move(x, y), who, float(r))
        elif k == "oranges":
            self.oranges_rx[it.origin] = [(*move(x, y), int(t), float(r)) for x, y, t, r in it.data]
        elif k == "vide":
            self.empties_rx[(it.origin, *it.key[1:])] = (int(it.t), *move(*it.data))
        elif k == "porte":
            self.gates_rx[(it.origin, *it.key[1:])] = gate(*it.data)
        elif k == "home":
            self.homes_rx[it.origin] = move(*it.data)
        elif k == "closed":
            x, y = it.data
            self.closed_rx[(it.origin, *it.key[1:])] = (int(it.t), *move(x, y))
            self._cver += 1
        elif k == "opening":
            x, y, size = it.data
            self.open_rx[(it.origin, *it.key[1:])] = (int(it.t), *move(x, y), float(size))
            self._cver += 1
        elif k == "soupcons":
            self.suspects_rx[it.origin] = [(o, *gate(x, y, ux, uy), t) for o, x, y, ux, uy, t in it.data]
        else:
            return False
        return True

    # ------------------------------------------------------------------ Absent (patron P3)
    def _absent(self, origin, t, p, r, kind) -> None:
        """Un Absent (le mien ou reçu) : gardé (le plus récent par case, origine et dureté), Present annulés purgés,
        agent prévenu. Idempotent : le même Absent reçu deux fois ne change rien."""
        x, y = float(p[0]), float(p[1])
        cell = (int(round(x / ABS_Q)), int(round(y / ABS_Q)))
        slot = (origin, kind in HARD)
        box = self.absents.setdefault(cell, {})
        old = box.get(slot)
        if old is not None and (old[0], old[3]) >= (t, r):
            return
        a = (int(t), x, y, float(r), kind)
        box[slot] = a
        self._wver += 1
        for src in [k for k, v in self.wounded_rx.items() if cancels(v[0], v[1:3], v[3], a)]:
            del self.wounded_rx[src]                      # annulé : plus jamais lu (un Present plus récent le refera)
        if self.on_absent is not None:
            self.on_absent(a)

    def apply_absent(self, t, pos, r, kind) -> None:
        """Mon Absent au pas t : gardé, appliqué (mes pistes, ma cible : on_absent) et dit à tous (P3, permanent)."""
        x, y = float(pos[0]), float(pos[1])
        key = ("w_abs", int(round(x / ABS_Q)), int(round(y / ABS_Q)), kind in HARD)
        self._pub_a.append((key, (x, y, float(r), kind), int(t)))
        self._absent(self.me, int(t), (x, y), float(r), kind)

    def taken(self, t, pos) -> None:
        """Je viens de saisir un blessé en `pos` : Absent « taken » là (mon annonce sous le nom de sa piste est
        retirée à part, _presents_out)."""
        # le blessé saisi est le groupe (wounded()) le plus proche de pos ; ses annonces sont retirées une à une
        # (petit Absent sur chacune), plus un Absent de wf.R_TAKE px là où il était. Plus de grand rayon qui effaçait
        # un voisin.
        p = (float(pos[0]), float(pos[1]))
        best, best_d = None, 1e9
        for g in self.wounded([], None):
            d = math.hypot(g.pos[0] - p[0], g.pos[1] - p[1])
            if d < best_d:
                best, best_d = g, d
        pts = []
        if best is not None and best_d < wf.TAKE_GROUP_R:
            for src in best.sources:
                v = self.wounded_rx.get(src)
                if v is not None and math.hypot(v[1] - p[0], v[2] - p[1]) > wf.R_TAKE - wf.R_TAKE_SRC:
                    pts.append((v[1], v[2]))
        self.apply_absent(t, p, wf.R_TAKE, "taken")
        for q in pts:
            self.apply_absent(t, q, wf.R_TAKE_SRC, "taken")

    def taken_places(self) -> list:
        """Places où un blessé a été pris (Absent « taken », les miens et ceux reçus) : une par case d'ABS_Q px."""
        out = []
        for box in self.absents.values():
            a = max((a for a in box.values() if a[4] == "taken"), default=None, key=lambda a: a[0])
            if a is not None:
                out.append((a[1], a[2]))
        return out

    def cancelled(self, t_p, p, cat) -> bool:
        """Un Present (t_p, p, cat) est-il annulé par un Absent connu ? (cases voisines seulement)"""
        gx, gy = int(round(p[0] / ABS_Q)), int(round(p[1] / ABS_Q))
        k = int(math.ceil(_R_MAX / ABS_Q)) + 1
        A = self.absents
        if not A:
            return False
        for ix in range(gx - k, gx + k + 1):
            for iy in range(gy - k, gy + k + 1):
                box = A.get((ix, iy))
                if box and any(cancels(t_p, p, cat, a) for a in box.values()):
                    return True
        return False

    # ------------------------------------------------------------------ publication
    @staticmethod
    def track_state(q) -> str:
        """Résumé lisible d'une de mes pistes (vue, journal)."""
        if getattr(q, "tag", None) is not None:
            return "pose"
        return "perdu" if q.lost else "libre"

    def _presents_out(self, tracks, t) -> list:
        """Mes Present à publier : (clé, données, pas vu). Une piste publiée qui disparaît (saisie, annulée par un
        Absent, fondue dans un doublon) est retirée sous son nom (données None, LWW) : sans ça sa dernière annonce
        resterait chez les autres là où ils l'ont placée à la réception ; or sans GPS, l'Absent spatial, converti
        plus tard dans un repère qui a dérivé, peut tomber à plus de r px d'elle (F03 : fantôme 700 pas)."""
        out = []
        for q in tracks:
            if q.kind != WOUNDED or getattr(q, "id", None) is None:
                continue
            tag = getattr(q, "tag", None)
            if q.n < KEEP_N and tag is None:              # piste pas encore confirmée : rien
                continue
            tq, x, y = int(q.t), float(q.pos[0]), float(q.pos[1])
            old = self._pub_w.get(q.id)
            if old is not None and old[3] == q.cat and old[4] == tag:
                if tq <= old[0]:                          # rien de neuf vu depuis
                    continue
                if math.hypot(x - old[1], y - old[2]) < MOVE and tq - old[0] < WOUNDED_EVERY:
                    continue
            self._pub_w[q.id] = (tq, x, y, q.cat, tag)
            out.append((("w_pres", q.id), (x, y, q.cat, tag), tq))
        live = {q.id for q in tracks if q.kind == WOUNDED and getattr(q, "id", None) is not None}
        for i in [i for i in self._pub_w if i not in live]:     # piste disparue : annonce retirée
            del self._pub_w[i]
            out.append((("w_pres", i), None, int(t)))
        return out

    def comm_out(self, t, pos, kind, carrying, tracks, rescue, wrecks, zones=None, gps_ok: bool = True,
                 centre=None) -> list:
        """[(flux, clé, données)] à publier ce pas."""
        out = []
        if t - self._last_drone >= DRONE_EVERY and pos is not None:
            self._last_drone = t
            out.append(("etat", ("drone",), (t, float(pos[0]), float(pos[1]), str(kind), bool(carrying), bool(gps_ok))))
        self._pub_pres = self._presents_out(tracks, t)      # horodatés au pas vu : meta_out
        if rescue is not None and (self._pub_r is None or np.linalg.norm(rescue - self._pub_r) > MOVE):
            self._pub_r = np.array(rescue, float)
            out.append(("etat", ("secours",), (float(rescue[0]), float(rescue[1]))))
        if centre is not None and centre != self._pub_ce:   # boîte du centre vue par moi (Body.centre_box)
            self._pub_ce = centre
            out.append(("etat", ("centre",), centre))
        drop = self.drop.pack(t)
        if drop is not None:
            out.append(("etat", ("depose",), drop))
        for w in wrecks:
            key = (int(round(w[0] / 20)), int(round(w[1] / 20)))
            who, t_dead, r = w[2:5]
            if (key, who, t_dead) not in self._pub_wrecks:
                self._pub_wrecks.add((key, who, t_dead))
                out.append(("etat", ("epave", key, who), (int(t_dead), float(w[0]), float(w[1]), who, float(r))))
        if zones is not None:
            out += self._zones_out(zones)
        if self.home is not None and self._pub_home is None:
            self._pub_home = (float(self.home[0]), float(self.home[1]))
            self.homes_rx[self.me] = self._pub_home
            out.append(("etat", ("home",), self._pub_home))
        return out

    def meta_out(self) -> list:
        """[(flux, clé, données, pas)] : frontières fermées, ouvertures, Present et Absent en attente (horodatés :
        Item.t est le pas du fait, pas celui de l'envoi)."""
        out = [("etat", key, d, t) for key, d, t in self._pub_c + self._pub_pres + self._pub_a]
        self._pub_c, self._pub_pres, self._pub_a = [], [], []
        return out

    def note_empties(self, facts) -> None:
        """Places orange que j'ai vues vides (Zones.empties, une liste qui ne fait que grandir) : dites à tous."""
        for t, x, y in facts[self._n_empty:]:
            self._pub_c.append((("vide", int(round(x)), int(round(y))), (x, y), int(t)))
        self._n_empty = len(facts)

    # ------------------------------------------------------------------ frontières fermées / ouvertures (patron P3)
    def add_closed(self, t, pt) -> None:
        """Frontière fermée par moi au pas t (atteinte, restée frontière) : gardée et dite à tous."""
        x, y = float(pt[0]), float(pt[1])
        key = (int(round(x / CLOSED_Q)), int(round(y / CLOSED_Q)))
        self.closed_rx[(self.me, *key)] = (int(t), x, y)
        self._cver += 1
        self._pub_c.append((("closed", *key), (x, y), int(t)))

    def note_openings(self, openings) -> None:
        """Ouvertures vues par mon SLAM (slam.openings : [(pas, milieu, longueur)], une entrée peut grandir) :
        gardées et dites à tous, chacune une fois (et de nouveau si elle a bougé de plus de CLOSED_Q px)."""
        for i, (t, mid, size) in enumerate(openings):
            x, y = float(mid[0]), float(mid[1])
            old = self._pub_open.get(i)
            if old is not None and math.hypot(old[2][0] - x, old[2][1] - y) < CLOSED_Q:
                continue
            key = (int(round(x / CLOSED_Q)), int(round(y / CLOSED_Q)))
            self._pub_open[i] = (key, int(t), (x, y))
            self.open_rx[(self.me, *key)] = (int(t), x, y, float(size))
            self._cver += 1
            self._pub_c.append((("opening", *key), (x, y, float(size)), int(t)))

    def closed_points(self) -> list:
        """Frontières fermées encore valables (les miennes et celles reçues) : une ouverture plus récente à moins de
        OPEN_R px les rouvre. Même résultat chez tous ceux qui ont les mêmes données."""
        if self._closed_cache is not None and self._closed_cache[0] == self._cver:
            return self._closed_cache[1]
        ops = list(self.open_rx.values())
        pts = [np.array((x, y)) for _, (tc, x, y) in sorted(self.closed_rx.items())
               if not any(to > tc and math.hypot(x - ox, y - oy) <= OPEN_R for to, ox, oy, _ in ops)]
        self._closed_cache = (self._cver, pts)
        return pts

    def own_closed(self) -> list:
        """Mes frontières fermées encore valables."""
        ops = list(self.open_rx.values())
        return [np.array((x, y)) for (o, *_), (tc, x, y) in sorted(self.closed_rx.items()) if o == self.me
                and not any(to > tc and math.hypot(x - ox, y - oy) <= OPEN_R for to, ox, oy, _ in ops)]

    def homes(self) -> dict:
        """origine -> place de départ (np.array), la mienne comprise."""
        return {o: np.array(p, float) for o, p in self.homes_rx.items()}

    def _zones_out(self, z) -> list:
        """Passages (une fois chacun) et soupçons (liste remplacée quand elle change) de zones.py."""
        out = []
        for kind in ("radio", "gps"):
            for g in z.gates[kind]:
                key = ("porte", kind, int(round(g[0])), int(round(g[1])), int(round(10 * g[2])))
                if key not in self._pub_g:
                    self._pub_g.add(key)
                    out.append(("etat", key, tuple(g)))
        cur = tuple(sorted((o, *s) for o, s in z.suspects.items()))
        if cur != self._pub_s:
            self._pub_s = cur
            out.append(("etat", ("soupcons",), [tuple(c) for c in cur]))
        cur = tuple(sorted(z.oranges()))
        if cur != self._pub_o:
            self._pub_o = cur
            out.append(("etat", ("oranges",), list(cur)))
        return out

    # ------------------------------------------------------------------ lecture
    def wounded(self, tracks, t=None) -> list:
        """Blessés au sol : mes pistes et les Present reçus, moins ceux qu'un Absent annule, fusionnés. Pur (n'écrit
        rien) ; avec t, mis en cache pour ce pas (même pas, mêmes données, mêmes pistes : même résultat)."""
        key = None
        if t is not None:
            key = (int(t), self._wver, id(tracks), len(tracks))
            if self._wcache is not None and self._wcache[0] == key:
                return self._wcache[1]
        ent = []
        for q in tracks:
            if q.kind == WOUNDED:
                p = (float(q.pos[0]), float(q.pos[1]))
                if not self.cancelled(int(q.t), p, q.cat):
                    ent.append(((self.me, getattr(q, "id", -1)), int(q.t), p, q.cat, getattr(q, "tag", None), q))
        for src, (tp, x, y, cat, tag) in self.wounded_rx.items():
            if src[0] != self.me:                         # les miens : mes pistes font foi (déjà dedans)
                ent.append((src, tp, (x, y), cat, tag, None))
        ent.sort(key=lambda e: (-e[1], e[0]))
        groups: list = []
        for src, tp, p, cat, tag, q in ent:
            g = next((g for g in groups if math.hypot(g.pos[0] - p[0], g.pos[1] - p[1]) < _merge_gate(g, tp, cat)), None)
            if g is None:
                groups.append(Wounded(np.array(p, float), tp, cat, [src], q, tag))
                continue
            g.sources.append(src)
            if q is not None and g.mine is None:
                g.mine = q
            if g.cat == UNKNOWN and cat != UNKNOWN:       # l'annonce classée la plus fraîche (tri ci-dessus)
                g.cat = cat
        if key is not None:
            self._wcache = (key, groups)
        return groups

    def rescue(self, own):
        """Centre de secours : le mien, sinon un reçu (celui du plus petit identifiant : le même chez tous, quel que
        soit l'ordre d'arrivée)."""
        if own is not None:
            return own
        return np.array(self.rescue_rx[min(self.rescue_rx)], float) if self.rescue_rx else None

    def centre(self, own):
        """Boîte (x0, y0, x1, y1) du centre de secours d'après tout l'essaim : la mienne (own) et les reçues ;
        None : jamais vu. Un drone seul n'en voit souvent qu'une face."""
        return box_of([p for b in self.centre_rx.values() for p in (b[:2], b[2:])], own)

    def wrecks(self) -> list:
        """Épaves confirmées par les autres, sauf celles dont le « mort » a reparlé depuis sa coupure."""
        return [(x, y) for x, y, _ in self.wreck_discs()]

    def wreck_discs(self) -> list:
        """[(x, y, rayon)] : les disques interdits de ces épaves."""
        return [(x, y, r) for t, x, y, who, r in self.wrecks_rx.values()
                if who is None or who not in self.drones or self.drones[who][0] <= t]

    def deaths(self) -> list:
        """[(pas de la coupure, numéro)] des morts identifiés par les autres."""
        return [(t, who) for t, _, _, who, _ in self.wrecks_rx.values() if who is not None]

    def empties(self) -> list:
        """[(pas, x, y)] : places orange vues vides par les autres."""
        return list(self.empties_rx.values())

    def gates(self, kind) -> list:
        """Passages que d'autres ont annoncés (sans doublon avec les miens : c'est Zones qui fusionne)."""
        return [g for (o, k, *_), g in self.gates_rx.items() if k == kind]

    def mute(self, t) -> list:
        """Drones dont personne n'a de nouvelle depuis STALE pas (ni directe ni relayée)."""
        return [o for o, d in self.drones.items() if t - d[0] > STALE]

    def alive_at(self, x, y, r, since, r_nogps=None) -> bool:
        """Preuve de vie : un drone annoncé à moins de r px de (x, y) depuis le pas `since`."""
        rn = r if r_nogps is None else max(r, r_nogps)
        return any(d[0] >= since and math.hypot(d[1] - x, d[2] - y) < (r if (len(d) <= 5 or d[5]) else rn)
                   for d in self.drones.values())
