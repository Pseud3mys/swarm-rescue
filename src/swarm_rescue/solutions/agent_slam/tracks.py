"""Corps mobiles (blessés, autres drones) : suivi avec vitesse et rayons lidar à ne pas prendre pour des murs.

Le capteur sémantique reconnaît mais porte à 200 px, a 35 rayons (un corps passe entre deux) et ne donne qu'une
direction à ~10° ; le lidar porte à 300 px et est précis mais ne reconnaît rien. On fusionne :
  - une détection sémantique crée ou met à jour une piste ; sa position vient des points lidar du même objet ;
  - entre deux détections, la piste avance à sa vitesse, et un petit groupe de points lidar isolé à sa place la
    recale (au-delà de 200 px) ;
  - les rayons qui tombent sur une piste sont retirés (recalage et carte) ;
Les petits groupes isolés jamais reconnus sont traités par isolated.py.

Un blessé ou un drone est « ? » (pas encore sûr), « fixe » ou « mobile ». Un blessé mobile fait des allers-retours à
vitesse constante (~1 px/pas) : seule la direction est estimée. Un fixe ne glisse pas.

Un blessé confirmé n'est jamais oublié : perdu de vue ou parti, sa piste reste en mémoire (`lost`) avec sa dernière
position et la trajectoire vue (`path`), pour le signaler aux autres. Revu près de là, il garde la même piste.
Un drone fixe (garé, ou épave) perdu de vue est gardé aussi, et ses points restent retirés : un drone n'est pas un mur.
Il est oublié quand sa place est vue vide.

Blessé vu porté (le sémantique le marque, `grasped`) : ignoré, il fait partie de son porteur. Sa piste libre d'avant
(la plus proche à moins de TAKEN_GATE) est effacée : pas de trace qui reste derrière (world.py publie alors « oublie »).
Chaque piste a un identifiant stable (`id`) : la mémoire partagée (world.py) la publie sous ce nom.
"""
from __future__ import annotations

import math

import numpy as np

WOUNDED, DRONE = 1, 3
JUMP = 10.0             # px : saut de distance entre deux rayons voisins = deux objets
SMALL = 36.0            # px : largeur maximale d'un corps
BEHIND = 15.0           # px : isolé si le fond est au moins aussi loin derrière, des deux côtés
ON_BODY = 20.0          # px : un impact à moins de ça du centre d'une piste est sur elle
GATE = 40.0             # px : détection associée à la piste la plus proche
VMAX = {WOUNDED: 2.0, DRONE: 11.0}
UNKNOWN, FIXED, MOBILE = "?", "fixe", "mobile"
V_WOUNDED = 1.0         # px/pas : vitesse d'un blessé mobile
COAST = {UNKNOWN: 10, FIXED: 0, MOBILE: 45}     # pas sans nouvelle pendant lesquels la piste continue à sa vitesse
EMPTY = {UNKNOWN: 8, FIXED: 15, MOBILE: 5}      # pas à voir sa place vide avant de la dire perdue
KEEP_N = 5              # mesures à partir desquelles un blessé est gardé en mémoire
PATH_STEP = 12.0        # px : un point de trajectoire tous les ça
MOVED = 28.0            # px : drone s'est éloigné d'autant de sa première position moyenne : mobile
STILL_T, STILL_R = 60, 14.0             # drone suivi aussi longtemps sans s'écarter de plus : fixe
W_MOVED = 12.0          # px : blessé mobile (~1 px/pas) s'écarte vite de son point initial (bruit lidar ~2-4 px)
W_STILL_T, W_STILL_N, W_STILL_R = 16, 8, 7.0    # blessé vu au passage sans pause : classé fixe dès 16 pas / 8 mesures
TAKEN_GATE = 80.0       # px : un blessé vu porté efface la piste de blessé la plus proche à moins de ça
MINE_R = 50.0           # px : blessé porté si près de moi, quand je porte : le mien (rien à effacer)
FRONT = 12.0            # px : rayons lidar d'une détection : à moins de ça derrière le plus proche (sa face)
LIDAR_ONLY_T = {WOUNDED: 100, DRONE: 10}    # pas : recalé au lidar seul au plus autant après le sémantique


def _n(v) -> float:
    """Norme d'un vecteur de 2 valeurs (même résultat que np.linalg.norm, sans son coût d'appel)."""
    return math.hypot(v[0], v[1])


class Track:
    def __init__(self, kind, pos, t):
        self.kind = kind
        self.pos = np.array(pos, float)
        self.vel = np.zeros(2)
        self.t = self.born = t
        self.empty = 0              # pas de suite où sa place est vue vide
        self.cat = UNKNOWN
        self.home = self.pos.copy()     # moyenne des premières mesures
        self.n = 1                      # nombre de mesures
        self.since = t                  # début de la période immobile en cours
        self._max_away = 0.0            # écart max vu par rapport à home (évite de rater un demi-tour)
        self.lost = False               # plus vu à sa place : gardé en mémoire seulement
        self.path = [self.pos.copy()]   # positions vues
        self.id = None                  # identifiant stable (Tracker._new)
        self.t_sem = t                  # dernier pas reconnu par le sémantique (pas un simple groupe lidar)

    def near(self, z) -> float:
        """Distance de z à la piste perdue : sa dernière position, ou sa trajectoire pour un mobile."""
        if self.cat != MOBILE:
            return math.hypot(self.pos[0] - z[0], self.pos[1] - z[1])
        zx, zy = float(z[0]), float(z[1])
        d = math.hypot(self.pos[0] - zx, self.pos[1] - zy)
        for p in self.path:
            dp = math.hypot(p[0] - zx, p[1] - zy)
            if dp < d:
                d = dp
        return d

    def at(self, t):
        if self.lost:
            return self.pos
        dt = t - self.t
        if dt <= 0 or (self.vel[0] == 0.0 and self.vel[1] == 0.0):
            return self.pos
        c = COAST[self.cat]
        return self.pos + self.vel * (dt if dt < c else c)

    def measure(self, z, t, trust=1.0):
        dt = max(t - self.t, 1)
        pred = self.at(t)
        e = np.asarray(z, float) - pred
        self.pos = pred + (0.1 if self.cat == FIXED else 0.4) * trust * e
        self.vel += (0.08 * trust / dt) * e
        n = float(_n(self.vel))
        if n > VMAX[self.kind]:
            self.vel *= VMAX[self.kind] / n
        self.t, self.empty = t, 0
        self.n += 1
        if self.lost:                       # retrouvé : on repart de la mesure, sans élan
            self.pos, self.vel, self.lost = np.asarray(z, float).copy(), np.zeros(2), False
        if _n(self.pos - self.path[-1]) > PATH_STEP:
            self.path.append(self.pos.copy())
        home_n = 4 if self.kind == WOUNDED else 8
        if self.n <= home_n:
            self.home += (np.asarray(z, float) - self.home) / self.n
        away = float(_n(self.pos - self.home))
        if away > self._max_away:
            self._max_away = away
        if self.kind == WOUNDED:
            if self.cat != MOBILE and (away > W_MOVED or self._max_away > W_MOVED + 3.0):
                self.cat = MOBILE
            elif self.cat == UNKNOWN:
                if away > W_STILL_R:
                    self.since = t
                elif t - self.since >= W_STILL_T and self.n >= W_STILL_N:
                    self.cat = FIXED
        else:
            if self.cat != MOBILE and away > MOVED:
                self.cat = MOBILE
            elif self.cat == UNKNOWN:
                if away > STILL_R:
                    self.since = t
                elif t - self.since > STILL_T and self.n > 20:
                    self.cat = FIXED
        if self.cat == FIXED:
            self.vel[:] = 0.0
        elif self.cat == MOBILE and self.kind == WOUNDED and n > 0.15:
            self.vel *= V_WOUNDED / max(float(_n(self.vel)), 1e-6)


class Tracker:
    def __init__(self):
        self.tracks: list = []
        self.on_wounded = None      # rayons du dernier pas posés sur un blessé suivi (filtre de sécurité)
        self.carried_now: list = []     # blessés vus portés par un autre ce pas (le porteur passe d'abord : avoid.py)
        self._next_id = 0

    def _new(self, kind, z, t) -> "Track":
        q = Track(kind, z, t)
        q.id, self._next_id = self._next_id, self._next_id + 1
        self.tracks.append(q)
        return q

    def wounded(self, t):
        return [k for k in self.tracks if k.kind == WOUNDED and not k.lost]

    def bodies(self):
        """Pistes dont les points ne sont pas des murs : suivies, plus les drones fixes perdus de vue."""
        return [q for q in self.tracks if not q.lost or (q.kind == DRONE and q.cat == FIXED)]

    @staticmethod
    def _segments(r, hit):
        """Groupes de rayons voisins sur un même objet : [(indices, isolé)]."""
        n = len(r)
        same = hit & hit[np.arange(n) - 1] & (np.abs(r - r[np.arange(n) - 1]) < JUMP)       # i continue i-1
        starts = np.flatnonzero(hit & ~same)
        out = []
        for s in starts:
            idx = [s]
            j = (s + 1) % n
            while same[j] and j != s:
                idx.append(j)
                j = (j + 1) % n
            before, after = (s - 1) % n, j
            iso = all(not hit[k] or r[k] > r[e] + BEHIND for k, e in ((before, idx[0]), (after, idx[-1])))
            out.append((np.array(idx), iso))
        return out

    def update(self, t, pose, lidar, angles, sem, wall, carrying: bool = False) -> np.ndarray:
        """pose : (x, y, cap) global prévu ; wall(points) -> bool : déjà un mur dans la carte ; carrying : je porte.
        -> rayons à retirer."""
        r = np.asarray(lidar, float)
        hit = np.isfinite(r) & (r < 292.0)
        r0 = np.where(hit, r, 1e4)
        a = angles + pose[2]
        pos = np.array(pose[:2], float)
        P = pos + r0[:, None] * np.stack((np.cos(a), np.sin(a)), 1)
        small = []                              # (indices, centre) des petits groupes isolés
        for idx, iso in self._segments(r0, hit):
            if iso and _n(P[idx[-1]] - P[idx[0]]) <= SMALL:
                c = P[idx].mean(0)
                u = c - pos
                small.append((idx, c + 8.0 * u / max(_n(u), 1e-6)))     # surface -> centre

        # ---- détections reconnues
        used, drop = set(), []
        self.carried_now = []
        dets = sorted(sem if sem is not None else (), key=lambda e: e[3] > 0.5)   # portés en dernier : les pistes
        for k, d, ang, grasped in dets:                 # vues libres ce pas sont déjà prises (used), jamais effacées
            if k not in (WOUNDED, DRONE) or d <= 0:
                continue
            u = np.array((math.cos(pose[2] + ang), math.sin(pose[2] + ang)))
            z = pos + d * u
            near = hit & (np.abs(r0 - d) < 25.0) & (np.abs((angles - ang + math.pi) % (2 * math.pi) - math.pi) < 0.15)
            if near.any():                                  # sa face seulement : les rayons du bord du cône qui passent
                near &= r0 < r0[near].min() + FRONT         # à côté et tapent un amas derrière lui ne comptent pas
            if near.any() and not wall(P[near]).all():                     # position précise : les points lidar
                v = P[near].mean(0) - pos
                z = pos + v + 8.0 * v / max(_n(v), 1e-6)
            if grasped > 0.5:                                               # porté : ignoré, sa vieille piste effacée
                if k == WOUNDED and not (carrying and d < MINE_R):
                    self.carried_now.append(z.copy())
                    near_q = [(_n(q.pos - z), i) for i, q in enumerate(self.tracks) if q.kind == WOUNDED
                              and i not in used and not getattr(q, "held", False)]
                    best = min(near_q, default=(1e9, -1))
                    if best[0] < TAKEN_GATE:
                        drop.append(self.tracks[best[1]])
                        used.add(best[1])
                continue
            free = [(_n(q.at(t) - z), i) for i, q in enumerate(self.tracks)
                    if q.kind == k and i not in used and not q.lost]
            if min(free, default=(1e9, -1))[0] >= GATE:           # personne ici : un blessé déjà connu puis perdu ?
                free += [(q.near(z), i) for i, q in enumerate(self.tracks) if q.kind == k and i not in used and q.lost]
            best = min(free, default=(1e9, -1))
            gate = GATE
            if best[1] >= 0 and self.tracks[best[1]].cat == MOBILE:   # il a pu faire demi-tour pendant qu'on le perdait
                gate = min(GATE + V_WOUNDED * (t - self.tracks[best[1]].t), 100.0)
            if best[0] < gate:
                self.tracks[best[1]].measure(z, t)
                used.add(best[1])
            else:
                self._new(int(k), z, t)
                used.add(len(self.tracks) - 1)
            self.tracks[best[1] if best[0] < gate else -1].t_sem = t     # vu par le sémantique (reconnu) ce pas

        # ---- pistes non reconnues ce pas : un petit groupe à leur place les recale (portage au-delà de 200 px)
        for i, q in enumerate(self.tracks):
            if i in used or q.lost:
                continue
            if t - q.t_sem > LIDAR_ONLY_T[q.kind] and not getattr(q, "held", False):   # suivi au lidar seul : un temps
                continue                            # après le sémantique, sinon un amas immobile le nourrit sans fin
            p = q.at(t)
            best = min(((_n(c - p), c) for _, c in small), key=lambda e: e[0], default=(1e9, None))
            if best[0] < ON_BODY:
                q.measure(best[1], t, trust=0.6)
                continue
            d = float(_n(p - pos))
            if d < 180.0:                       # sa place est-elle vue vide ? (le lidar va nettement plus loin)
                b = math.atan2(p[1] - pos[1], p[0] - pos[0])
                i_ray = int(np.argmin(np.abs((a - b + math.pi) % (2 * math.pi) - math.pi)))
                q.empty = q.empty + 1 if r0[i_ray] > d + 25.0 else 0
        for q in self.tracks:                   # drone fixe perdu de vue : sa place vide -> parti
            if q.lost and q.kind == DRONE:
                d = float(_n(q.pos - pos))
                if d < 180.0:
                    b = math.atan2(q.pos[1] - pos[1], q.pos[0] - pos[0])
                    i_ray = int(np.argmin(np.abs((a - b + math.pi) % (2 * math.pi) - math.pi)))
                    q.empty = q.empty + 1 if r0[i_ray] > d + 25.0 else 0
        self.tracks = [q for q in self.tracks if all(q is not o for o in drop)]
        keep = []
        for q in self.tracks:                   # fantômes et doublons
            if not q.lost and (q.empty > EMPTY[q.cat] or t - q.t > (600 if q.cat == FIXED else 150)):
                if q.n < KEEP_N or (q.kind == DRONE and q.cat != FIXED):   # drone qui bouge, détection fugace
                    continue
                q.pos, q.lost = q.at(q.t).copy(), True
                if q.kind == WOUNDED and q.cat == UNKNOWN:      # gardé : jamais « ? » ; classé selon l'écart observé
                    q.cat = MOBILE if q._max_away > 8.5 else FIXED
                q.vel[:] = 0.0
            if q.lost and q.kind == DRONE and q.empty > EMPTY[FIXED]:
                continue
            if any(o.kind == q.kind and _n(o.at(t) - q.at(t)) < 20.0 for o in keep):
                continue
            keep.append(q)
        self.tracks = keep

        # ---- rayons à retirer
        mask = np.zeros(len(r), bool)
        self.on_wounded = np.zeros(len(r), bool)
        for q in self.bodies():
            on = hit & (np.linalg.norm(P - q.at(t), axis=1) < ON_BODY)
            mask |= on
            if q.kind == WOUNDED:
                self.on_wounded |= on
        return mask
