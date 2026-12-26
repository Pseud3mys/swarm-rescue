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

Blessé vu porté (le sémantique le marque, `grasped`) : ignoré, il fait partie de son porteur. Sa piste d'avant (la
plus proche, à moins de wfusion.TAKEN_GATE, pas revue libre ce pas) est effacée et notée dans `taken_now` : l'agent en fait un
Absent « taken » (world.py). Un blessé que JE porte n'est plus une piste : Hand le garde hors de `tracks` (body.py le
retire à la saisie) et le remet à la pose (étiquette `tag`).
Chaque piste a un identifiant stable (`id`) : la mémoire partagée (world.py) la publie sous ce nom (Present).

Doublons (< 20 px) : la piste gardée est la plus sûre, dans l'ordre (vue maintenant, vue le plus récemment, le plus de
mesures) ; elle prend la catégorie la plus prudente des deux (mobile > fixe > ?).
"""
from __future__ import annotations

import collections
import math
import os

import numpy as np

from . import wfusion as wf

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
KEEP_N = 5              # mesures (blessé : vues sémantiques) à partir desquelles un blessé est gardé en mémoire
PATH_STEP = 12.0        # px : un point de trajectoire tous les ça
MOVED = 28.0            # px : drone s'est éloigné d'autant de sa première position moyenne : mobile
STILL_T, STILL_R = 60, 14.0             # drone suivi aussi longtemps sans s'écarter de plus : fixe
FRONT = 12.0            # px : rayons lidar d'une détection : à moins de ça derrière le plus proche (sa face)
LIDAR_ONLY_T = {WOUNDED: 100, DRONE: 10}    # pas : recalé au lidar seul au plus autant après le sémantique
EMPTY_MARGIN = 25.0     # px : place vue vide si les rayons qui la visent vont au moins autant plus loin

# ---- drones v2 (SLAM_DRONES=2, défaut) : une détection par drone, centre par sa face lidar, affectation globale, Kalman
# Le sémantique renvoie UNE LIGNE PAR RAYON qui touche un corps : un drone à moins de 100 px est touché par 2 à 6 rayons
# (35 rayons, 10,3° d'écart). Avant (SLAM_DRONES=1), chaque rayon était une détection : le 1er mettait la piste à jour,
# les autres créaient des pistes neuves ou prenaient celle d'un voisin, chacun avec sa propre portion de face lidar
# (M02 : jusqu'à 63 pistes en 100 pas pour un drone immobile, sauts de 10 à 20 px d'un pas à l'autre).
DRONES_V2 = os.environ.get("SLAM_DRONES", "2") == "2"
DRONE_R = 10.0          # px : rayon d'un drone (simulateur : drone_abstract, radius=10)
SEM_STEP = 2.0 * math.pi / 35.0     # rad : écart entre deux rayons sémantiques
HIT_R = 20.0            # px : un impact lidar va au point touché (rayon sémantique) le plus proche, à moins de ça
ON_IT = 12.0            # px : un impact plus près du point touché est sur le drone, même si la carte dit « mur » (elle a
                        # souvent gravé l'épave de loin, avant de la reconnaître) ; plus loin, un vrai mur voisin compte
SAME_HIT = 2.0 * DRONE_R + 3.0      # px : deux rayons voisins dont les points touchés sont plus proches : même drone
OBJ_MAX = 2.0 * DRONE_R + 8.0       # px : points touchés d'un groupe plus étalés que ça : deux drones, coupés
DRONE_ACC = 0.5         # px/pas² : écart-type de l'accélération d'un drone (vérité M02 : médiane 0,32, p90 0,61)
DRONE_ALONG = 2.0       # px : bruit de la face lidar le long du rayon
DRONE_ANG = 0.02        # rad : en travers
DRONE_POSE = 1.0        # px : bruit de pose d'un pas à l'autre (l'erreur de pose est surtout un biais lent)
DRONE_GATE = 30.0       # px : jamais d'affectation plus loin de la prévision
DRONE_GATE_MIN = 8.0    # px : toujours acceptée plus près
DRONE_COAST_RESET = 10  # pas sans mesure : la vitesse n'est plus crue (repart de la mesure)


def lidar_sees_empty(r0, a_abs, pos, target, margin: float = EMPTY_MARGIN, half_px: float = 10.0) -> bool:
    """Place `target` vue vide au lidar depuis `pos` : TOUS les rayons du cône que couvrirait un corps là
    (±max(atan2(10, d), 0.04) rad) vont au-delà de d + margin. r0 : portées (inf -> grand), a_abs : angles absolus.
    Un seul rayon (l'ancien test) passait entre deux corps ou à côté d'un corps décalé de quelques px."""
    dx, dy = float(target[0]) - float(pos[0]), float(target[1]) - float(pos[1])
    d = math.hypot(dx, dy)
    b = math.atan2(dy, dx)
    da = np.abs((a_abs - b + math.pi) % (2.0 * math.pi) - math.pi)
    half = max(math.atan2(half_px, max(d, 1e-6)), 0.04)
    m = da < half
    if not m.any():
        m = da <= float(da.min())
    return bool((r0[m] > d + margin).all())


def _n(v) -> float:
    """Norme d'un vecteur de 2 valeurs (même résultat que np.linalg.norm, sans son coût d'appel)."""
    return math.hypot(v[0], v[1])


def drone_objects(px0, py0, th0, rays, r0, hit, Px, Py, angles, wall) -> list:
    """Drones v2 : rayons sémantiques sur des drones [(d, angle relatif)] -> une détection par drone [(centre, R)].

    1. Rayons regroupés : deux rayons voisins (au plus 1,5 écart) dont les points touchés sont à moins de SAME_HIT sont
       le même drone ; un groupe qui s'étale sur plus d'OBJ_MAX est coupé au plus grand écart (drones proches, tas
       d'épaves). Banc hors ligne : découper les corps dans le lidar (sauts de portée, largeur en angle) coupait trop de
       drones seuls en deux sur les parties réelles (M02, MapKill04) ; les rayons sémantiques font mieux.
    2. Impacts lidar : chacun va au point touché (rayon sémantique) le plus proche, à moins de HIT_R ; ceux que la carte
       dit « mur » sont écartés, sauf à moins d'ON_IT de ce point ;
       face d'un groupe : ses impacts, à FRONT du plus proche (fenêtre en angle, ou 16 / 20 px : pareil au banc).
    3. Centre : wf.center_from_face (rayon DRONE_R) ; sans impact lidar : wf.center_from_edge sur le rayon médian.
    Limite connue : deux drones COLLÉS (moins de ~5 px entre eux) à la même distance peuvent faire une seule détection."""
    two_pi = 2.0 * math.pi

    def adiff(a, b):
        return abs((a - b + math.pi) % two_pi - math.pi)

    def far(i, j):
        return math.hypot(hits[i][0] - hits[j][0], hits[i][1] - hits[j][1])
    n = len(rays)
    hits = [(px0 + d * math.cos(th0 + a), py0 + d * math.sin(th0 + a)) for d, a in rays]
    order = sorted(range(n), key=lambda i: rays[i][1] % two_pi)
    groups, cur = [], [order[0]]
    for i in order[1:]:
        j = cur[-1]
        if adiff(rays[i][1], rays[j][1]) <= 1.5 * SEM_STEP and far(i, j) < SAME_HIT:
            cur.append(i)
        else:
            groups.append(cur)
            cur = [i]
    groups.append(cur)
    if len(groups) > 1:                         # le premier et le dernier se touchent peut-être (angle ±π)
        i, j = groups[-1][-1], groups[0][0]
        if adiff(rays[i][1], rays[j][1]) <= 1.5 * SEM_STEP and far(i, j) < SAME_HIT:
            groups[0] = groups.pop() + groups[0]
    parts = []
    while groups:
        g = groups.pop()
        if len(g) >= 2 and max(far(a, b) for a in g for b in g) > OBJ_MAX:
            c = int(np.argmax([far(g[k], g[k + 1]) for k in range(len(g) - 1)])) + 1
            groups += [g[:c], g[c:]]
        else:
            parts.append(g)
    owner = np.full(len(r0), -1, np.intp)
    cand = np.flatnonzero(hit)
    if len(cand):
        hx = np.array([h[0] for h in hits])
        hy = np.array([h[1] for h in hits])
        dh = np.hypot(Px[cand, None] - hx[None, :], Py[cand, None] - hy[None, :])    # impacts x rayons
        best = np.argmin(dh, axis=1)
        keep = dh[np.arange(len(cand)), best] < HIT_R
        cand, best = cand[keep], best[keep]
        if len(cand):
            wl = np.asarray(wall(np.column_stack((Px[cand], Py[cand]))), bool)
            wl &= dh[keep].min(axis=1) >= ON_IT
            owner[cand[~wl]] = best[~wl]
    out = []
    for g in parts:
        idx = np.flatnonzero(np.isin(owner, g))
        if len(idx):
            idx = idx[r0[idx] < float(r0[idx].min()) + FRONT]
            z, R = wf.center_from_face(px0, py0, Px[idx], Py[idx], DRONE_R)
            v = (float(z[0]) - px0, float(z[1]) - py0)
            R = wf.meas_cov(v[0], v[1], DRONE_ALONG, DRONE_ANG) - np.eye(2) * (wf.POSE_SIG ** 2 - DRONE_POSE ** 2)
        else:
            d, a = rays[g[len(g) // 2]]
            z, R = wf.center_from_edge(px0, py0, d, th0 + a, DRONE_R)
        out.append((np.asarray(z, float), R))
    return out




class Track:
    def __init__(self, kind, pos, t):
        self.kind = kind
        self.pos = np.array(pos, float)
        self.vel = np.zeros(2)
        self.t = self.born = t
        self.empty = 0              # pas de suite où sa place est vue vide
        self.cat = UNKNOWN
        self.home = self.pos.copy()     # moyenne des premières mesures
        self.n = 1                      # nombre de mesures (blessé : vues sémantiques seulement)
        self.since = t                  # début de la période immobile en cours
        self._max_away = 0.0            # écart max vu par rapport à home (évite de rater un demi-tour)
        self.lost = False               # plus vu à sa place : gardé en mémoire seulement
        self.path = [self.pos.copy()]   # positions vues
        self.id = None                  # identifiant stable (Tracker._new)
        self.t_sem = t                  # dernier pas reconnu par le sémantique (pas un simple groupe lidar)
        self.tag = None                 # blessé posé par moi : "relais" | "mur" (métadonnée publiée, world.py)
        self.P = np.eye(2) * 64.0       # fusion v2 (wfusion.py) : covariance de la position (px²)
        self.mob_sure = False           # fusion v2 : vu bouger franchement (jamais remis fixe)
        self.hist: list = []            # fusion v2 : [(pas, x, y, σ)] mesures de la fenêtre wf.HIST_T
        self.Pk = None                  # drones v2 : covariance 4x4 de (x, y, vx, vy) ; l'état est (pos, vel)
        self.z = None                   # drones v2 : dernière mesure brute (centre de la face)
        self.gain = None                # drones v2 : gain 4x2 de la mesure de ce pas (Tracker.recale)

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

    def p_pred(self, t) -> np.ndarray:
        """Fusion v2 : covariance de la position prévue au pas t."""
        dt = max(t - self.t, 0)
        q = wf.Q_MOBILE if self.cat == MOBILE else wf.Q_FIXED
        if self.lost:
            q = wf.Q_MOBILE
        return self.P + np.eye(2) * (q * dt)

    def _measure_v2(self, z, t, R, sem=True) -> None:
        """Fusion v2 : filtre de Kalman sur la position (fixe : position constante ; mobile : avance à sa vitesse),
        classement fixe / mobile par le test de vitesse (wfusion.velocity_test), réversible."""
        z = np.asarray(z, float)
        if R is None:
            R = np.eye(2) * wf.BODY_SIG ** 2
        if self.lost:                       # retrouvé : on repart de la mesure, sans élan
            self.pos, self.vel, self.lost = z.copy(), np.zeros(2), False
            self.P = np.array(R, float)
        else:
            pred = self.at(t)
            P = self.p_pred(t)
            S = P + R
            K = P @ np.linalg.inv(S)
            self.pos = pred + K @ (z - pred)
            self.P = (np.eye(2) - K) @ P
        self.t, self.empty = t, 0
        self.n += bool(sem)
        self.hist.append((t, float(z[0]), float(z[1]), wf.sig_of(R)))
        while self.hist and t - self.hist[0][0] > wf.HIST_T:
            self.hist.pop(0)
        if _n(self.pos - self.path[-1]) > PATH_STEP:
            self.path.append(self.pos.copy())
        if sem and self.n <= 4:
            self.home += (z - self.home) / self.n
        away = float(_n(self.pos - self.home))
        if away > self._max_away:
            self._max_away = away
        r = wf.velocity_test(self.hist)
        if r is not None:
            (vx, vy), se, spread, span, sig = r
            sp = math.hypot(vx, vy)
            if sp >= wf.MOB_V and sp >= wf.MOB_T * se:
                self.cat = MOBILE
                self.vel = np.array((vx, vy)) * (V_WOUNDED / sp)
                if spread >= wf.MOB_SURE_SPREAD:    # vu bouger franchement : mobile pour de bon (un blessé ne
                    self.mob_sure = True            # change pas de nature ; seule une étiquette fausse se corrige)
            elif self.cat == UNKNOWN:
                if span >= wf.FIX_SPAN and len(self.hist) >= wf.FIX_N and sp + 2.0 * se < wf.MOB_V:
                    self.cat = FIXED
            elif self.cat == MOBILE and not self.mob_sure:     # « mobile » sur une preuve faible : corrigé
                if (span >= wf.FIX_BACK_SPAN and spread < wf.FIX_BACK_SPREAD and sig <= wf.FIX_BACK_SIG
                        and sp + 2.0 * se < wf.MOB_V):
                    self.cat = FIXED
        if self.cat != MOBILE:
            self.vel[:] = 0.0

    def lost_cat(self) -> str:
        """Catégorie d'un blessé « ? » qu'on perd de vue (gardé : jamais « ? »)."""
        r = wf.velocity_test(self.hist)
        if r is not None:
            (vx, vy), se, *_ = r
            sp = math.hypot(vx, vy)
            if sp >= wf.MOB_V and sp >= 2.5 * se:
                return MOBILE
        return FIXED

    def _measure_drone(self, z, t, R) -> None:
        """Drones v2 : Kalman à vitesse constante (accélération blanche DRONE_ACC). L'état est (pos, vel) lui-même :
        une écriture directe de pos / vel ailleurs reste valable. Même modèle pour un drone fixe (cat)."""
        z = np.asarray(z, float)
        if self.lost or self.Pk is None or t - self.t > DRONE_COAST_RESET:
            self.pos, self.vel = z.copy(), np.zeros(2)
            self.Pk = np.diag((R[0, 0], R[1, 1], 4.0, 4.0))
            self.lost = False
            self.gain = np.eye(4, 2)
        else:
            dt = float(max(t - self.t, 1))
            F = np.eye(4)
            F[0, 2] = F[1, 3] = dt
            g = np.array((0.5 * dt * dt, 0.5 * dt * dt, dt, dt))
            q2 = DRONE_ACC ** 2
            Q = np.zeros((4, 4))
            for i in range(4):
                for j in range(4):
                    if i % 2 == j % 2:
                        Q[i, j] = g[i] * g[j] * q2
            x = np.concatenate((self.pos, self.vel))
            x = F @ x
            P = F @ self.Pk @ F.T + Q
            S = P[:2, :2] + R
            K = P[:, :2] @ np.linalg.inv(S)
            x = x + K @ (z - x[:2])
            P = P - K @ P[:2, :]
            self.gain = K
            self.pos, self.vel, self.Pk = x[:2].copy(), x[2:].copy(), 0.5 * (P + P.T)
        self.z = z
        self.t, self.empty = t, 0
        self.n += 1
        if _n(self.pos - self.path[-1]) > PATH_STEP:
            self.path.append(self.pos.copy())
        home_n = 8
        if self.n <= home_n:
            self.home += (z - self.home) / self.n
        away = float(_n(self.pos - self.home))
        if away > self._max_away:
            self._max_away = away
        if self.cat != MOBILE and away > MOVED:
            self.cat = MOBILE
        elif self.cat == UNKNOWN:
            if away > STILL_R:
                self.since = t
            elif t - self.since > STILL_T and self.n > 20:
                self.cat = FIXED
        n = float(_n(self.vel))
        if n > VMAX[DRONE]:
            self.vel *= VMAX[DRONE] / n
            n = VMAX[DRONE]

    def p_drone(self, t) -> np.ndarray:
        """Drones v2 : covariance (2x2) de la position prévue au pas t."""
        if self.Pk is None:
            return np.eye(2) * 100.0
        dt = float(max(t - self.t, 0))
        P = self.Pk
        return (P[:2, :2] + dt * (P[:2, 2:] + P[2:, :2]) + dt * dt * P[2:, 2:]
                + np.eye(2) * (DRONE_ACC * 0.5 * dt * dt) ** 2)

    def measure(self, z, t, trust=1.0, R=None, sem=True):
        """sem : reconnu par le sémantique ce pas ; False : simple petit groupe lidar à sa place. Pour un blessé, il
        déplace la piste mais ne la confirme pas (`n` ne compte que les vues sémantiques)."""
        if self.kind == WOUNDED:
            self._measure_v2(z, t, R, sem)
            return
        if DRONES_V2:
            if R is None:
                R = np.eye(2) * (wf.BODY_SIG ** 2 / max(trust, 0.1))
            self._measure_drone(z, t, R)
            return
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
        home_n = 8
        if self.n <= home_n:
            self.home += (np.asarray(z, float) - self.home) / self.n
        away = float(_n(self.pos - self.home))
        if away > self._max_away:
            self._max_away = away
        if self.cat != MOBILE and away > MOVED:         # drone (les blessés passent par _measure_v2)
            self.cat = MOBILE
        elif self.cat == UNKNOWN:
            if away > STILL_R:
                self.since = t
            elif t - self.since > STILL_T and self.n > 20:
                self.cat = FIXED
        if self.cat == FIXED:
            self.vel[:] = 0.0


class Tracker:
    def __init__(self):
        self.tracks: list = []
        self.on_wounded = None      # rayons du dernier pas posés sur un blessé suivi (filtre de sécurité)
        self.carried_now: list = []     # blessés vus portés par un autre ce pas (un disque de plus pour leur porteur : forces.py).
                                        # Aussi quand je porte, même tout près : deux porteurs nez à nez doivent se
                                        # voir porteurs, sinon chacun croit l'autre à vide et aucun ne cède (règle E)
        self.taken_now: list = []       # [(pas vu, position, catégorie)] : mes pistes effacées ce pas, blessé vu porté
        self._next_id = 0
        self._last_scan = None

    def _new(self, kind, z, t) -> "Track":
        q = Track(kind, z, t)
        q.id, self._next_id = self._next_id, self._next_id + 1
        self.tracks.append(q)
        return q

    def recale(self, t, g0, g1) -> None:
        """Drones v2 : le suivi passe avant le recalage du pas (il dit quoi masquer), donc avec la pose PRÉVUE g0, dont le
        cap tremble (1,3° à l'odométrie : 3 px à 130 px, corrélé d'un pas à l'autre). Une fois la pose recalée g1
        connue, la mesure z devient z' = g1 o g0^-1 (z) et le Kalman, linéaire, se corrige du gain x (z' - z)."""
        d = float(g1[2]) - float(g0[2])
        c, s = math.cos(d), math.sin(d)
        for q in self.tracks:
            if q.kind != DRONE or q.t != t or q.gain is None or q.lost:
                continue
            dx, dy = float(q.z[0]) - float(g0[0]), float(q.z[1]) - float(g0[1])
            z = np.array((float(g1[0]) + c * dx - s * dy, float(g1[1]) + s * dx + c * dy))
            x = q.gain @ (z - q.z)
            q.pos, q.vel, q.z, q.gain = q.pos + x[:2], q.vel + x[2:], z, None

    def wounded(self, t):
        return [k for k in self.tracks if k.kind == WOUNDED and not k.lost]

    def seen(self, t):
        """Pistes mesurées à ce pas (sémantique, ou petit groupe lidar à leur place) : elles seules disent « ceci n'est
        pas un mur ». Une position supposée (piste prolongée ou gardée sans la voir) peut être sur un vrai mur."""
        return [q for q in self.tracks if not q.lost and q.t == t]

    def unseen_places(self, t):
        """Dernières positions vues des corps qui ne bougent sans doute pas (blessés, drones fixes), pas vus à ce pas."""
        return [q.pos for q in self.tracks if q.t != t
                and ((q.kind == WOUNDED and not q.lost) or (q.kind == DRONE and q.cat == FIXED))]

    def _assoc_v2(self, dets, t, used) -> None:
        """Fusion v2 : blessés vus libres ce pas -> pistes. Rayons sur un même blessé regroupés (wf.CLUSTER_R) ;
        affectation globale à la distance de Mahalanobis la plus faible d'abord (porte wf.GATE_CHI2, bornée à
        wf.GATE_MAX px, élargie pour un mobile pas vu depuis un moment) ; sinon une piste perdue proche (sa trajectoire
        pour un mobile) ; sinon une piste neuve."""
        cl = wf.cluster(dets)
        cands = []
        for i, q in enumerate(self.tracks):
            if q.kind != WOUNDED or i in used or q.lost:
                continue
            cap = wf.GATE_MAX
            if q.cat == MOBILE:
                cap = min(wf.GATE_MAX + V_WOUNDED * max(t - q.t, 0), 100.0)
            cands.append((i, q.at(t), q.p_pred(t), cap))
        done = set()
        for i, j in wf.assign(cl, cands):
            z, R = cl[j][0], cl[j][1]
            self.tracks[i].measure(z, t, R=R)
            self.tracks[i].t_sem = t
            used.add(i)
            done.add(j)
        for j, (z, R, _) in enumerate(cl):
            if j in done:
                continue
            best_d, best_i = 1e9, -1
            for i, q in enumerate(self.tracks):
                if q.kind == WOUNDED and i not in used and q.lost:
                    dq = q.near(z)
                    if dq < best_d:
                        best_d, best_i = dq, i
            gate = GATE
            if best_i >= 0 and self.tracks[best_i].cat == MOBILE:
                gate = min(GATE + V_WOUNDED * (t - self.tracks[best_i].t), 100.0)
            if best_d < gate:
                q = self.tracks[best_i]
                q.measure(z, t, R=R)
                q.t_sem = t
                used.add(best_i)
            else:
                q = self._new(WOUNDED, z, t)
                q.P = np.array(R, float)
                q.hist = [(t, float(z[0]), float(z[1]), wf.sig_of(R))]
                used.add(len(self.tracks) - 1)
                q.t_sem = t

    def _assoc_drones(self, objs, t, used) -> None:
        """Drones v2 : une détection par drone (drone_objects) -> pistes. Affectation globale, la plus petite distance
        de Mahalanobis d'abord (porte χ² wf.GATE_CHI2, ou moins de DRONE_GATE_MIN px ; jamais au-delà de DRONE_GATE) ;
        sinon une piste perdue proche ; sinon une piste neuve."""
        cands = []
        for i, q in enumerate(self.tracks):
            if q.kind != DRONE or i in used or q.lost:
                continue
            P = q.p_drone(t) if q.Pk is not None else np.eye(2) * 15.0 ** 2
            cands.append((i, q.at(t), P, DRONE_GATE))
        pairs = []
        for j, (z, R) in enumerate(objs):
            for i, pred, P, cap in cands:
                e = z - pred
                dist = math.hypot(float(e[0]), float(e[1]))
                if dist >= cap:
                    continue
                m2 = wf.maha2(e, P + R)
                if dist < DRONE_GATE_MIN or m2 < wf.GATE_CHI2:
                    pairs.append((m2, dist, i, j))
        pairs.sort()
        ui, done = set(), set()
        for _, _, i, j in pairs:
            if i in ui or j in done:
                continue
            ui.add(i)
            done.add(j)
            q = self.tracks[i]
            q.measure(objs[j][0], t, R=objs[j][1])
            q.t_sem = t
            used.add(i)
        for j, (z, R) in enumerate(objs):
            if j in done:
                continue
            best_d, best_i = 1e9, -1
            for i, q in enumerate(self.tracks):
                if q.kind == DRONE and i not in used and q.lost:
                    dq = q.near(z)
                    if dq < best_d:
                        best_d, best_i = dq, i
            if best_d < GATE:
                q = self.tracks[best_i]
                q.measure(z, t, R=R)
                q.t_sem = t
                used.add(best_i)
            else:
                q = self._new(DRONE, z, t)
                q.Pk = np.diag((R[0, 0], R[1, 1], 4.0, 4.0))
                q.z = np.asarray(z, float).copy()
                q.gain = np.eye(4, 2)
                q.t_sem = t
                used.add(len(self.tracks) - 1)

    @staticmethod
    def _segments(r, hit):
        """Groupes de rayons voisins sur un même objet : [(indices, isolé)]."""
        n = len(r)
        r_prev = np.empty(n, r.dtype)
        r_prev[0] = r[-1]
        r_prev[1:] = r[:-1]
        h_prev = np.empty(n, bool)
        h_prev[0] = hit[-1]
        h_prev[1:] = hit[:-1]
        same = hit & h_prev & (np.abs(r - r_prev) < JUMP)       # i continue i-1
        starts = np.flatnonzero(hit & ~same)
        same_l = same.tolist()
        hit_l = hit.tolist()
        r_l = r.tolist()
        out = []
        for s in starts.tolist():
            idx = [s]
            j = (s + 1) % n
            while same_l[j] and j != s:
                idx.append(j)
                j = (j + 1) % n
            before = (s - 1) % n
            iso = ((not hit_l[before] or r_l[before] > r_l[idx[0]] + BEHIND)
                   and (not hit_l[j] or r_l[j] > r_l[idx[-1]] + BEHIND))
            out.append((np.array(idx, np.intp), iso))
        return out

    def update(self, t, pose, lidar, angles, sem, wall, carrying: bool = False) -> np.ndarray:
        """pose : (x, y, cap) global prévu ; wall(points) -> bool : déjà un mur dans la carte ; carrying : je porte
        (sans effet sur les blessés vus portés : le mien est invisible à mes capteurs, voir `carried_now`).
        -> rayons à retirer."""
        r = np.asarray(lidar, float)
        hit = np.isfinite(r) & (r < 292.0)
        r0 = np.where(hit, r, 1e4)
        a = angles + pose[2]
        px0, py0 = float(pose[0]), float(pose[1])
        pos = np.array((px0, py0), float)
        Px = px0 + r0 * np.cos(a)
        Py = py0 + r0 * np.sin(a)
        P = np.column_stack((Px, Py))
        segs = self._segments(r0, hit)
        self._last_scan = (r0, hit, P, segs)
        small = []                              # (indices, centre) des petits groupes isolés
        for idx, iso in segs:
            if not iso:
                continue
            i0, i1 = int(idx[0]), int(idx[-1])
            if math.hypot(float(Px[i1] - Px[i0]), float(Py[i1] - Py[i0])) <= SMALL:
                cx = float(Px[idx].mean())
                cy = float(Py[idx].mean())
                ux, uy = cx - px0, cy - py0
                un = math.hypot(ux, uy)
                inv = 8.0 / (un if un > 1e-6 else 1e-6)
                small.append((idx, np.array((cx + ux * inv, cy + uy * inv))))     # surface -> centre

        # ---- détections reconnues
        used, drop = set(), []
        self.carried_now = []
        self.taken_now = []
        dets = sorted(sem, key=lambda e: e[3] > 0.5) if (sem is not None and len(sem)) else ()
        two_pi = 2.0 * math.pi
        pending = []                     # fusion v2 : blessés vus libres ce pas, (z, R), associés ensemble (_assoc_v2)
        drone_rays = []                  # drones v2 : (d, angle relatif) de chaque rayon sémantique sur un drone
        for row in dets:                 # vues libres ce pas sont déjà prises (used), jamais effacées
            k, d, ang, grasped = row[0], row[1], row[2], row[3]
            if (k != WOUNDED and k != DRONE) or d <= 0:
                continue
            d, ang = float(d), float(ang)
            if DRONES_V2 and k == DRONE:
                drone_rays.append((d, ang))
                continue
            th_a = float(pose[2]) + ang
            z = np.array((px0 + d * math.cos(th_a), py0 + d * math.sin(th_a)))
            R = None
            if k == WOUNDED:                 # le point touché est sûr : seuls les points lidar tout près de lui sont de
                                             # ce blessé. La carte n'a pas son mot à dire : elle a souvent gravé le blessé
                                             # comme un mur avant qu'il soit reconnu (la moitié de ses points et plus)
                near = hit & (np.hypot(Px - z[0], Py - z[1]) < wf.FACE_R)
                if near.any():
                    near &= r0 < float(r0[near].min()) + FRONT
                if near.any():
                    z, R = wf.center_from_face(px0, py0, Px[near], Py[near], wf.WOUNDED_R)
                else:                        # sémantique seul : le rayon touche le bord, le centre est derrière
                    z, R = wf.center_from_edge(px0, py0, d, th_a, wf.WOUNDED_R)
            else:
                near = hit & (np.abs(r0 - d) < 25.0) & (np.abs((angles - ang + math.pi) % two_pi - math.pi) < 0.15)
                if near.any():                                  # sa face seulement : les rayons du bord du cône qui passent
                    near &= r0 < float(r0[near].min()) + FRONT  # à côté et tapent un amas derrière lui ne comptent pas
                if near.any() and not wall(P[near]).all():                     # position précise : les points lidar
                    vx = float(Px[near].mean()) - px0
                    vy = float(Py[near].mean()) - py0
                    vn = math.hypot(vx, vy)
                    inv = 8.0 / (vn if vn > 1e-6 else 1e-6)
                    z = np.array((px0 + vx + vx * inv, py0 + vy + vy * inv))
            zx, zy = float(z[0]), float(z[1])
            if k == WOUNDED and grasped <= 0.5:
                pending.append((z, R))
                continue
            if pending:               # les vues libres d'abord (les portés viennent après : tri ci-dessus)
                self._assoc_v2(pending, t, used)
                pending = []
            if grasped > 0.5:                                               # porté : ignoré, sa vieille piste effacée
                if k == WOUNDED:                    # jamais le mien : le simulateur le cache à mes capteurs
                                                    # (invisible_when_grasped) ; près de moi, c'est un autre porteur
                    self.carried_now.append(z.copy())
                    best_d, best_i = 1e9, -1
                    for i, q in enumerate(self.tracks):
                        if q.kind == WOUNDED and i not in used:
                            dq = math.hypot(float(q.pos[0]) - zx, float(q.pos[1]) - zy)
                            if dq < best_d:
                                best_d, best_i = dq, i
                    if best_d < wf.TAKEN_GATE:
                        q = self.tracks[best_i]
                        drop.append(q)
                        used.add(best_i)
                        self.taken_now.append((int(q.t), q.pos.copy(), q.cat))
                continue
            best_d, best_i = 1e9, -1
            for i, q in enumerate(self.tracks):
                if q.kind == k and i not in used and not q.lost:
                    qp = q.at(t)
                    dq = math.hypot(float(qp[0]) - zx, float(qp[1]) - zy)
                    if dq < best_d:
                        best_d, best_i = dq, i
            if best_d >= GATE:           # personne ici : un blessé déjà connu puis perdu ?
                for i, q in enumerate(self.tracks):
                    if q.kind == k and i not in used and q.lost:
                        dq = q.near(z)
                        if dq < best_d:
                            best_d, best_i = dq, i
            gate = GATE
            if best_i >= 0 and self.tracks[best_i].cat == MOBILE:   # il a pu faire demi-tour pendant qu'on le perdait
                gate = min(GATE + V_WOUNDED * (t - self.tracks[best_i].t), 100.0)
            if best_d < gate:
                self.tracks[best_i].measure(z, t)
                used.add(best_i)
                self.tracks[best_i].t_sem = t
            else:
                q_new = self._new(int(k), z, t)
                used.add(len(self.tracks) - 1)
                q_new.t_sem = t     # vu par le sémantique (reconnu) ce pas
        if pending:
            self._assoc_v2(pending, t, used)
        if drone_rays:
            objs = drone_objects(px0, py0, float(pose[2]), drone_rays, r0, hit, Px, Py, angles, wall)
            self._assoc_drones(objs, t, used)

        # ---- pistes non reconnues ce pas : un petit groupe à leur place les recale (portage au-delà de 200 px)
        drones_now = [(float(q.pos[0]), float(q.pos[1])) for i, q in enumerate(self.tracks)
                      if i in used and q.kind == DRONE and q.t == t]
        for i, q in enumerate(self.tracks):
            if i in used or q.lost:
                continue
            if t - q.t_sem > LIDAR_ONLY_T[q.kind]:  # suivi au lidar seul : un temps
                continue                            # après le sémantique, sinon un amas immobile le nourrit sans fin
            p = q.at(t)
            qx, qy = float(p[0]), float(p[1])
            best_d, best_c = 1e9, None
            for _, c in small:
                if q.kind == WOUNDED and any(math.hypot(float(c[0]) - dx, float(c[1]) - dy) < ON_BODY
                                             for dx, dy in drones_now):
                    continue                        # amas = un drone reconnu ce pas (son porteur) : pas le blessé
                dc = math.hypot(float(c[0]) - qx, float(c[1]) - qy)
                if dc < best_d:
                    best_d, best_c = dc, c
            if best_d < ON_BODY:
                q.measure(best_c, t, trust=0.6, sem=False)
                continue
            d = math.hypot(qx - px0, qy - py0)
            if d < 180.0:                       # sa place est-elle vue vide ? (le lidar va nettement plus loin)
                q.empty = q.empty + 1 if lidar_sees_empty(r0, a, pos, (qx, qy)) else 0
        for q in self.tracks:                   # drone fixe perdu de vue : sa place vide -> parti
            if q.lost and q.kind == DRONE:
                qx, qy = float(q.pos[0]), float(q.pos[1])
                if math.hypot(qx - px0, qy - py0) < 180.0:
                    q.empty = q.empty + 1 if lidar_sees_empty(r0, a, pos, (qx, qy)) else 0
        if drop:
            drop_ids = {id(o) for o in drop}
            self.tracks = [q for q in self.tracks if id(q) not in drop_ids]
        keep = []
        keep_pts = []
        self.tracks.sort(key=lambda q: (q.lost, -q.t, -q.n))     # doublons : la plus sûre d'abord (gardée)
        for q in self.tracks:                   # fantômes et doublons
            if not q.lost and (q.empty > EMPTY[q.cat] or t - q.t > (600 if q.cat == FIXED else 150)):
                if q.n < KEEP_N or (q.kind == DRONE and q.cat != FIXED):   # drone qui bouge, détection fugace
                    continue
                q.pos, q.lost = q.at(q.t).copy(), True
                if q.kind == WOUNDED and q.cat == UNKNOWN:      # gardé : jamais « ? » ; classé selon l'écart observé
                    q.cat = q.lost_cat()
                q.vel[:] = 0.0
            if q.lost and q.kind == DRONE and q.empty > EMPTY[FIXED]:
                continue
            qp = q.at(t)
            qx, qy = float(qp[0]), float(qp[1])
            dup = False
            for o, ox, oy in keep_pts:
                if o.kind == q.kind and (ox - qx) ** 2 + (oy - qy) ** 2 < 400.0:
                    dup = True
                    if o.kind == WOUNDED and q.mob_sure and not o.mob_sure:   # seul un mobile sûr l'emporte
                        o.cat, o.mob_sure = MOBILE, True
                    if o.tag is None and q.tag is not None:
                        o.tag = q.tag
                    break
            if dup:
                continue
            keep.append(q)
            keep_pts.append((q, qx, qy))
        self.tracks = keep

        # ---- rayons à retirer
        mask = np.zeros(len(r), bool)
        self.on_wounded = np.zeros(len(r), bool)
        ob2 = ON_BODY * ON_BODY
        for q in self.seen(t):                  # vus à ce pas seulement : sous une position supposée, l'impact est
            qx, qy = float(q.pos[0]), float(q.pos[1])       # peut-être un vrai mur (il est gravé et sert au recalage)
            if (qx - px0) ** 2 + (qy - py0) ** 2 > 315.0 * 315.0:
                continue
            on = hit & ((Px - qx) ** 2 + (Py - qy) ** 2 < ob2)
            mask |= on
            if q.kind == WOUNDED:
                self.on_wounded |= on
        return mask
