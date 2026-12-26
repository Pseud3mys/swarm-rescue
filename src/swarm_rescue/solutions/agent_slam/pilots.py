"""Pilotes interchangeables : une même entrée (DriveIn), une même sortie (avant, latéral, rotation ou None).

    pilot = PILOTS["rapide"]()
    fwd, lat, rot = pilot.step(DriveIn(pos=..., theta=..., vel=..., path=..., lidar=..., angles=..., clear=...))

rot = None : le pilote ne choisit pas le cap (l'appelant garde le sien, « face à la marche »).

| Nom | Pour | Principe |
|---|---|---|
| ancien | référence | suivi de route + filtre de sécurité (motion.py), sans rien changer |
| rapide | drone seul, suivi précis | ligne de course dans la place libre autour de la route, profil de vitesse exact |
| porteur | blessé tenu devant | la route pour le drone ET le blessé, cap tenu sur la route, filtre avec le blessé |
| remorque | blessé tenu derrière | même ligne ; le drone avance à reculons, nez vers le blessé qui traîne ; jamais d'arrêt pour le cap ; bascule vers devant en marche |
| sprint | drone seul, zone connue, grands trajets | route tirée en droites (vue directe), mêmes lignes, marge plus faible |

Physique (simulateur, mesurée) : v' = 0,95 v + a u, |u| <= 1 ; a = 0,55 à vide, 0,55 / 3 en portant (masse 150 au lieu
de 50 ; config.ACC_CARRY = 0,18, arrondi prudent). Dans un virage tenu, la poussée doit couvrir la traînée (0,05 v) et la courbure (v² k) : (0,05 v)² + (v² k)² <= a².
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from . import motion
from .config import ACC, ACC_CARRY, ACC_PAIR, CARRIER_LEVER, DRAG, ROT_MAX, SAFE_R, V_MAX, V_MAX_CARRY, V_MAX_PAIR   # table physique unique

ROT = ROT_MAX             # rad/pas pour une commande de rotation de 1
END = 40.0                # px de route restante : l'approche finale est celle de l'ancien suivi
SAFE = SAFE_R             # px : centre du drone -> impact (corps 12 à 17 px)


@dataclass
class DriveIn:
    pos: np.ndarray                   # monde, px
    theta: float                      # cap (rad)
    vel: np.ndarray                   # monde, px/pas
    path: object = None               # route (N, 2), monde ; None : pas de route
    lidar: object = None              # distances brutes
    angles: object = None             # angles des rayons (repère drone)
    ignore: object = None             # rayons à ignorer (le corps qu'on vise)
    soft: object = None               # rayons sur un blessé (approchés de plus près)
    carrying: bool = False
    want: object = None               # vitesse imposée (monde) : la route est ignorée
    real: object = None               # où je suis sur la route (pos en est écartée par les murs vus : forces.bend)
    v_cap: object = None              # plafond de vitesse du mode
    seen: object = None               # px de route vus devant (s'arrêter avant l'inconnu)
    clear: object = None              # grille de place libre (px au mur), [ix, iy] ; route.RoutePlanner.clear
    origin: object = None             # coin de la grille
    cell: float = 6.0
    load_off: float = 0.0             # rad : direction du blessé tenu par rapport au cap
    lever: float = CARRIER_LEVER      # px : centre du drone -> centre du blessé tenu
    load: object = None               # Load du blessé tenu (le plus juste) ; sinon lever et load_off
    t: int = 0
    carry: str = "devant"             # côté du blessé tenu (carry_side.py) : devant, derriere, bascule
    nose: bool = True                 # False : n'importe lequel des quatre côtés peut mener (drone seul, sans blessé visé)
    flip: int = 0                     # bascule : sens de rotation du cap imposé (+1 / -1), 0 : le plus court
    pair: bool = False                # blessé porté à deux (binôme accroché) : profil ACC_PAIR / V_MAX_PAIR


def to_body(u, theta):
    c, s = math.cos(theta), math.sin(theta)
    return np.array((c * u[0] + s * u[1], -s * u[0] + c * u[1]))


def turn_err(heading, theta, nose=True) -> float:
    """Erreur de cap. Le drone pousse et voit autant dans tous les sens, et son corps est carré : sans blessé à viser
    (nose faux), le côté le plus proche mène. Aucun demi-tour sur place, donc pas de coins qui balaient un couloir étroit."""
    err = _wrap(heading - theta)
    return err if nose else (err + 0.25 * math.pi) % (0.5 * math.pi) - 0.25 * math.pi


def face_motion(vel, theta, nose=True) -> float:
    """Cap vers la marche (celui de base.Navigator.rotation)."""
    if math.hypot(vel[0], vel[1]) < 1.5:
        return 0.0
    err = turn_err(math.atan2(vel[1], vel[0]), theta, nose)
    return float(np.clip(1.5 * err, -0.6, 0.6)) if abs(err) > 0.1 else 0.0


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def push_default(v_next, vel, carrying, pair=False):
    """Poussée (monde) du contrôleur par défaut : celle qui donne v_next au pas suivant. Pas bornée ici : le filtre de
    sécurité retire d'abord ce qu'un mur refuse, puis ramène au disque unité.
    pair : blessé porté à deux (accélération ACC_PAIR)."""
    u = (np.asarray(v_next, float) - DRAG * np.asarray(vel, float)) / (
        (ACC_PAIR if pair else ACC_CARRY) if carrying else ACC)
    return u


def secure_default(u, vel, theta, lidar, angles, ignore, carrying, soft=None, body=None, body_vel=None):
    """Filtre de sécurité du contrôleur par défaut (motion.safety : freiner avant chaque impact, longer un mur),
    en repère monde. body, body_vel : rayons sur un autre drone et sa vitesse (monde)."""
    if lidar is None:
        return u / max(float(np.linalg.norm(u)), 1.0)
    R = np.array(((math.cos(theta), math.sin(theta)), (-math.sin(theta), math.cos(theta))))
    return R.T @ motion.safety(R @ np.asarray(u, float), R @ np.asarray(vel, float), lidar, angles, ignore, carrying,
                               soft, body, None if body is None else np.asarray(body_vel, float) @ R.T)


# ---------------------------------------------------------------------------------------------- ligne de course
def resample(P, h):
    P = np.asarray(P, float)
    seg = np.linalg.norm(np.diff(P, axis=0), axis=1)
    s = np.concatenate(([0.0], np.cumsum(seg)))
    if s[-1] < 1e-6:
        return P[:1].copy(), np.zeros(1)
    q = np.append(np.arange(0.0, s[-1], h), s[-1])
    if len(q) > 2 and q[-1] - q[-2] < 0.3 * h:
        q = np.delete(q, -2)
    return np.stack((np.interp(q, s, P[:, 0]), np.interp(q, s, P[:, 1])), 1), q


def _project(P, pos):
    """(indice du segment, t, abscisse) du point de P le plus proche de pos."""
    seg = np.diff(P, axis=0)
    L2 = np.maximum((seg ** 2).sum(1), 1e-9)
    t = np.clip(((pos - P[:-1]) * seg).sum(1) / L2, 0.0, 1.0)
    d = ((P[:-1] + seg * t[:, None] - pos) ** 2).sum(1)
    k = int(np.argmin(d))
    return k, float(t[k])


def _lookup(clear, origin, cell, Q):
    c = np.floor((Q - origin) / cell).astype(int)
    c[..., 0] = np.clip(c[..., 0], 0, clear.shape[0] - 1)
    c[..., 1] = np.clip(c[..., 1], 0, clear.shape[1] - 1)
    return clear[c[..., 0], c[..., 1]]


class Line:
    """Ligne lissée autour d'une route : points tous les H px, abscisse, vitesse permise en chaque point."""

    def __init__(self, P, V, ended: bool):
        self.P = P
        seg = np.diff(P, axis=0)
        self.len = np.maximum(np.linalg.norm(seg, axis=1), 1e-9)
        self.T = np.vstack((seg / self.len[:, None], seg[-1:] / self.len[-1])) if len(seg) else np.array([[1.0, 0.0]])
        self.s = np.concatenate(([0.0], np.cumsum(self.len)))
        self.V = V
        self.ended = ended
        self.k = 0                    # dernier segment trouvé (recherche locale)

    def locate(self, pos):
        """Abscisse du point le plus proche (cherché près du dernier : pas de saut à travers un mur)."""
        lo, hi = max(self.k - 2, 0), min(self.k + 8, len(self.P) - 1)
        if hi <= lo:
            return 0.0
        k, t = _project(self.P[lo:hi + 1], pos)
        self.k = lo + k
        return float(self.s[self.k] + t * self.len[self.k])

    def at(self, s):
        s = float(np.clip(s, 0.0, self.s[-1]))
        i = int(np.clip(np.searchsorted(self.s, s, "right") - 1, 0, len(self.P) - 2)) if len(self.P) > 1 else 0
        if len(self.P) < 2:
            return self.P[0], self.T[0], float(self.V[0])
        f = (s - self.s[i]) / self.len[i]
        p = self.P[i] + f * (self.P[i + 1] - self.P[i])
        v = self.V[i] + f * (self.V[i + 1] - self.V[i])
        return p, self.T[i], float(v)


def racing_line(pos, vel, path, clear, origin, cell, *, reach=420.0, h=10.0, r_line=22.0, band=40.0, w_ref=0.02):
    """Points de la ligne : la route coupée à `reach`, chaque point glissé sur sa normale (dans la place libre, à r_line
    px au moins des murs, à `band` px au plus de la route) pour que la courbure soit la plus faible possible.

    Moindres carrés des différences secondes + petit rappel vers la route, sous bornes (ensemble actif). Le premier
    point est le drone ; un point virtuel derrière lui, dans le sens de sa vitesse, impose la tangente de départ.
    Rend (points, fin de route atteinte)."""
    P = np.asarray(path, float)
    if len(P) < 2:
        return np.array([pos, P[-1]]), True
    k, t = _project(P, pos)
    start = P[k] + t * (P[k + 1] - P[k])
    rest = np.vstack((start, P[k + 1:]))
    seg = np.linalg.norm(np.diff(rest, axis=0), axis=1)
    s = np.concatenate(([0.0], np.cumsum(seg)))
    ended = s[-1] <= reach
    if not ended:
        j = int(np.searchsorted(s, reach))
        f = (reach - s[j - 1]) / max(seg[j - 1], 1e-9)
        rest = np.vstack((rest[:j], rest[j - 1] + f * (rest[j] - rest[j - 1])))
    C, _ = resample(rest, h)
    C[0] = pos                                   # la ligne part du drone
    n = len(C)
    if n < 4 or clear is None:
        return C, ended
    # normales d'une version très lissée (pas d'éventail aux angles droits de la route)
    S = C.copy()
    for _ in range(6):
        S[1:-1] = 0.25 * S[:-2] + 0.5 * S[1:-1] + 0.25 * S[2:]
    Tg = np.gradient(S, axis=0)
    Tg /= np.maximum(np.linalg.norm(Tg, axis=1), 1e-9)[:, None]
    N = np.stack((-Tg[:, 1], Tg[:, 0]), 1)
    # bornes : intervalle libre autour de 0 sur la normale
    al = np.arange(-band, band + 0.1, 3.0)
    mid = len(al) // 2
    Q = C[:, None, :] + al[None, :, None] * N[:, None, :]
    ok = _lookup(clear, origin, cell, Q) >= r_line
    bad = ~ok
    left = np.where(bad[:, :mid].any(1), mid - np.argmax(bad[:, :mid][:, ::-1], 1), 0)
    right = np.where(bad[:, mid + 1:].any(1), mid + np.argmax(bad[:, mid + 1:], 1), len(al) - 1)
    lo, hi = al[left], al[right]
    lo[bad[:, mid]] = 0.0
    hi[bad[:, mid]] = 0.0
    # variables : alpha_1 .. alpha_{n-1} ; P_i = C_i + alpha_i N_i ; P_-1 virtuel (fixe)
    sp = float(np.linalg.norm(vel))
    m = n - 1
    rows = []                                   # (coefficients sur P_{i-1}, P_i, P_{i+1}) -> D2
    if sp > 1.0:
        back = pos - h * np.asarray(vel, float) / sp
        Cext = np.vstack((back, C))
        Next = np.vstack((np.zeros(2), N))
        fixed = 2                               # P_-1 et P_0 fixes
    else:
        Cext, Next, fixed = C, N, 1
    ne = len(Cext)
    # matrice D2 (ne-2, ne) puis colonnes des variables
    D2 = np.zeros((ne - 2, ne))
    idx = np.arange(ne - 2)
    D2[idx, idx], D2[idx, idx + 1], D2[idx, idx + 2] = 1.0, -2.0, 1.0
    Ax = D2[:, fixed:] * Next[fixed:, 0][None, :]
    Ay = D2[:, fixed:] * Next[fixed:, 1][None, :]
    bx, by = D2 @ Cext[:, 0], D2 @ Cext[:, 1]
    H = Ax.T @ Ax + Ay.T @ Ay + w_ref * np.eye(m)
    g = Ax.T @ bx + Ay.T @ by
    LO, HI = lo[1:], hi[1:]
    a = np.zeros(m)
    act = np.zeros(m, int)                      # -1 : à la borne basse, 1 : haute
    for _ in range(10):
        free = act == 0
        a[act < 0], a[act > 0] = LO[act < 0], HI[act > 0]
        if free.any():
            rhs = -(g[free] + H[np.ix_(free, ~free)] @ a[~free])
            a[free] = np.linalg.solve(H[np.ix_(free, free)], rhs)
        v_lo, v_hi = free & (a < LO - 1e-6), free & (a > HI + 1e-6)
        if v_lo.any() or v_hi.any():
            act[v_lo], act[v_hi] = -1, 1
            continue
        grad = H @ a + g
        rel = ((act < 0) & (grad < -1e-6)) | ((act > 0) & (grad > 1e-6))
        if not rel.any():
            break
        act[rel] = 0
    a = np.clip(a, LO, HI)
    out = C.copy()
    out[1:] += a[:, None] * N[1:]
    return out, ended


JOIN = 24.0           # px de côté : au-delà, c'est un vrai bout de route, pas un raccord (lane)


def lane(path):
    """La route sans son raccord : le calcul repart d'où je suis, puis rejoint la voie presque de côté. Refait tous les
    quelques pas, ce raccord serait suivi sans fin : c'est au suivi de rattraper l'écart à la voie."""
    P = np.asarray(path, float)
    if len(P) < 3:
        return P
    u = P[2] - P[1]
    n = float(np.linalg.norm(u))
    u = u / max(n, 1e-6)
    d = P[0] - P[1]
    a = float(d @ u)                                       # pied de ma position sur la voie, depuis son premier point
    if n < 20.0 or a > 0.5 * n or abs(float(d[0] * u[1] - d[1] * u[0])) > JOIN:
        return P
    return np.vstack((P[1] + a * u, P[2:] if a > -1.0 else P[1:]))


def smooth_line(pos, vel, path, clear, origin, cell, *, reach=420.0, h=10.0, r_line=22.0, band=12.0, sigma=2.0, from_pos=True,
                at=None):
    """Ligne lissée (moins chère que racing_line) : la route coupée à `reach`, des moyennes 1/4 1/2 1/4 répétées, chaque
    point gardé à `band` px au plus de son point de route et à `r_line` px au moins des murs. Premier point : le drone ;
    le deuxième est tiré vers le prolongement de sa vitesse (tangente de départ). Rend (points, fin de route atteinte)."""
    P = np.asarray(path, float)
    if len(P) < 2:
        return np.array([pos, P[-1]]), True
    k, t = _project(P, pos if at is None else at)           # at : là où je suis vraiment, pas la suite de la route
    start = P[k] + t * (P[k + 1] - P[k])
    rest = np.vstack((start, P[k + 1:]))
    seg = np.linalg.norm(np.diff(rest, axis=0), axis=1)
    s = np.concatenate(([0.0], np.cumsum(seg)))
    ended = s[-1] <= reach
    if not ended:
        j = int(np.searchsorted(s, reach))
        f = (reach - s[j - 1]) / max(seg[j - 1], 1e-9)
        rest = np.vstack((rest[:j], rest[j - 1] + f * (rest[j] - rest[j - 1])))
    C, _ = resample(rest, h)
    if from_pos:
        C[0] = pos
    else:                                        # ligne de la route seule (le suivi rattrape l'écart)
        pos, vel = C[0].copy(), np.zeros(2)
    if len(C) < 3 or band <= 0:
        return C, ended
    from scipy.ndimage import gaussian_filter1d
    X = gaussian_filter1d(C, sigma, axis=0, mode="nearest")
    # départ : du drone, dans le sens de sa vitesse, vers la ligne lissée
    sp = float(np.linalg.norm(vel))
    w = 1.0 - np.exp(-np.arange(len(C)) / 2.0)
    if sp > 1.0:
        guide = pos + np.arange(len(C))[:, None] * h * np.asarray(vel, float)[None, :] / sp
    else:
        guide = np.repeat(pos[None], len(C), 0)
    X = w[:, None] * X + (1.0 - w[:, None]) * guide
    d = X - C
    n = np.linalg.norm(d, axis=1)
    X = C + d * np.minimum(1.0, band / np.maximum(n, 1e-9))[:, None]
    if clear is not None:
        bad = _lookup(clear, origin, cell, X) < np.minimum(r_line, _lookup(clear, origin, cell, C))
        X[bad] = 0.5 * (X[bad] + C[bad])
        bad = _lookup(clear, origin, cell, X) < np.minimum(r_line, _lookup(clear, origin, cell, C))
        X[bad] = C[bad]
    X[0] = pos
    if not ended:
        X[-1] = C[-1]
    return X, ended


def profile(P, acc, vmax, v_end, v0=None, w_max=None, eta=1.0):
    """Vitesse permise en chaque point : courbure (cercle de poussée, traînée comprise), puis freinage en remontant
    depuis la fin, puis accélération depuis le départ (si v0 est donné). w_max : rotation max de la vitesse (rad/pas)."""
    n = len(P)
    V = np.full(n, vmax)
    if n < 2:
        V[:] = min(vmax, v_end)
        return V
    seg = np.diff(P, axis=0)
    L = np.maximum(np.linalg.norm(seg, axis=1), 1e-9)
    kap = np.zeros(n)
    if n >= 3:
        h = np.arctan2(seg[:, 1], seg[:, 0])
        turn = np.abs(_wrap(np.diff(h)))
        kap[1:-1] = turn / (0.5 * (L[1:] + L[:-1]))
        kap = np.maximum(kap, np.concatenate(([0.0], 0.5 * (kap[:-2] + kap[2:]), [0.0])) * 0)   # (garde la forme)
    # vitesse en virage tenu : (0,05 v)^2 + (v^2 k)^2 <= acc^2
    k2 = np.maximum(kap / eta, 1e-9) ** 2          # marge eta sur la poussée de virage, pas sur la traînée
    d = 0.0025
    v2 = (-d + np.sqrt(d * d + 4.0 * k2 * acc * acc)) / (2.0 * k2)
    V = np.minimum(V, np.sqrt(v2))
    if w_max is not None:
        V = np.minimum(V, w_max / np.maximum(kap, 1e-9))
    V[-1] = min(V[-1], v_end)
    for i in range(n - 2, -1, -1):                     # freinage : poussée restante + traînée
        lat = V[i + 1] ** 2 * kap[i + 1] / eta
        dec = eta * math.sqrt(max(acc * acc - lat * lat, 0.0)) + 0.05 * V[i + 1]
        V[i] = min(V[i], math.sqrt(V[i + 1] ** 2 + 2.0 * dec * L[i]))
    if v0 is not None:
        V[0] = min(V[0], max(v0, 0.0))
        for i in range(n - 1):                          # accélération : poussée restante - traînée
            lat = V[i] ** 2 * kap[i]
            inc = math.sqrt(max(acc * acc - lat * lat, 0.0)) - 0.05 * V[i]
            V[i + 1] = min(V[i + 1], math.sqrt(max(V[i] ** 2 + 2.0 * inc * L[i], 0.0)))
    return V


# ---------------------------------------------------------------------------------------------- blessé tenu
GRASP_D = 27.7             # px : centre du drone -> centre du blessé à la saisie, toujours au contact (207 saisies du 26/12 :
                          # 25 à 29). La piste, elle, traîne au contact : 4 px de moins en moyenne, jusqu'à 9


class Load:
    """Où est le blessé tenu (le lidar et le sémantique ne le voient plus).

    À la saisie, la liaison est posée à 0,7 du chemin drone -> blessé (simulateur, grasper.py) : un point P fixe dans le
    repère du drone, le centre du blessé à r = 0,3 GRASP_D de P. Mesuré dans le vrai simulateur (pilot_bench.py) : le blessé,
    lourd, garde son orientation ; c'est le drone qui tourne autour. Donc la direction P -> blessé reste FIXE DANS LE
    MONDE : erreur p50 / p95 de 3 / 6 px, contre 13 / 16 pour un levier fixe dans le repère du drone, 12 / 17 pour une
    remorque à la traîne, 11 / 17 pour un pendule."""

    def __init__(self, off, theta):
        """À la saisie : off = angle du blessé par rapport au cap ; theta = cap du drone."""
        self.p_loc = 0.7 * GRASP_D * np.array((math.cos(off), math.sin(off)))     # liaison, repère drone
        self.r = 0.3 * GRASP_D
        self.phi = theta + off                                                  # direction P -> blessé (monde)

    def pivot(self, pos, theta):
        c, s = math.cos(theta), math.sin(theta)
        return np.asarray(pos, float) + np.array((c * self.p_loc[0] - s * self.p_loc[1], s * self.p_loc[0] + c * self.p_loc[1]))

    def center(self, pos, theta):
        return self.pivot(pos, theta) + self.r * np.array((math.cos(self.phi), math.sin(self.phi)))

    def update(self, pos, theta):
        return self.center(pos, theta)

    @property
    def pivot_off(self):
        """Angle de la liaison par rapport au cap (le cap à tenir pour qu'elle soit devant sur la route)."""
        return math.atan2(self.p_loc[1], self.p_loc[0])


# ---------------------------------------------------------------------------------------------- pilotes
class Pilot:
    """Un pilote ne fait que le suivi de la ligne : want(s) -> (vitesse voulue au pas suivant, monde ; cap ou None).
    Tout le reste est le contrôleur par défaut, le même pour tous (base.Navigator._command_pilots) : forces
    entre drones et murs (forces.py), poussée (push_default) ; dernier frein à la sortie de l'agent (guard.py)."""
    name = ""
    last_ms = (0.0, 0.0)      # (suivi, sécurité) du dernier pas

    def reset(self):
        pass

    def want(self, s: DriveIn):
        raise NotImplementedError

    def push(self, v, s: DriveIn):                     # celle du défaut, la même pour tous (ne pas redéfinir)
        return push_default(v, s.vel, s.carrying)

    def secure(self, u, s: DriveIn):                   # filtre des bancs d'un pilote seul (en partie : guard.py)
        return secure_default(u, s.vel, s.theta, s.lidar, s.angles, s.ignore, s.carrying, s.soft)

    def track(self, s: DriveIn):
        v, rot = self.want(s)
        return self.push(v, s), rot

    def step(self, s: DriveIn):
        """Les trois couches sans évitement des drones (banc)."""
        import time
        t0 = time.perf_counter()
        u, rot = self.track(s)
        self.last_u = u
        t1 = time.perf_counter()
        u = self.secure(u, s)
        self.last_ms = (1e3 * (t1 - t0), 1e3 * (time.perf_counter() - t1))
        b = to_body(u, s.theta)
        return float(b[0]), float(b[1]), rot


class Ancien(Pilot):
    """Le suivi d'avant les pilotes (contrôleur « ancien » de base.Navigator : suivi + filtre, motion.py)."""
    name = "ancien"

    def want(self, s):
        want = s.want
        if want is None:
            want = np.zeros(2)
            if s.path is not None:
                want = motion.follow(s.path, s.pos, s.carrying, s.v_cap, s.seen)
        return np.asarray(want, float), None


class Rapide(Pilot):
    """Drone seul : ligne de course dans la place libre autour de la route, vitesse au plus juste, suivi exact."""
    name = "rapide"
    ETA = 0.92            # part de la poussée prévue par le profil dans les virages et freinages (le reste : corrections)
    VMAX = 1.0            # part de la vitesse max en ligne droite (0,92 : rapide perdait 6 % en ligne droite)
    KP = 0.30             # rappel latéral vers la ligne (par pas)
    R_LINE = 22.0         # px : la ligne reste à ça des murs (centre du drone)
    BAND = 12.0           # px : écart permis à la route (rester dans sa voie : pas de face-à-face, pas de bouchon)
    SIGMA = 2.0           # lissage (en points de 10 px)
    QP = False            # True : ligne de courbure minimale (racing_line), plus chère
    REACH = 420.0
    W_REF = 0.02
    LEAD = 4.0          # pas d'avance du cap sur la marche
    LEAD_MIN = 25.0     # px
    AIM = True          # cap vers la ligne devant (False : vers la vitesse, comme l'ancien)
    K_ROT = 3.0         # gain de cap (rotation pleine à 19° d'erreur ; < 1/0.176 : pas de dépassement)
    STRING = False        # sprint : route tirée en droites d'abord

    def __init__(self):
        self.line = None
        self._path = None
        self._t = -99
        self.err = 0.0

    def reset(self):
        self.line = self._path = None

    def _build(self, s, acc, vmax):
        path = np.asarray(s.path, float)
        if self.STRING and s.clear is not None:
            path = string_pull(path, s.pos, s.clear, s.origin, s.cell, self.R_LINE)
        if self.QP:
            P, ended = racing_line(s.pos, s.vel, path, s.clear, s.origin, s.cell, reach=self.REACH,
                                   r_line=self.R_LINE, band=self.BAND, w_ref=self.W_REF)
        else:
            P, ended = smooth_line(s.pos, s.vel, path, s.clear, s.origin, s.cell, reach=self.REACH,
                                   r_line=self.R_LINE, band=self.BAND, sigma=self.SIGMA, at=s.real)
        v_end = 0.0 if ended else vmax
        V = profile(P, acc, vmax, v_end, eta=self.ETA)
        self.line = Line(P, V, ended)
        self._path, self._t = s.path, s.t

    def _aim(self, L, sp, speed, s):
        """Cap vers le point de la ligne LEAD pas devant (au moins LEAD_MIN px) : le drone tourne avant le virage,
        pas après comme en suivant sa vitesse. Rotation pleine (pas de zone morte) ; ne touche pas la poussée."""
        if speed < 1.0 and L.s[-1] - sp < 5.0:
            return face_motion(s.vel, s.theta, s.nose)
        q, _, _ = L.at(sp + max(self.LEAD_MIN, self.LEAD * speed))
        d = q - s.pos
        if float(np.hypot(d[0], d[1])) < 5.0:
            return face_motion(s.vel, s.theta, s.nose)
        err = turn_err(math.atan2(d[1], d[0]), s.theta, s.nose)
        return float(np.clip(self.K_ROT * err, -1.0, 1.0))

    def want(self, s):
        acc = ACC_CARRY if s.carrying else ACC
        vmax = (V_MAX_CARRY if s.carrying else V_MAX) * self.VMAX
        if s.v_cap is not None:
            vmax = min(vmax, s.v_cap)
        rot = face_motion(s.vel, s.theta, s.nose)
        if s.want is not None or s.path is None:
            v_next = np.zeros(2) if s.want is None else np.asarray(s.want, float)
        else:
            if self.line is None or s.path is not self._path or s.t - self._t >= 5 or self.err > 20.0:
                self._build(s, acc, vmax)
            L = self.line
            sp = L.locate(s.pos)
            speed = float(np.linalg.norm(s.vel))
            p0, t0, _ = L.at(sp)
            _, ta, va = L.at(sp + 0.5 * max(speed, 1.0) + 1.0)
            if s.seen is not None:                        # s'arrêter avant l'inconnu
                room = max(s.seen - SAFE, 0.0)            # seen : mesuré depuis le drone (seen_ahead(path, pos))
                va = min(va, math.sqrt(2.0 * 0.6 * acc * room))
            if L.ended and L.s[-1] - sp < 3.0:
                va = 0.0
            nrm = np.array((-t0[1], t0[0]))
            e = float((p0 - s.pos) @ nrm)
            self.err = abs(e)
            v_next = va * ta + self.KP * e * nrm
            self.dbg = dict(sp=round(sp), n=len(L.P), Ls=round(float(L.s[-1])), va=round(va, 2), e=round(e, 1),
                            Vmin=round(float(L.V.min()), 2), P1=np.round(L.P[min(1, len(L.P) - 1)]).astype(int).tolist(),
                            P2=np.round(L.P[min(5, len(L.P) - 1)]).astype(int).tolist())
            if self.AIM:
                rot = self._aim(L, sp, speed, s)
            if L.ended and L.s[-1] - sp < END:           # fin de route : l'approche de l'ancien suivi (réglée avec
                # le cerveau), sur ce qui reste DEVANT le drone : la ligne après lui, jusqu'au but exact. La route
                # entière partait d'où était le drone au calcul : son 2e point peut être derrière (demi-tour).
                rest = np.vstack((s.pos, L.P[L.k + 1:-1], np.asarray(s.path, float)[-1]))
                v_next = motion.follow(rest, s.pos, s.carrying, s.v_cap, s.seen)
        return v_next, rot


def string_pull(path, pos, clear, origin, cell, r):
    """Route tirée en droites : depuis chaque sommet gardé, le plus loin visible en ligne droite (place >= r partout)."""
    P = np.vstack((pos, np.asarray(path, float)[1:]))
    # sommets où la route fait demi-tour (> 120°) : un but visé là, jamais coupé (routes enchaînées)
    seg = np.diff(P, axis=0)
    h = np.arctan2(seg[:, 1], seg[:, 0])
    turn = np.abs(_wrap(np.diff(h))) if len(h) > 1 else np.zeros(0)
    stops = (np.flatnonzero(turn > 2.1) + 1).tolist()
    out_all = []
    a = 0
    for b in stops + [len(P) - 1]:
        if b <= a:
            continue
        part = _pull(P[a:b + 1], clear, origin, cell, r)
        out_all.extend(part if not out_all else part[1:])
        a = b
    return np.array(out_all) if out_all else P


def _pull(P, clear, origin, cell, r):
    out = [P[0]]
    i = 0
    n = len(P)
    while i < n - 1:
        lo, hi = i + 1, n - 1
        j = i + 1
        # recherche de la dernière vue directe (exponentielle puis dichotomie : la vue n'est pas monotone, approché)
        step = 1
        while True:
            idx = min(i + step, n - 1)
            if not _visible(P[i], P[idx], clear, origin, cell, r):
                break
            j = idx
            if j == n - 1:
                break
            step *= 2
        lo, hi = j, min(i + step, n - 1)
        while hi - lo > 1:
            m = (lo + hi) // 2
            if _visible(P[i], P[m], clear, origin, cell, r):
                lo = m
            else:
                hi = m
        j = lo if lo > i else i + 1
        out.append(P[j])
        i = j
    return np.array(out)


def _visible(a, b, clear, origin, cell, r):
    d = float(np.linalg.norm(b - a))
    k = max(int(d / 3.0), 1)
    t = np.linspace(0.0, 1.0, k + 1)[:, None]
    return bool((_lookup(clear, origin, cell, a + t * (b - a)) >= r).all())


class Sprint(Rapide):
    """Grands trajets en zone connue : route tirée en droites, ligne plus libre, plus de poussée prévue."""
    name = "sprint"
    ETA = 0.95
    R_LINE = 24.0
    BAND = 40.0
    REACH = 700.0
    W_REF = 0.0
    STRING = True
    SIGMA = 3.0
    QP = False            # l'optimisation (racing_line) ondulait et calait : lissage simple, plus large


class Porteur(Pilot):
    """Blessé tenu devant : drone ET blessé sur la route. Le cap vise le point de route à `lever` devant (le blessé y
    est) ; vitesse limitée par la poussée (masse x 3), la courbure et la vitesse de rotation du cap ; le filtre de
    sécurité compte le blessé. Cap trop faux (au départ) : on tourne d'abord, presque sur place."""
    name = "porteur"
    ETA = 0.95
    KP = 0.25
    R_LINE = 24.0
    BAND = 12.0
    W_MAX = 0.10          # rad/pas : rotation du cap au plus en route (le blessé suit)
    K_ROT = 1.5
    ALIGN = 0.9           # rad : au-delà, on tourne avant d'avancer
    AIM_PIVOT = False

    def __init__(self):
        self.line = None
        self._path = None
        self._t = -99
        self.err = 0.0

    def reset(self):
        self.line = self._path = None

    def _line(self, s, acc, vmax):
        if self.line is None or s.path is not self._path or s.t - self._t >= 5 or self.err > 12.0:
            P, ended = smooth_line(s.pos, s.vel, lane(s.path), s.clear, s.origin, s.cell, reach=300.0, at=s.real,
                                   r_line=self.R_LINE, band=self.BAND, sigma=2.0, from_pos=False)
            V = profile(P, acc, vmax, 0.0 if ended else vmax, w_max=self.W_MAX, eta=self.ETA)
            self.line = Line(P, V, ended)
            self._path, self._t = s.path, s.t
        return self.line

    def _off(self, s):
        """(levier, angle du blessé par rapport au cap)."""
        lever, off = s.lever, s.load_off
        if s.load is not None and self.AIM_PIVOT:    # la liaison sur la route devant (mesuré plus lent : 495
            lever, off = float(np.linalg.norm(s.load.p_loc)), s.load.pivot_off   # pas contre 454 en créneaux)
        elif s.load is not None:                     # le côté de la saisie seulement
            off = s.load.pivot_off
        return lever, off

    def _front_err(self, s, L, sp, t0):
        """Erreur de cap pour mettre le blessé sur la route, `lever` devant."""
        lever, off = self._off(s)
        aim, _, _ = L.at(sp + lever)
        if L.ended and L.s[-1] - sp < lever:
            aim = L.P[-1] + t0 * (lever - (L.s[-1] - sp))
        d = aim - s.pos
        return _wrap(math.atan2(d[1], d[0]) - off - s.theta)

    def _steer(self, s, L, sp, t0, va):
        """-> (commande de rotation, vitesse le long de la ligne, erreur de cap)."""
        err = self._front_err(s, L, sp, t0)
        rot = float(np.clip(self.K_ROT * err / (1.0 if abs(err) > 0.05 else 2.0), -1.0, 1.0))
        if abs(err) > self.ALIGN:                    # tourner d'abord : le blessé passe devant
            va = 0.0
        else:
            va *= max(0.0, math.cos(err)) ** 2
        return rot, va, err

    def _room(self, s):
        return max(s.seen - SAFE - s.lever, 0.0)     # seen : mesuré depuis le drone ; le blessé est devant

    def want(self, s):
        acc, vmax = (ACC_PAIR, V_MAX_PAIR * self.ETA) if s.pair else (ACC_CARRY, V_MAX_CARRY * self.ETA)
        if s.v_cap is not None:
            vmax = min(vmax, s.v_cap)
        rot = 0.0
        if s.want is not None or s.path is None:
            v_next = np.zeros(2) if s.want is None else np.asarray(s.want, float)
            rot = None
        else:
            L = self._line(s, acc, vmax)
            sp = L.locate(s.pos if s.real is None else s.real)
            speed = float(np.linalg.norm(s.vel))
            p0, t0, _ = L.at(sp)
            _, ta, va = L.at(sp + 0.5 * max(speed, 1.0) + 1.0)
            rot, va, err = self._steer(s, L, sp, t0, va)
            if s.seen is not None:
                va = min(va, math.sqrt(2.0 * 0.6 * acc * self._room(s)))
            if L.ended and L.s[-1] - sp < 3.0:
                va = 0.0
            nrm = np.array((-t0[1], t0[0]))
            e = float((p0 - s.pos) @ nrm)
            self.err = abs(e)
            v_next = va * ta + float(np.clip(self.KP * e, -0.6, 0.6)) * nrm
            self.dbg = dict(va=round(va, 2), Vline=round(float(L.at(sp)[2]), 2), cap_err=round(math.degrees(err)),
                            e=round(e, 1), Vmin=round(float(L.V[:12].min()), 2))
        return v_next, rot


class Remorque(Porteur):
    """Blessé tenu derrière (remorque) : même ligne et même profil que `Porteur` (le drone pousse aussi fort dans tous
    les sens : la remorque va aussi vite), mais le drone avance à reculons, nez vers le blessé, qui traîne sur la route
    faite. Le cap suit la route à l'envers (blessé derrière, sur la tangente) et n'arrête JAMAIS la marche : le blessé
    suit seul. `s.carry == "bascule"` : rotation de 180° en continuant d'avancer, le blessé passe devant par le côté
    `s.flip` (carry_side.flip_place) ; finie, la main repasse au pilote `porteur`."""
    name = "remorque"
    K_ROT = 1.5
    FLIP_ROT = 1.0        # commande de rotation pendant la bascule (pleine : ~0,1 rad/pas mesuré avec la charge)
    FLIP_V = 1.0          # part de la vitesse de la ligne gardée pendant la bascule

    def _steer(self, s, L, sp, t0, va):
        lever, off = self._off(s)
        if s.carry == "bascule":
            err = self._front_err(s, L, sp, t0)
            if abs(err) > math.pi / 2 and s.flip:   # le sens choisi (côté libre), même si l'autre est plus court
                rot = float(s.flip) * self.FLIP_ROT
            else:
                rot = float(np.clip(self.K_ROT * err, -1.0, 1.0))
            return rot, va * self.FLIP_V, err
        back = math.atan2(-t0[1], -t0[0])            # le blessé sur la route faite, derrière
        err = _wrap(back - off - s.theta)
        rot = float(np.clip(self.K_ROT * err / (1.0 if abs(err) > 0.05 else 2.0), -1.0, 1.0))
        return rot, va, err

    def _room(self, s):
        return max(s.seen - SAFE, 0.0)              # rien devant le drone


PILOTS = {"ancien": Ancien, "rapide": Rapide, "sprint": Sprint, "porteur": Porteur, "remorque": Remorque}
