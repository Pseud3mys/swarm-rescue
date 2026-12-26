"""Fusion des détections de blessés (version 2, seule version : l'ancienne fusion a été retirée le 2026-12-18).

Tous les seuils viennent des chiffres du simulateur (revue du 18/12/2026,
/mnt/project-files/audits/revue_fusion_blesses_2026-12-18.md) :
  - blessé : disque de rayon 12 px ; mobile : ~1 px/pas en aller-retour sur un chemin fixe ;
  - sémantique : 35 rayons sur 360° (pas de 10,6°), portée 200 px, bruit gaussien sur la DISTANCE seulement
    (σ 2,5 px), angle = celui du rayon (quantifié), distance jusqu'au BORD du blessé ; type exact (pas de confusion
    blessé / drone) ; un corps de 12 px est touché par au moins un rayon jusqu'à ~130 px, au-delà il peut passer
    entre deux rayons ;
  - lidar : 181 rayons (pas de 2°), σ 2,5 px ;
  - pose estimée (SLAM) : quelques px, quelques centièmes de rad.

Ce que change la version 2 (chaque point remplace une rustine de la version 1) :
  1. Mesure : centre = bord + ~10 px le long du rayon (sémantique seul ; la v1 gardait le bord, biais de 12 px) ;
     seuls les points lidar à moins de FACE_R du point touché comptent, sans consulter la carte (24/12 : retirer les
     « murs connus » jetait 51 à 83 % des points du blessé et plaçait des fantômes sur le bout de mur d'à côté) ;
     chaque mesure a une covariance (le long du rayon / en travers).
  2. Association : distance de Mahalanobis (porte du χ² à 2 degrés de liberté), affectation globale (la paire la
     plus sûre d'abord), plusieurs rayons sur un même blessé regroupés en une détection.
  3. Fixe / mobile : test de vitesse (pente des positions sur une fenêtre de temps, rapportée à son incertitude),
     et non plus « écart > 12 px » définitif (30 à 90 % des fixes passaient mobiles avec le bruit de pose).
     Un blessé ne change pas de nature : seule une étiquette fausse se corrige. « Mobile » posé sur une preuve
     faible -> fixe si la piste, bien mesurée, n'a pas bougé sur une longue fenêtre ; vu bouger de plus de
     MOB_SURE_SPREAD px, il reste mobile.
  4. Partage : la catégorie d'un groupe est celle de l'annonce classée la plus fraîche (plus de « la plus prudente »
     qui contaminait tout le groupe).
  5. Fantôme : seul le sémantique confirme un blessé (tracks.KEEP_N vues), et lui seul prouve son absence : un de ses
     rayons traverse la place à moins de GHOST_R px, sans rien devant, et ne rend pas de blessé (sem_sees_empty) ;
     pour un mobile, en plus, aucun blessé vu à moins de GHOST_MOB_CLEAR px.
  6. Saisie : vu porté efface seulement la piste à moins de TAKEN_GATE px (deux blessés se touchent à 24 px) ; ma
     saisie retire les annonces du groupe saisi (par appartenance), plus un petit Absent ; plus de rayon de 60 px.
  7. Enchère : un mobile garde sa priorité (la v1 la faisait tomber à 0 en 500 pas : personne ne le cherchait plus).
"""
from __future__ import annotations

import math

import numpy as np

from .config import DRONE_R

WOUNDED_R = 12.0
# ---- mesure
# bord touché par un rayon sémantique -> centre : r·π/4 en moyenne sur la position du rayon dans le disque (9,4 px
# pour un blessé) ; moyenne des impacts lidar de la face vue -> centre : r·2/π (7,6 px)
SEM_ANG_SIG = 0.057         # rad : quantification de l'angle (10,6°/√12) + cap
LIDAR_ANG_SIG = 0.02        # rad : cap seul (la moyenne de plusieurs impacts lisse la quantification à 2°)
ALONG_SIG_SEM = 4.0         # px : bruit 2,5 + incertitude du point touché sur le bord
ALONG_SIG_LIDAR = 3.0
POSE_SIG = 3.0              # px : erreur de position du drone (SLAM)
BODY_SIG = 5.0              # px : recalage par un petit amas lidar isolé
FACE_R = 15.0               # px : points lidar d'un blessé : à moins de ça du point touché par le sémantique
CLUSTER_R = 16.0            # px : deux détections plus proches que ça sont le même blessé (deux blessés : ≥ 24)
# ---- association
GATE_CHI2 = 11.8            # χ² 2 ddl, 99,7 %
GATE_MAX = 40.0             # px : jamais plus loin (garde-fou)
GATE_MIN = 10.0             # px : toujours accepté plus près
Q_FIXED = 0.3 ** 2          # px²/pas : dérive de pose entre deux mesures (piste fixe ou pas classée)
Q_MOBILE = 1.0 ** 2         # px²/pas : mobile (demi-tour possible)
# ---- fixe / mobile
HIST_T = 40                 # pas : fenêtre du test de vitesse
MOB_V = 0.5                 # px/pas : un mobile va à ~1 ; la dérive de pose reste sous ~0,2
MOB_T = 4.0                 # vitesse / incertitude au moins ça : mobile
MOB_SURE_SPREAD = 25.0      # px : mobile vu bouger d'au moins ça (bien au-delà du bruit) : définitif
FIX_SPAN, FIX_N = 16, 8     # pas, mesures au moins pour dire fixe
FIX_BACK_SPAN = 40          # mobile -> fixe : fenêtre au moins aussi longue...
FIX_BACK_SPREAD = 12.0      # ... positions toutes à moins de ça les unes des autres...
FIX_BACK_SIG = 5.0          # ... et bien mesurées (σ au plus ça)
# ---- saisie
TAKEN_GATE = 25.0           # px : blessé vu porté -> ma piste à moins de ça (un blessé libre à côté est à ≥ 24)
R_TAKE = 30.0               # px : Absent « taken » à ma saisie (les annonces du groupe sont retirées à part)
TAKE_GROUP_R = 50.0         # px : le groupe le plus proche de ma saisie, à moins de ça, est le blessé saisi
                            #      (pince : ~26 px du drone ; annonces d'un autre décalées par les repères)
R_TAKE_SRC = 15.0           # px : Absent « taken » sur chaque annonce du groupe saisi
# ---- fantôme
GHOST_R = 130.0             # px : au-delà, un blessé peut passer entre deux rayons sémantiques
GHOST_LOAD_D = 25.0         # px : en portant, plus près c'est peut-être ma charge, que mes capteurs ne voient pas
GHOST_RAY = 7.0             # px : un rayon sémantique qui passe à moins de ça du centre touche le blessé (rayon 12)
GHOST_FRONT = 2.0           # px : bruit du lidar sur la face
GHOST_DRONE_R = 10.0        # px : le centre d'un drone vu à moins de ça de la place : il est dessus (au contact d'un vrai
                            #      blessé, son centre est à 24 px au moins)
GHOST_LIDAR_DA = 0.03       # rad : rayons lidar voisins d'un rayon sémantique (écart lidar 2°)
GHOST_SEEN_R = 30.0         # px : un blessé vu à moins de ça de la place : elle n'est pas vide
SEM_ANGLES = np.linspace(-math.pi, math.pi, 35)     # rayons du sémantique (simulateur : 35 sur 360°)
GHOST_MOB_CLEAR = 150.0     # px : mobile : aucun blessé vu à moins de ça de sa place


def meas_cov(dx, dy, along_sig, ang_sig) -> np.ndarray:
    """Covariance d'une mesure (px²) : σ le long du rayon, d·σθ en travers, plus l'erreur de pose."""
    d = math.hypot(dx, dy)
    if d < 1e-6:
        return np.eye(2) * (along_sig ** 2 + POSE_SIG ** 2)
    ux, uy = dx / d, dy / d
    sa2 = along_sig ** 2 + POSE_SIG ** 2
    sp2 = (d * ang_sig) ** 2 + along_sig ** 2 + POSE_SIG ** 2
    return np.array(((sa2 * ux * ux + sp2 * uy * uy, (sa2 - sp2) * ux * uy),
                     ((sa2 - sp2) * ux * uy, sa2 * uy * uy + sp2 * ux * ux)))


def maha2(e, S) -> float:
    a, b, c = float(S[0, 0]), float(S[0, 1]), float(S[1, 1])
    det = a * c - b * b
    if det <= 1e-9:
        return float(e[0] ** 2 + e[1] ** 2) / max(a + c, 1e-6)
    ex, ey = float(e[0]), float(e[1])
    return (c * ex * ex - 2.0 * b * ex * ey + a * ey * ey) / det


def sig_of(R) -> float:
    """σ scalaire prudent d'une covariance 2x2 : racine de la plus grande valeur propre."""
    a, b, c = float(R[0, 0]), float(R[0, 1]), float(R[1, 1])
    m = 0.5 * (a + c)
    return math.sqrt(m + math.sqrt(max(m * m - (a * c - b * b), 0.0)))


def velocity_test(hist):
    """hist : [(pas, x, y, σ)] -> (vitesse (vx, vy), incertitude de la vitesse, étendue des positions, durée) ou None.
    Pente des moindres carrés ; incertitude σ / √Σ(t - t̄)² avec le σ médian des mesures."""
    if len(hist) < 4:
        return None
    H = np.asarray(hist, float)
    ts = H[:, 0]
    span = float(ts[-1] - ts[0])
    if span <= 0:
        return None
    tc = ts - ts.mean()
    stt = float((tc * tc).sum())
    zx, zy = H[:, 1], H[:, 2]
    vx = float((tc * (zx - zx.mean())).sum()) / stt
    vy = float((tc * (zy - zy.mean())).sum()) / stt
    sig = float(np.median(H[:, 3]))
    se = sig / math.sqrt(stt)
    spread = math.hypot(float(zx.max() - zx.min()), float(zy.max() - zy.min()))
    return (vx, vy), se, spread, span, sig


# ====================================================================== fonctions génériques (rayon en paramètre)
# Réutilisables pour tout objet rond vu par le sémantique et le lidar (blessé, drone, ...) : seule la logique
# fixe / mobile (Track._measure_v2, velocity_test) est propre aux blessés.

def center_from_edge(px0, py0, d, th, radius):
    """Sémantique seul : rayon d'angle absolu th touchant le bord à d px -> (centre, covariance)."""
    c, s = math.cos(th), math.sin(th)
    k = d + radius * math.pi / 4.0
    return np.array((px0 + k * c, py0 + k * s)), meas_cov(d * c, d * s, ALONG_SIG_SEM, SEM_ANG_SIG)


def center_from_face(px0, py0, fx, fy, radius):
    """Impacts lidar (fx, fy : tableaux, hors murs) de la face vue d'un objet rond -> (centre, covariance)."""
    vx = float(np.mean(fx)) - px0
    vy = float(np.mean(fy)) - py0
    vn = max(math.hypot(vx, vy), 1e-6)
    k = 1.0 + radius * 2.0 / math.pi / vn
    return np.array((px0 + vx * k, py0 + vy * k)), meas_cov(vx, vy, ALONG_SIG_LIDAR, LIDAR_ANG_SIG)


def cluster(dets, r=CLUSTER_R):
    """[(z, R)] -> [[z, R, poids]] : détections à moins de r px fondues (moyenne pondérée par 1/trace R, la
    covariance la plus fine gardée). r < distance mini entre deux objets (2 x rayon)."""
    cl = []
    for z, R in dets:
        w = 1.0 / max(float(np.trace(R)), 1e-6)
        for c in cl:
            if math.hypot(float(c[0][0] - z[0]), float(c[0][1] - z[1])) < r:
                c[0] = (c[0] * c[2] + np.asarray(z, float) * w) / (c[2] + w)
                if np.trace(R) < np.trace(c[1]):
                    c[1] = R
                c[2] += w
                break
        else:
            cl.append([np.array(z, float), R, w])
    return cl


def assign(cl, cands):
    """Affectation globale. cl : [[z, R, ...]] ; cands : [(i, prédiction, P prévue, distance max)].
    -> [(i, j)] : la paire de plus faible distance de Mahalanobis d'abord, porte GATE_CHI2 (ou < GATE_MIN px)."""
    pairs = []
    for j, c in enumerate(cl):
        z, R = c[0], c[1]
        for i, pred, P, cap in cands:
            e = z - pred
            dist = math.hypot(float(e[0]), float(e[1]))
            if dist >= cap:
                continue
            m2 = maha2(e, P + R)
            if dist < GATE_MIN or m2 < GATE_CHI2:
                pairs.append((m2, dist, i, j))
    pairs.sort()
    out, ui, uj = [], set(), set()
    for _, _, i, j in pairs:
        if i in ui or j in uj:
            continue
        ui.add(i)
        uj.add(j)
        out.append((i, j))
    return out


def sem_sees_empty(px0, py0, th0, r0, a_abs, sem, target, max_range=GHOST_R, carrying=False):
    """Le sémantique voit-il la place `target` sans blessé ? True : un de ses rayons la traverse, rien devant (le lidar
    va jusqu'à la face qu'aurait le blessé), et aucun blessé n'y est rendu. False : un blessé y est vu.
    None : on ne sait pas (trop loin, cachée, aucun rayon dessus, à portée de ma pince pendant que je porte).
    Un drone sur la place, moi ou un autre, la prouve vide : deux corps ne se superposent pas. (Avant le 26/12 il
    voulait dire « on ne sait pas » : à plusieurs autour d'une place vide, personne ne concluait, M02.) Un drone à
    côté ne change rien : s'il cache la place, il arrête le lidar trop tôt.
    Marche aussi contre un mur, où « le lidar voit du vide derrière » n'arrive jamais (fantômes de F01 et F03).
    r0 : portées lidar (inf -> grand), a_abs : leurs angles absolus ; sem : lignes (type, distance, angle, porté)."""
    if sem is None:
        return None
    dx, dy = float(target[0]) - px0, float(target[1]) - py0
    d = math.hypot(dx, dy)
    if d > max_range or (carrying and d < GHOST_LOAD_D):
        return None
    on_it = False
    for row in sem:
        c, s = math.cos(th0 + row[2]), math.sin(th0 + row[2])
        if row[0] == 1 and math.hypot(float(row[1]) * c - dx, float(row[1]) * s - dy) < GHOST_SEEN_R:
            return False
        if row[0] == 3:                                    # drone : son centre, pas le bord touché
            k = float(row[1]) + DRONE_R * math.pi / 4.0
            on_it |= math.hypot(k * c - dx, k * s - dy) < GHOST_DRONE_R
    if on_it:
        return True
    two_pi = 2.0 * math.pi
    da = (SEM_ANGLES + th0 - math.atan2(dy, dx) + math.pi) % two_pi - math.pi
    for i in np.flatnonzero((np.abs(np.sin(da)) * d < GHOST_RAY) & (np.abs(da) < 1.0)):
        m = np.abs((a_abs - SEM_ANGLES[i] - th0 + math.pi) % two_pi - math.pi) < GHOST_LIDAR_DA
        if m.any() and float(r0[m].min()) > d - WOUNDED_R - GHOST_FRONT:
            return True
    return None
