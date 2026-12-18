"""Fusion des détections de blessés, version 2 (option SLAM_FUSION=2 ; par défaut : l'ancienne, inchangée).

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
     les points lidar sur un mur connu sont retirés de la moyenne (la v1 gardait un amas mi-mur mi-blessé, et le
     centre tombait sur le mur) ; chaque mesure a une covariance (le long du rayon / en travers).
  2. Association : distance de Mahalanobis (porte du χ² à 2 degrés de liberté), affectation globale (la paire la
     plus sûre d'abord), plusieurs rayons sur un même blessé regroupés en une détection.
  3. Fixe / mobile : test de vitesse (pente des positions sur une fenêtre de temps, rapportée à son incertitude),
     et non plus « écart > 12 px » définitif (30 à 90 % des fixes passaient mobiles avec le bruit de pose).
     Un blessé ne change pas de nature : seule une étiquette fausse se corrige. « Mobile » posé sur une preuve
     faible -> fixe si la piste, bien mesurée, n'a pas bougé sur une longue fenêtre ; vu bouger de plus de
     MOB_SURE_SPREAD px, il reste mobile.
  4. Partage : la catégorie d'un groupe est celle de l'annonce classée la plus fraîche (plus de « la plus prudente »
     qui contaminait tout le groupe).
  5. Fantôme : une place n'est dite vide que vue au lidar (ce qui garantit la ligne de vue) à moins de
     GHOST_R px, dans un cône à la taille du blessé plus l'erreur ; pour un mobile, aucun blessé vu à moins de
     GHOST_MOB_CLEAR px de la place. La v1 déclarait un mobile fantôme sans regarder les murs (F01 g11 : blessé
     caché dans le couloir de l'autre côté du mur, effacé).
  6. Saisie : vu porté efface seulement la piste à moins de TAKEN_GATE px (deux blessés se touchent à 24 px) ; ma
     saisie retire les annonces du groupe saisi (par appartenance), plus un petit Absent ; plus de rayon de 60 px.
  7. Enchère : un mobile garde sa priorité (la v1 la faisait tomber à 0 en 500 pas : personne ne le cherchait plus).
"""
from __future__ import annotations

import math
import os

import numpy as np

V2 = os.environ.get("SLAM_FUSION", "1") == "2"

WOUNDED_R = 12.0
# ---- mesure
SEM_EDGE_TO_CENTER = 10.0   # px : bord touché -> centre, moyenne sur la position du rayon dans le disque (≈ 9,4)
LIDAR_EDGE_TO_CENTER = 8.0  # px : moyenne des impacts de la face vue -> centre (12·2/π ≈ 7,6 à 12)
SEM_ANG_SIG = 0.057         # rad : quantification de l'angle (10,6°/√12) + cap
LIDAR_ANG_SIG = 0.02        # rad : cap seul (la moyenne de plusieurs impacts lisse la quantification à 2°)
ALONG_SIG_SEM = 4.0         # px : bruit 2,5 + incertitude du point touché sur le bord
ALONG_SIG_LIDAR = 3.0
POSE_SIG = 3.0              # px : erreur de position du drone (SLAM)
BODY_SIG = 5.0              # px : recalage par un petit amas lidar isolé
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
GHOST_HALF = 16.0           # px : demi-largeur du cône vu vide (rayon 12 + erreur)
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
