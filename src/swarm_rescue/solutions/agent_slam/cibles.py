"""Cibles vues (blessés, drones) : l'endroit unique où les consommateurs lisent les pistes et leurs classements.

Conception : /mnt/project-files/conception/suivi_multicible_2026-12-18.md (§ 7 et § 9, phase 1).

Le suivi lui-même (mesure sémantique + lidar, association, fixe / mobile, mémoire des blessés) reste dans tracks.py.
Ce module est la façade au-dessus : les classements que le trafic (base.py, avoid.py), la saisie (handling.py), le
cerveau (brains/) et les zones (zones.py) refaisaient chacun à la main à partir de `tracker.tracks`, avec leurs propres
seuils, sont calculés ici, une fois, avec LES MÊMES SEUILS qu'avant (phase 1 : aucun changement de comportement).

Classements d'une piste de drone :
  - vue récemment      : vue il y a au plus `vu` pas (VU = 3 pour le trafic, 5 pour la foule au centre de secours) ;
  - allure             : « arrêté » sous STILL_V, « lent » jusqu'à FAST_V, « rapide » au-delà (vitesse filtrée du suivi) ;
                         `bouge(q)` : au-dessus de MOVING_V (seuil des places de parking et de la foule) ;
  - sens retenu        : Track.heading / heading_t (tracks.py, retenu au-delà de HEADING_V = FAST_V), valable
                         HEADING_MEM pas après l'arrêt ;
  - porteur            : un blessé vu porté (tracker.carried_now) à moins de CARRIER_MATCH_R de lui ;
  - charge             : blessés portés par d'autres, avec la vitesse de leur porteur (obstacle qui bouge).

Ce qui viendra ensuite (phase 2, derrière des options) : mémoire et identité des pistes de drones, état de vie
(vivant / arrêté / glisse / épave), chaîne unique orange / rouge des zones de mort, centre ajusté et filtre par piste.

    c = Cibles(tracker)        # Slam.cibles
    c.drones(t)                # pistes de drones suivies, vues depuis VU pas au plus
    c.allure(q), c.bouge(q), c.porteur(p)
"""
from __future__ import annotations

import math

import numpy as np

from .config import CARRIER_MATCH_R
from .tracks import DRONE, DRONES_V2, HEADING_V, WOUNDED

VU = 3                  # pas : une piste de drone vue depuis au plus ça est « là » (trafic, ligne, décoincement)
VU_FOULE = 5            # pas : idem pour la foule au centre de secours (handling.py)
STILL_V = 0.3           # px/pas : en dessous, un drone est arrêté (règles B, F, S, file Q)
MOVING_V = 0.5          # px/pas : au-dessus, il bouge franchement (parking, foule au centre de secours)
FAST_V = HEADING_V      # px/pas : au-dessus, il roule franchement (son sens de marche est retenu)
HEADING_MEM = 300       # pas : un sens de marche retenu sert encore ce temps après l'arrêt (file Q)
OWN_LOAD_R = 30.0       # px : un blessé porté à moins de ça de moi, quand je porte, est le mien
LOAD_R = 45.0           # px : un blessé porté suit la piste de drone la plus proche à moins de ça (son porteur)

ARRETE, LENT, RAPIDE = "arrêté", "lent", "rapide"


def speed(q) -> float:
    """Vitesse filtrée d'une piste (px/pas). np.linalg.norm, comme les tests qu'elle remplace (même arrondi)."""
    return float(np.linalg.norm(q.vel))


def allure(q) -> str:
    v = speed(q)
    return ARRETE if v < STILL_V else (LENT if v <= FAST_V else RAPIDE)


def bouge(q) -> bool:
    return speed(q) > MOVING_V


def near_any(p, pts, r) -> bool:
    """Un des points `pts` à moins de r de p (np.linalg.norm, comme les tests qu'elle remplace : même arrondi)."""
    p = np.asarray(p, float)
    return any(float(np.linalg.norm(np.asarray(c, float) - p)) < r for c in pts)


class Cibles:
    """Façade de lecture sur le suivi (tracks.Tracker)."""

    def __init__(self, tracker):
        self.tracker = tracker
        self.vie = VieDrones()          # état de vie des pistes de drones (observateur, boîte noire « cv »)

    # ------------------------------------------------------------------ drones
    def drones(self, t, vu=VU) -> list:
        """Pistes de drones suivies (pas perdues), vues depuis au plus `vu` pas ; vu=None : sans limite."""
        return [q for q in self.tracker.tracks
                if q.kind == DRONE and not q.lost and (vu is None or t - q.t <= vu)]

    def all_drones(self) -> list:
        """Toutes les pistes de drones, perdues comprises (zones.py : épaves possibles)."""
        return [q for q in self.tracker.tracks if q.kind == DRONE]

    def porteur(self, p) -> bool:
        """Le drone en p porte un blessé (un blessé vu porté à moins de CARRIER_MATCH_R de lui)."""
        return near_any(p, self.tracker.carried_now, CARRIER_MATCH_R)

    def charges(self, pos, others, carrying: bool) -> list:
        """Blessés portés par d'autres, comme obstacles qui bougent avec leur porteur : [(position, vitesse)].
        others : [(position, vitesse)] des drones vus ; le blessé que je porte (à moins de OWN_LOAD_R de moi) est
        exclu ; un blessé porté sans piste de drone à moins de LOAD_R n'est pas compté."""
        out = []
        if not others:
            return out
        for c in self.tracker.carried_now:
            c = np.asarray(c, float)
            if float(np.linalg.norm(c - pos)) < OWN_LOAD_R and carrying:
                continue
            near = min(others, key=lambda o: float(np.linalg.norm(o[0] - c)))
            if float(np.linalg.norm(near[0] - c)) < LOAD_R:
                out.append((c, near[1]))
        return out

    # ------------------------------------------------------------------ blessés
    def wounded(self, t) -> list:
        """Pistes de blessés suivies (pas perdues)."""
        return [q for q in self.tracker.tracks if q.kind == WOUNDED and not q.lost]


# ====================================================================================================================
# État de vie des pistes de drones (phase 2, conception § 5.3 et § 6). Observateur seul : calculé et enregistré
# (boîte noire « cv »), sans effet sur la conduite tant que la chaîne orange / rouge n'est pas branchée dessus.
#
# Physique (mesurée, conception § 2.1) : un drone mort n'a plus de commande ; sa vitesse est multipliée par
# DAMP = 0,95 à chaque pas (amortissement du simulateur), en ligne droite, 40 à 80 pas. Un vivant qui roule garde sa
# vitesse (rapport ~1) ou freine bien plus fort. Les positions des pistes sont bruitées (2 à 9 px sur 30 pas, § 2.4) :
# on compare des déplacements sur des tronçons de SEG pas, pas des vitesses d'un pas.
VIVANT, ARRET, GLISSE = "vivant", "arrêt", "glisse"
DAMP = 0.95
SEG = 6                 # pas par tronçon ; vitesse d'un tronçon = pente des moindres carrés (bruit divisé par ~3)
HIST = 3 * SEG          # positions gardées (trois tronçons)
V_MIN = 1.5             # px/pas : tronçon plus lent : on ne juge pas (bruit)
PROP_V = 2.5            # px/pas : propulsé si les trois tronçons vont au moins à ça...
PROP_DROP = 0.1         # ... sans perdre plus que ça d'un tronçon au suivant (une glissade perd 26 % par tronçon)
PROP_COS = 0.5          # ... et les tronçons alignés à 60° près (deux épaves voisines dont le centre saute de 20 px
                        # d'un pas à l'autre ne passent pas pour un drone qui roule)
PROP_ALL = 0.9          # ... et le dernier garde au moins ça du premier (glissade : 0,95^12 = 0,54)
GLIDE_STEP = (0.6, 0.88)    # glissade : rapport d'un tronçon au précédent (0,95^6 = 0,735 ; 0,918 à 0,979 par pas)
GLIDE_ALL = (0.4, 0.72)     # ... et du dernier au premier (0,54)
STRAIGHT = math.cos(math.radians(20.0))     # glissade : tronçons alignés à 20° près
GLIDE_V0 = 3.2         # glissade : vitesse de départ minimale (un drone vivant laissé sans commande glisse aussi,
#                         lentement : M02, un vivant au repos à 2,8 px/pas pris pour une épave ; MapKill04 g8, D7 mort à 3,7)
GLIDE_N = 2             # pas de suite qui ressemblent à une glissade pour la reconnaître
STOP_D = 4.0            # px : moyennes de deux tronçons de SEG pas plus proches que ça : arrêté
YOUNG = 2               # piste plus jeune (mesures) : ni arrêtée ni en mouvement, on attend
YOUNG_D = 12.0          # px : piste jeune en mouvement au-delà (le centre d'un drone vu à 190 px saute de 8 px)
YOUNG_V = 1.0           # px/pas : piste jeune (< 2 SEG mesures) arrêtée si elle s'est déplacée moins que ça
# Suivi des drones v2 (tracks.DRONES_V2) : une piste par drone, saut d'un pas p90 2 px sur un drone immobile (banc
# hors ligne, M02 g11) ; avant, 12 px de tolérance et une piste neuve « arrêtée » dès 2 mesures : un drone qui entre
# dans le champ à 2,5 px/pas était pris pour arrêté (orange) le temps de faire 12 px.
YOUNG2 = 4              # mesures avant de juger une piste jeune
YOUNG2_D = 5.0          # px : piste jeune en mouvement au-delà (depuis sa première mesure)
ANCHOR_D = 8.0          # px : arrêt en cours rompu quand la moyenne des SEG dernières positions s'écarte de son ancre
#                         de plus (banc : déplacement apparent d'un drone immobile p90 2,3 à 7 px selon la distance ;
#                         à 6 et 8 px, aucun vivant sans radio n'est resté 40 pas ; 8 laisse finir une glissade)
ANCHOR_START = 1.5      # px : l'ancre n'est posée que quand deux tronçons de SEG pas sont aussi proches (fin de
#                         glissade : 0,95^n, encore ~13 px à faire quand l'écart passe sous STOP_D = 4)
ALIVE_R = 35.0          # px : balise compatible avec une piste (zones.ALIVE_R)
ALIVE_NOGPS_R = 95.0
BEACON_KEEP = 10        # pas : la balise d'un drone immobile reste valable ça (piste mesurée par intermittence) ;
STILL_BEACON_V = 0.5    # px/pas : ... immobile d'après sa balise (celle d'un drone qui passe ne sert qu'au pas même)
DUP_R = 20.0            # px : une piste collée à une piste prouvée par balise est le même drone (doublon)
CONTACT_PROOF = 150     # pas : voisin qui gèle le compte : preuve de vie depuis moins que ça, ou en mouvement
#                         (un bouchon de vivants arrivés en roulant ; pas un tas d'épaves sans preuve)
CONTACT_R = 40.0        # px : un autre drone collé : le compte d'observation sans preuve est gelé


class _Vie:
    __slots__ = ("hist", "etat", "t_proof", "t_still", "obs", "qui", "glide_t", "glide_n", "death", "moved_t", "anchor", "reanchored")

    def __init__(self):
        self.hist = []          # [(pas, x, y)] positions mesurées (pas consécutifs ou non)
        self.etat = VIVANT
        self.t_proof = -10 ** 9     # dernier pas avec une preuve de vie
        self.t_still = None     # début de l'arrêt en cours
        self.obs = 0            # pas observés arrêté sans preuve de vie depuis t_still
        self.qui = None         # émetteur radio associé (balise compatible)
        self.glide_t = None     # pas où une glissade a été reconnue (depuis la dernière preuve de vie)
        self.glide_n = 0        # pas de suite où les tronçons ressemblent à une glissade
        self.death = None       # point de mort estimé (début de la glissade)
        self.moved_t = None     # dernier pas où je l'ai vue rouler (None : toujours vue immobile)
        self.anchor = None      # suivi v2 : position moyenne au début de l'arrêt en cours
        self.reanchored = False     # ... déjà reposée une fois pendant cet arrêt


class VieDrones:
    """Par piste de drone (identifiant du suivi) : preuves de vie, glissade, arrêt sans preuve.

        v.hear(t, émetteur, (x, y), gps)      balise reçue, dans mon repère (body._radio_in)
        v.update(t, tracks, carried_now)      une fois par pas (après le suivi)
        v.state[id] -> _Vie ; v.rows(t) -> [(x, y, état, obs, glisse vue)] (boîte noire)
    """

    def __init__(self):
        self.state: dict = {}
        self._beacons: list = []
        self._proven: dict = {}     # émetteur -> (pas, x, y) de la piste prouvée par sa balise

    def hear(self, t, who, pos, gps=True, vel=None) -> None:
        still = vel is not None and math.hypot(float(vel[0]), float(vel[1])) < STILL_BEACON_V
        self._beacons.append((t, who, float(pos[0]), float(pos[1]), bool(gps), still))

    @staticmethod
    def _seg(h):
        """Vitesses (px/pas, vecteurs) de trois tronçons de SEG pas consécutifs, par moindres carrés ; None si
        l'historique n'est pas plein ou pas continu."""
        if len(h) < HIST or h[-1][0] - h[-HIST][0] != HIST - 1:
            return None
        H = np.asarray(h[-HIST:], float)
        tc = np.arange(SEG, dtype=float) - (SEG - 1) / 2.0
        stt = float((tc * tc).sum())
        out = []
        for k in range(3):
            B = H[k * SEG:(k + 1) * SEG, 1:]
            out.append((tc[:, None] * (B - B.mean(0))).sum(0) / stt)
        return out

    def update(self, t, tracks, carried_now=()) -> None:
        drones = [q for q in tracks if q.kind == DRONE]
        live = {q.id for q in drones}
        for k in [k for k in self.state if k not in live]:
            del self.state[k]
        self._beacons = [b for b in self._beacons if b[0] >= t - 1 or (b[5] and b[0] >= t - BEACON_KEEP)]
        beacons = list({b[1]: b for b in self._beacons}.values())     # la dernière de chaque émetteur, gardée
        #                                         BEACON_KEEP pas : la piste n'est pas mesurée chaque pas
        alive_now = [q for q in drones if not q.lost and t - q.t <= 1
                     and self._lively(self.state.get(q.id), t)]
        for q in drones:
            v = self.state.get(q.id)
            if v is None:
                v = self.state[q.id] = _Vie()
            if q.lost or q.t != t:
                continue                                    # pas vue ce pas : rien de neuf
            x, y = float(q.pos[0]), float(q.pos[1])
            v.hist.append((t, x, y))
            if len(v.hist) > HIST:
                v.hist.pop(0)
            proof = False
            for _, who, bx, by, gps, _s in beacons:             # balise compatible : vivant, et c'est lui. Chaque balise
                d_b = math.hypot(bx - x, by - y)            # va à la piste la PLUS PROCHE : un drone qui passe près
                if d_b < (ALIVE_R if gps else ALIVE_NOGPS_R) and not any(   # d'une épave est sa propre piste
                        o is not q and not o.lost and math.hypot(bx - float(o.pos[0]), by - float(o.pos[1])) < d_b
                        for o in drones):
                    proof, v.qui = True, who
                    self._proven[who] = (t, x, y)
            if not proof:                                   # doublon d'une piste prouvée ce pas (deux pistes pour un
                for who, (tp, px, py) in self._proven.items():     # seul drone vu de loin : centre qui hésite)
                    if tp >= t - 1 and math.hypot(px - x, py - y) < DUP_R:
                        proof, v.qui = True, who
            if near_any(q.pos, carried_now, CARRIER_MATCH_R) and speed(q) > MOVING_V:
                proof = True                                # porteur qui bouge (une épave peut garder son blessé)
            segs = self._seg(v.hist)
            glide = False
            if segs is not None:
                n = [float(np.linalg.norm(s_)) for s_ in segs]
                if (min(n) >= PROP_V and n[1] >= n[0] - PROP_DROP and n[2] >= n[1] - PROP_DROP
                        and n[2] >= PROP_ALL * n[0]
                        and float(segs[0] @ segs[1]) >= PROP_COS * n[0] * n[1]
                        and float(segs[1] @ segs[2]) >= PROP_COS * n[1] * n[2]):
                    proof = True                            # vitesse tenue ou qui remonte, cap tenu : propulsé
                elif n[0] >= GLIDE_V0 and n[2] >= 0.5 * V_MIN:     # trois tronçons nets, alignés, qui décroissent
                    cos01 = float(segs[0] @ segs[1]) / (n[0] * n[1])  # comme une glissade (un freinage franc
                    cos12 = float(segs[1] @ segs[2]) / (n[1] * n[2])  # s'arrête en un tronçon)
                    glide = (cos01 >= STRAIGHT and cos12 >= STRAIGHT
                             and GLIDE_STEP[0] <= n[1] / n[0] <= GLIDE_STEP[1]
                             and GLIDE_STEP[0] <= n[2] / n[1] <= GLIDE_STEP[1]
                             and GLIDE_ALL[0] <= n[2] / n[0] <= GLIDE_ALL[1])
            if not glide:
                v.glide_n = 0
            if proof:
                v.t_proof, v.glide_t, v.death, v.obs, v.glide_n = t, None, None, 0, 0
            elif glide and v.glide_t is None:
                v.glide_n += 1
                if v.glide_n < GLIDE_N:
                    glide = False
            if not proof and glide and v.glide_t is None:
                v.glide_t = t
                v.death = np.array(v.hist[-HIST][1:])        # début de la fenêtre : au plus près de la mort vue
            moved = False                                   # moyenne des SEG dernières positions contre les SEG
            if len(v.hist) >= 2 * SEG:                      # d'avant (le bruit de position divisé par deux)
                a = np.mean([h[1:] for h in v.hist[-SEG:]], axis=0)
                b = np.mean([h[1:] for h in v.hist[-2 * SEG:-SEG]], axis=0)
                moved = float(np.linalg.norm(a - b)) >= STOP_D
                if DRONES_V2:                               # arrêt en cours : comparé à son ANCRE (moyenne du début
                    if v.anchor is not None:                # de l'arrêt), pas aux 6 pas d'avant : un écart de bruit
                        far = float(np.linalg.norm(a - v.anchor)) >= ANCHOR_D       # ne remet plus le compte à zéro
                        if far and not moved and not v.reanchored:
                            v.anchor, v.reanchored = a, True    # une fois par arrêt : ancre posée trop tôt (fin de
                        else:                                   # glissade encore lente, bruit)
                            moved = moved or far
                    if moved:
                        v.anchor, v.reanchored = None, False
                    elif v.anchor is None and float(np.linalg.norm(a - b)) < ANCHOR_START:
                        v.anchor = a                        # ancre posée une fois la fin de glissade passée
            elif len(v.hist) < (YOUNG2 if DRONES_V2 else YOUNG):     # piste toute neuve : on ne sait pas encore
                moved = True
            else:                                           # jeune : déplacement depuis la première mesure
                d = float(np.linalg.norm(np.subtract(v.hist[-1][1:], v.hist[0][1:])))
                moved = d >= (YOUNG2_D if DRONES_V2 else max(YOUNG_D, YOUNG_V * (len(v.hist) - 1)))
            if moved and len(v.hist) >= (YOUNG2 if DRONES_V2 else YOUNG):
                v.moved_t = t                               # vue rouler : un drone qui bougeait est vivant
            if moved:
                v.t_still, v.obs = None, 0
            elif v.t_still is None:
                v.t_still = t
            elif v.t_proof < v.t_still:
                contact = any(math.hypot(float(o.pos[0]) - x, float(o.pos[1]) - y) < CONTACT_R
                              for o in alive_now if o is not q)   # poussé par un vivant prouvé (pas par une épave
                #                                                   voisine : tas d'épaves de MapKill04, jamais rouge)
                if not contact:
                    v.obs += 1
            if v.t_proof == t:
                v.etat = VIVANT
            elif v.glide_t is not None and v.t_still is None:
                v.etat = GLISSE
            elif v.t_still is not None and v.t_proof < v.t_still:
                v.etat = ARRET
            else:
                v.etat = VIVANT

    @staticmethod
    def _lively(v, t) -> bool:
        return v is not None and (t - v.t_proof <= CONTACT_PROOF or v.t_still is None)

    def rows(self, tracks) -> list:
        out = []
        for q in tracks:
            v = self.state.get(q.id) if q.kind == DRONE else None
            if v is None or q.lost:
                continue
            out.append((round(float(q.pos[0]), 1), round(float(q.pos[1]), 1), v.etat, v.obs,
                        v.glide_t is not None, v.qui))
        return out
