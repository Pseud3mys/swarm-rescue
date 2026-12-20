"""Zones spéciales d'un drone seul, prêtes pour une couche radio (reprise compacte de swarm/brain_zones.py).

Unifié selon docs/AUDIT_UNIFICATION_AGENT_SLAM.md, § 5 (étape 5, branchée sur le canal `zcell` de l'étape 4 et sur
la couche `COV_BODY` de l'étape 3). Trois structures séparées :
  - `NoComModel` : où est la zone sans radio connue. Remplace `near_gate` / `near_entry` : lobe derrière chaque
    passage connu (le mien ou reçu) + cellules de 24 px où un drone (moi ou un autre : canal « zcell » de la
    sémantique) a été sans radio. `contains(xy, marge)`, `heading_into(xy, u)` (point ou sa lancée sur 75 px),
    `known_entry(xy, u)` (décide le rebond `nocom_bounce`) ;
  - `Suspect` (pilier 1) : un voisin proche qui se tait d'un coup alors que MA radio marche, hors zone sans radio
    connue (ni lui ni sa lancée) -> disque provisoire juste devant son dernier point ; levé par une nouvelle de lui,
    une preuve de vie devant (rayon élargi sans GPS), un corps de drone déjà passé au point devant (COV_BODY,
    crochet body_visited : une KillZone tue tout corps qui y entre), une entrée sans radio apprise depuis, une épave
    qui l'explique ;
  - `Wreck` (pilier 2) : une piste de DRONE immobile que rien n'explique. Seule l'épave physique est gardée : les
    capsules de glissade (coupure -> épave) sont dessinées à la volée dans `_discs`, jamais stockées.
    COV_BODY n'est PAS branché sur les épaves (choix du 2026-12-16) : un corps ne traverse pas une épave présente
    (le suivi de piste voit déjà qu'elle a bougé), et `cov_t` est le dernier pas VU, pas le pas de la traversée :
    `since_t = t_first` lèverait à tort une vraie épave regardée par un témoin.

Sans radio (ce que le drone sait seul) :
  - passages d'une zone sans radio / sans GPS : MON signal se coupe ou revient -> passage = dernière position avec le
    signal, orienté vers l'intérieur (sens de marche des 10 derniers pas) ; envoyé à la sémantique (zone_cross,
    zone_inside) ; entrée puis sortie de la même zone -> lien ;
  - épave possible : une piste de drone immobile (< STILL_R px), suivie au sémantique.
Avec une radio (crochets à remplir par la couche com, inactifs sinon) :
  - heard(origine, t, pos, vel) : voisin entendu (balise) ;
  - missing(t) -> origines muettes : une épave possible qu'un drone muet a pu atteindre devient CONFIRMÉE ;
  - news(o) : pas de la dernière nouvelle relayée ; alive(x, y, r, depuis, r_sans_gps) : drone annoncé là ;
  - remote : World (gates(kind), suspects_rx, wrecks(), drones, me).

Zones dans une NoComZone connue : AUCUN disque orange (un collègue qui saisit, attend ou freine n'est pas une épave) ;
le suivi continue en silence et ne passe au rouge qu'après NOCOM_CONFIRM pas (NOCOM_OBS_CONFIRM réellement observés).
Une épave n'est jamais effacée parce qu'elle est près d'une entrée sans radio (une KillZone peut border la NoComZone).
Zone confirmée : disque interdit (route) ; provisoire : interdit aussi tant qu'il dure (prudence).

    z = Zones(semantic) ; z.step(t, pos, comm_ok, gps_ok, drone_tracks, carrying) ; z.discs -> [(x, y, r, confirmé)]
"""
from __future__ import annotations

import math
import os
from collections import deque
from dataclasses import dataclass
from typing import NamedTuple, Optional

import numpy as np

from . import tracks
from .semantic_comm import ZCELL

KILL_R = 90.0           # px : disque autour d'une épave / devant un soupçon (swarm : 75 ; un peu plus large)
AHEAD = 50.0            # px : soupçon, centre du disque devant son dernier point
# --- épaves
MATCH_R = 30.0          # px : une piste de drone à moins de ça d'une épave possible est la même
STILL_R = 25.0          # px : ... et elle est restée immobile si elle n'a pas bougé de plus (hystérésis < MATCH_R)
SEEN_GAP = 20           # pas : perdue de vue plus longtemps, l'immobilité recommence à zéro (un drone vivant a pu
                        # partir et un autre, ou lui, revenir là : sinon « vu immobile » comptait toute l'absence)
SEEN_MIN = 10           # pas : épave possible vue au moins ça : confirmable par une bulle de soupçon
OBS_SEEN = 6            # pas réellement observés immobile avant confirmation dans une bulle de soupçon
OBS_KILL = 15           # pas réellement observés immobile avant confirmation sans soupçon (zone comm)
KILL_CONFIRM = 40       # pas d'immobilité avant confirmation sans soupçon (zone comm)
PRUD_MIN = 3            # pas : épave possible en alerte (soupçon / muet) : disque de prudence aussitôt
NOCOM_PRUD = 20         # pas : immobile, muet, vu sans radio HORS NoComZone connue : prudence (freiner avant une KillZone)
NOCOM_OBS_PRUD = 14     # pas réellement observés pour cette prudence
NOCOM_PRUD_LIFE = 45    # pas : mémoire courte hors vue d'une épave possible sans alerte
NOCOM_CONFIRM = 400     # pas : en NoComZone ou sans radio fraîche : épave confirmée au seul capteur, filtre lent
                        # (un mort ne bouge plus ; à 150, des drones vivants coincés dans la zone se confirmaient morts)
NOCOM_OBS_CONFIRM = 160 # pas réellement observés immobile avant ce rouge
PROV_LIFE = 600         # pas : un disque provisoire sans nouvelle tombe
COMM_GRACE = 25         # pas après retour radio avant de se fier aux silences globaux (world.drones se rafraîchit)
# --- soupçons
LEASE = 4               # pas : un voisin entendu il y a moins que ça parle encore (balise chaque pas à portée ;
                        # à moins de NEAR_HEARD il ne sort pas de portée si vite : 4 pas de silence = coupure)
SILENCE_MAX = 30        # pas : un silence est encore jugé jusque-là (une fois par silence), si MA radio a tenu depuis
NEAR_HEARD = 200.0      # px : distance au voisin quand je l'ai entendu, en deçà un silence est une coupure
ALIVE_R = 35.0          # px : balise récente à moins de ça d'un drone immobile vu : c'est lui, vivant
ALIVE_NOGPS_R = 95.0    # px : preuve de vie élargie quand moi ou le voisin sommes sans GPS (dérive SLAM)
SLIDE = 260.0           # px : un drone tué glisse sur sa lancée : épave cherchée de la coupure jusque-là devant elle
SLIDE_LAT = 60.0        # px : ... à moins de ça de sa ligne de marche
MUTE_OWN = 30           # pas : un voisin que J'AI entendu se taire, sans nouvelle relayée depuis : muet (sans attendre STALE)
WRECK_CLUSTER = 110.0   # px : épaves confirmées plus proches (de proche en proche) = une seule mort
# --- NoComZone connue
NOCOM_BACK = 35.0       # px : le lobe commence ça avant le passage (dernière position avec radio)
NOCOM_DEPTH = 240.0     # px : profondeur du lobe derrière une entrée sans radio connue (dans son axe)
NOCOM_LAT = 80.0        # px : demi-largeur du lobe (ne pas avaler un couloir ou une zone mortelle voisine)
ZCELL_R = 30.0          # px : une cellule couvre jusque-là autour de son centre (M02 : KillZone à 20 px du bord)
MERGE = 30.0            # px : deux passages plus proches, tournés pareil = le même
HEAD_LOOK = 75.0        # px : lancée regardée par heading_into (DRONE_EVERY pas x vitesse de croisière)
# --- chaîne unique orange / rouge sur l'état de vie des pistes (cibles.VieDrones), option SLAM_CIBLES=2
V2 = os.environ.get("SLAM_CIBLES", "1") == "2"
ORANGE_OBS_MOVED = 25   # ... si je l'ai vue rouler avant (un drone qui bougeait est vivant : témoin, bouchon)
ORANGE_OBS = 1          # pas observés arrêté sans preuve, jamais vue rouler : orange tout de suite. Gardé à 1 : essayé à 5 et
#                         à 10 le 2026-12-19, MapKill04 g7 passe de 2-5 morts à 7-9 (les drones qui arrivent à 8-9 px/pas
#                         ne voient l'épave que 6 à 10 pas) ; M02 g11 : oranges sur vivants 72 (orange 1), 41 (5), 30 (10)
RED_GLIDE_OBS = 50      # glissade vue puis arrêtée sans preuve ça : rouge (20 : faux rouges sur des vivants freinés
#                         sans commande, MapKill04 g8 ; la glissade seule n'est qu'un déclencheur d'orange). 40 -> 50
#                         (2026-12-20, M02 g11 : un vivant arrêté en douceur, rouge 2 pas avant son battement)
RED_STILL_OBS_MOVED = 90    # ... si je l'ai vue rouler avant (sans glissade) : un drone qui bougeait est vivant
RED_BY_STILL = True     # V2 + suivi des drones v2 : rouge par immobilité (choix d'Alexandre, banc du 2026-12-19) :
#                         sans radio fraîche, RED_STILL_OBS pas observés immobile (ancre cibles.ANCHOR_D) suffisent ;
#                         avec radio, seulement s'il manque quelqu'un qui a pu venir là (règle d'essaim)
RED_STILL_OBS = 45      # banc : aucun vivant sans radio 40 pas immobile à 6 px ; mais en partie (M02, 2026-12-19, 3 graines)
#                         des vivants sans radio bloqués restaient 40 à 900 pas : 3 à 36 faux rouges par partie. Corrigé par
#                         le battement de vie (body.BEAT_T = 25) ; délai allongé un peu (Alexandre), 40 -> 45. À 60, MapKill04
#                         n'a plus aucun rouge (le tas d'épaves est vu 40 à 60 pas par chacun) : 5 à 9 morts
RED_MUTE_OBS = int(os.environ.get("SLAM_MUTE_OBS", "40"))      # avec radio, s'il manque quelqu'un qui a pu venir là (« muet inexpliqué ») : 40 pas observés.
#                         À 15 (OBS_KILL) : 2 à 7 faux rouges par partie sur M02 ; sans cette branche, MapKill04 g7 n'a plus
#                         aucun rouge et deux porteurs meurent en traversant la zone (2/4 sauvés). Sûr avec le battement
#                         (body.BEAT_T = 30 : un vivant ne reste pas 40 pas immobile)
SHARE_ORANGE = os.environ.get("SLAM_SHARE_ORANGE", "0") == "1"   # oranges partagés par radio (demandé le 2026-12-20),
#                         coupé par défaut : M02 ×3 et F02 ×2 font 1 mort avec ou sans (le 1er drone qui entre), mais
#                         MapKill04 tombe à 1-3/4 sauvés avec (porteurs bloqués devant les oranges, même en simple
#                         ralentissement) contre 4/4 sans. SLAM_SHARE_ORANGE=1 pour le remettre
ORANGE_SHARE_OBS = int(os.environ.get("SLAM_ORANGE_SHARE_OBS", "10"))   # pas observés avant de partager un orange
#                         d'immobilité seule (M02 : la plupart des oranges sur des vivants tombent avant)
MUTE_ORANGE = os.environ.get("SLAM_MUTE_ORANGE", "1") != "0"   # orange à la dernière position d'un muet inexpliqué
MUTE_STALE = int(os.environ.get("SLAM_MUTE_STALE", "25"))   # pas sans nouvelle (positions relayées tous les 10 pas) :
#                         M02 g13, un 2e drone meurt 37 pas après le 1er au même endroit (STALE = 60 trop tard)
_DBG = os.environ.get("SLAM_MUTE_DBG") == "1"
SEEN_ALIVE_LIFTS = os.environ.get("SLAM_SEEN_ALIVE_LIFTS", "0") == "1"
MUTE_MAX = 2            # muets inexpliqués au plus en même temps (au-delà : partition radio, pas des morts)
MUTE_NEAR_R = 230.0     # px : un drone resté relié était à moins de ça de lui quand il s'est tu (portée radio 250 px ;
#                         150 : F02, personne assez près de l'épave cachée, 2 morts)
MUTE_NEAR_T = 15        # pas après sa dernière nouvelle pendant lesquels on regarde qui était près (un vivant s'éloigne)
MUTE_AHEAD = 60.0       # px : 2e disque devant elle (positions annoncées tous les 10 pas ; un mort glisse encore)
OBS_CARRY = os.environ.get("SLAM_OBS_CARRY", "1") != "0"   # le compte d'observation reste sur l'épave quand sa piste est
#                         perdue puis refaite (diagnostic du 2026-12-19, P1 n° 7 : MapKill04, le tas est vu par morceaux de
#                         moins de 40 pas, jamais rouge). Il repart de zéro quand la piste bouge (battement d'un vivant).
OBS_CARRY_R = 8.0       # px : la piste refaite est au même point (cibles.ANCHOR_D) ; un battement déplace de 22 px
ORANGE_LIFE = 150       # pas : un orange plus revu tombe (il a pu repartir) ; un rouge reste
ORANGE_GLIDE_LIFE = 600 
RESCUE_FREE = 150.0     # px : V2, pas d'épave possible à moins de ça du centre de secours (drones garés)
ORANGE_STILL_R = 60.0   # px : disque d'un orange d'immobilité seule (glissade : KILL_R et le trait)
WATCH_V2_BACK = 3       # pas : V2, le témoin attend là où j'étais il y a 3 pas (j'y étais vivant, je la voyais)
    # ... sauf après une glissade vue : l'épave peut ne plus être revue de près
# --- témoin
WATCH_BACK = 60.0       # px : le témoin attend derrière la coupure (hors de la bulle), face à elle
WATCH_SIDE = 45.0       # px : le témoin se range à droite de sa ligne de visée (couloir de 120 px : contre le mur)
WATCH_BEAT = 20         # pas : ... et bat de WATCH_BEAT_D px vers le milieu tous les WATCH_BEAT pas
WATCH_BEAT_D = 25.0
WATCH_T = 150           # pas : le témoin abandonne après ça


class Suspect(NamedTuple):
    """Coupure vue de dehors : dernier point entendu, sens de marche (unitaire), pas du soupçon. Tuple (format radio)."""
    x: float
    y: float
    ux: float
    uy: float
    t: int

    def ahead(self) -> tuple:
        return self.x + AHEAD * self.ux, self.y + AHEAD * self.uy


@dataclass
class Wreck:
    """Épave possible (physique : jamais une capsule de glissade)."""
    pos: np.ndarray
    t_first: int                        # premier pas vu immobile ici
    t_last: int                         # dernier pas vu
    obs: int = 1                        # pas réellement observés immobile
    had_comm: bool = False              # vue au moins une fois avec une radio fraîche
    confirmed: bool = False
    alert: bool = False                 # un soupçon ou un muet inexpliqué l'explique
    inside: bool = False                # dans la NoComZone connue (régime lent, pas d'orange)
    glide: bool = False                 # V2 : glissade vue (cibles.VieDrones)
    orange: bool = False                # V2 : doute (glissade vue, ou arrêtée sans preuve de vie ORANGE_OBS pas)
    cut: Optional[tuple] = None         # coupure (x, y, ux, uy) qui l'a confirmée : capsule de glissade
    seen_moving: bool = False           # V2 : sa piste a été vue rouler avant l'arrêt (orange plus lent)
    qid: Optional[int] = None           # V2 : piste qui l'a posée (levée par SA preuve de vie, même partie loin)
    vobs: int = 0                       # V2 : dernier compte de la piste qid (le compte de l'épave le cumule)


class NoComModel:
    """Zone sans radio connue : lobe derrière chaque passage connu + cellules où un drone a été sans radio."""

    def __init__(self, zones: "Zones"):
        self.z = zones
        self.cells: set = set()
        self._n = 0                                     # cellules de la sémantique déjà lues

    def add_inside(self, xy) -> None:
        self.cells.add((int(math.floor(xy[0] / ZCELL)), int(math.floor(xy[1] / ZCELL))))

    def sync(self) -> None:
        """Lit les cellules « sans radio » de la sémantique (canal zcell : les miennes et celles reçues). Elles ne
        font que grandir : relues seulement quand leur nombre change."""
        sem = self.z.sem
        src = sem.zcells("radio") if sem is not None else None
        if not src or len(src) == self._n:
            return
        self.cells |= src
        self._n = len(src)

    def _in_lobe(self, xy, margin, back=NOCOM_BACK) -> bool:
        for g in self.z.known("radio"):
            dx, dy = xy[0] - g[0], xy[1] - g[1]
            along = dx * g[2] + dy * g[3]
            lat = abs(-dx * g[3] + dy * g[2])
            if -back - margin <= along <= NOCOM_DEPTH + margin and lat <= NOCOM_LAT + margin:
                return True
        return False

    def _in_cells(self, xy, margin) -> bool:
        if not self.cells:
            return False
        r = ZCELL_R + margin
        cx, cy = xy[0] / ZCELL, xy[1] / ZCELL
        k = int(math.ceil(r / ZCELL)) + 1
        i0, j0 = int(math.floor(cx)), int(math.floor(cy))
        for i in range(i0 - k, i0 + k + 1):
            for j in range(j0 - k, j0 + k + 1):
                if (i, j) in self.cells and math.hypot((i + 0.5) * ZCELL - xy[0], (j + 0.5) * ZCELL - xy[1]) <= r:
                    return True
        return False

    def contains(self, xy, margin: float = 0.0, strict: bool = False) -> bool:
        """Dans la zone connue, à `margin` px près. strict : sans la bande devant les passages (côté radio), pour
        juger une épave : une KillZone peut border la NoComZone."""
        zf = self.z.field
        if zf is not None:                             # zone en pixels (diffuse.py) : cellules vécues + lobes, coupée aux
            if zf.near_nocom(xy, margin):              # murs, aux entrées / sorties connues et aux passages avec radio.
                return True                            # Mes cellules d'à l'instant (la forme se recalcule par pas) :
            return self._in_cells(xy, margin)
        return self._in_lobe(xy, margin, 0.0 if strict else NOCOM_BACK) or self._in_cells(xy, margin)

    def heading_into(self, xy, u=None, lookahead: float = HEAD_LOOK) -> bool:
        """Le point, ou sa lancée sur `lookahead` px (sens u), est dans la zone ; sans sens : marge `lookahead`."""
        if u is None:
            return self.contains(xy, lookahead)
        n = math.hypot(u[0], u[1])
        if n < 1e-6:
            return self.contains(xy, lookahead)
        ux, uy = u[0] / n, u[1] / n
        for s in np.arange(0.0, lookahead + 1e-6, 15.0):
            if self.contains((xy[0] + s * ux, xy[1] + s * uy)):
                return True
        return False

    def known_entry(self, xy, u) -> bool:
        """J'entre par un passage déjà connu (même sens) ou dans une partie déjà vue de la zone."""
        for g in self.z.known("radio"):
            if math.hypot(g[0] - xy[0], g[1] - xy[1]) < 2 * MERGE and g[2] * u[0] + g[3] * u[1] > 0.0:
                return True
        return self.contains(xy)



class Zones:
    def __init__(self, semantic=None):
        self.sem = semantic
        self.gates = {"radio": [], "gps": []}          # (x, y, ux, uy) : passages, vers l'intérieur
        self.links = {"radio": [], "gps": []}          # (entrée, sortie)
        self._in = {"radio": None, "gps": None}        # passage d'entrée de la zone où je suis
        self._prev = {"radio": True, "gps": True}
        self._ok = {"radio": None, "gps": None}        # dernière position avec le signal
        self._hist = deque(maxlen=10)
        self.nocom = NoComModel(self)
        self.field = None                              # diffuse.ZoneField (posé par body) : forme en pixels de la zone sans radio
        self.wrecks: list = []                         # [Wreck] : épaves physiques seulement
        self.suspects: dict = {}                       # origine -> Suspect (les miens)
        self.neigh: dict = {}                          # origine -> (t, pos, vel, distance à moi, carrying, gps_ok)
        self.missing = None                            # crochet radio : t -> [origines muettes] ; None sans radio
        self.news = None                               # crochet : origine -> pas de sa dernière nouvelle (relayée)
        self.alive = None                              # crochet : (x, y, r, depuis, r_sans_gps) -> un drone annoncé là
        self.remote = None                             # crochet : World (gates(kind), suspects_rx, me) ; None sans partage
        self.body_visited = None                       # crochet : (xy, since_t) -> un corps de drone est passé là (COV_BODY)
        self.vie = None                                # crochet V2 : cibles.VieDrones (état de vie des pistes)
        self.rescue_pos = None                         # centre de secours connu (body) : V2, on s'y gare
        self.live_suspects: dict = {}                  # origine -> Suspect : les miens + reçus non levés
        self.log: list = []                            # (t, quoi, détail)
        self.discs: list = []
        self.shared: list = []                         # oranges que je partage : [(x, y, r, dernier pas vu, muet ou -1)]
        self._last_pos: dict = {}                      # origine -> (avant-dernière, dernière) position annoncée
        self._mute_pts: list = []                      # centres des oranges « il manque quelqu'un »
        self._pos_hist: dict = {}                      # origine -> positions annoncées [(pas, (x, y))]
        self._my_hist = deque(maxlen=800)              # mes positions [(pas, (x, y), radio)] (F02 g7 : le témoin, seul
        #                                                avec le mort, ne retrouve l'essaim que des centaines de pas après)
        self._mute_ok: dict = {}                       # muet -> (pas de sa dernière nouvelle, centres des oranges)
        self._mute = False                             # il manque quelqu'un (crochet missing), au dernier pas
        self._silenced: dict = {}                      # origine -> pas de la dernière balise déjà jugée (un silence, une fois)
        self.watch = None                              # témoin : {pt, t0, s (origine) | w (épave)} ; body y reste
        self.nocom_bounce = None                       # 1er drone dans une NoComZone inconnue : ressort aussitôt prévenir
        self._pos = None
        self._comm = True
        self._gps = True
        self._comm_up_t = -1000                        # pas du dernier retour radio (délai de grâce COMM_GRACE)

    # ------------------------------------------------------------------ crochets radio
    def heard(self, origin, t, pos, vel, carrying: bool = False, gps_ok: bool = True) -> None:
        pos = np.asarray(pos, float)
        me = self._hist[-1] if self._hist else pos
        self.neigh[origin] = (t, pos, np.asarray(vel, float), float(math.hypot(pos[0] - me[0], pos[1] - me[1])),
                              bool(carrying), bool(gps_ok))
        if self.suspects.pop(origin, None) is not None:
            self.log.append((t, "soupçon levé", origin))

    # ------------------------------------------------------------------ un pas
    def step(self, t, pos, comm_ok: bool, gps_ok: bool, drone_tracks=(), carrying: bool = False) -> None:
        pos = np.asarray(pos, float)
        self._hist.append(pos.copy())
        for kind, ok in (("radio", comm_ok), ("gps", gps_ok)):
            if ok:
                self._ok[kind] = pos.copy()
            if kind == "radio" and ok and not self._prev["radio"]:
                self._comm_up_t = t
            if ok != self._prev[kind] and len(self._hist) == self._hist.maxlen and self._ok[kind] is not None:
                self._cross(t, kind, entering=not ok, carrying=carrying)
            self._prev[kind] = ok
            if self.sem is not None:
                self.sem.zone_inside(kind, pos, not ok)
            elif kind == "radio" and not ok:
                self.nocom.add_inside(pos)
        self.nocom.sync()
        self._pos = pos
        self._comm = bool(comm_ok)                 # sans radio, je n'entends rien : ni silence ni « muet » ne prouvent
        self._gps = bool(gps_ok)
        if self.nocom_bounce is not None:
            nb = self.nocom_bounce
            if carrying or t - nb["t0"] > 60:
                self.nocom_bounce = None
            elif comm_ok:
                if nb["out_t"] is None:
                    nb["out_t"] = t
                if t - nb["out_t"] >= 5:           # radio revenue + 5 pas pour lever le soupçon et diffuser la porte
                    self.nocom_bounce = None
        if comm_ok:
            self._silences(t, pos)
        self._refresh_suspects(t)
        if V2 and self.vie is not None:
            self._wrecks_v2(t, drone_tracks)
        else:
            self._wrecks(t, drone_tracks)
        self._discs(t)
        self._watch(t, pos, carrying=carrying)

    def _cross(self, t, kind, entering, carrying: bool = False) -> None:
        u = self._hist[-1] - self._hist[0]
        n = float(np.linalg.norm(u))
        if n < 3.0:
            return                                     # presque immobile : sens inconnu
        u = u / n if entering else -u / n              # vers l'intérieur
        x1 = self._ok[kind]
        already_known = kind == "radio" and entering and self.nocom.known_entry(x1, u)
        g = next((g for g in self.gates[kind] if math.hypot(g[0] - x1[0], g[1] - x1[1]) < MERGE
                  and g[2] * u[0] + g[3] * u[1] > 0.0), None)
        if g is None:
            g = (round(float(x1[0]), 1), round(float(x1[1]), 1), round(float(u[0]), 2), round(float(u[1]), 2))
            self.gates[kind].append(g)
        self.log.append((t, f"{kind} {'entrée' if entering else 'sortie'}", g))
        if kind == "radio" and entering and not already_known and not carrying and self.nocom_bounce is None:
            # 1er drone à découvrir cette zone sans radio : ressort aussitôt lever le rond orange et prévenir l'essaim
            self.nocom_bounce = dict(pt=np.asarray(x1, float) - 45.0 * u, t0=t, out_t=None)
            self.log.append((t, "radio rebond", tuple(np.round(x1).astype(int))))
        if self.sem is not None:
            prev = self._hist[-2] if len(self._hist) > 1 else self._hist[-1]
            self.sem.zone_cross(kind, prev, self._hist[-1], entering)
        if entering:
            self._in[kind] = g
        elif self._in[kind] is not None:
            if g != self._in[kind] and (self._in[kind], g) not in self.links[kind]:
                self.links[kind].append((self._in[kind], g))
            self._in[kind] = None

    # ------------------------------------------------------------------ preuves de vie
    def _alive_r(self, peer_gps: bool = True) -> float:
        return ALIVE_R if (self._gps and peer_gps) else ALIVE_NOGPS_R

    def _beacon_near(self, x, y, since) -> bool:
        """Une balise (entendue directement) d'au moins `since` à moins du rayon de preuve de vie."""
        for n in self.neigh.values():
            if n[0] >= since and math.hypot(n[1][0] - x, n[1][1] - y) < self._alive_r(len(n) <= 5 or n[5]):
                return True
        return False

    def _relayed_near(self, x, y, since) -> bool:
        if self.alive is None:
            return False
        try:
            return bool(self.alive(x, y, self._alive_r(), since, ALIVE_NOGPS_R))
        except TypeError:
            return bool(self.alive(x, y, self._alive_r(), since))

    def alive_at(self, xy, t) -> bool:
        """Un drone entendu récemment est là : sa balise, ou sa position relayée (mémoire partagée).
        Tolérance élargie à ALIVE_NOGPS_R si moi ou le voisin sommes sans GPS (dérive SLAM)."""
        x, y = float(xy[0]), float(xy[1])
        return self._beacon_near(x, y, t - LEASE + 1) or self._relayed_near(x, y, t - 25)

    def alive_ahead(self, s, t) -> bool:
        """Preuve de vie : un drone annoncé (balise ou relayé) devant le soupçon depuis qu'il existe."""
        s = Suspect(*s)
        x, y = s.ahead()
        return self._beacon_near(x, y, s.t) or self._relayed_near(x, y, s.t)

    # ------------------------------------------------------------------ NoComZone (compatibilité)
    def near_gate(self, xy) -> bool:
        """Dans ou à l'entrée d'une zone sans radio connue (NoComModel.contains)."""
        return self.nocom.contains(xy)

    def known(self, kind) -> list:
        """Mes passages + ceux reçus, fusionnés (même règle que _cross : < MERGE px et même sens)."""
        out = list(self.gates[kind])
        if self.remote is not None:
            for g in self.remote.gates(kind):
                if not any(math.hypot(g[0] - h[0], g[1] - h[1]) < MERGE and g[2] * h[2] + g[3] * h[3] > 0.0 for h in out):
                    out.append(g)
        return out

    # ------------------------------------------------------------------ coupures vues de dehors (radio)
    def _silences(self, t, pos) -> None:
        """Un voisin proche, en marche, se tait alors que ma radio a tenu depuis sa dernière balise : soupçon, sauf
        si lui ou sa lancée entre dans la NoComZone connue. Chaque silence est jugé une fois."""
        for o, n in self.neigh.items():
            tl, p, v, d = n[0], n[1], n[2], n[3]
            if t - tl < LEASE or t - tl > SILENCE_MAX or o in self.suspects or self._silenced.get(o) == tl:
                continue                               # parle encore, silence trop ancien, déjà suspect ou déjà jugé
            if self._comm_up_t > tl:
                continue                               # ma radio s'est coupée depuis : son silence ne prouve rien
            self._silenced[o] = tl
            sp = float(np.linalg.norm(v))
            if sp > 0.3 and d < NEAR_HEARD and not self.nocom.heading_into(p, v):
                self.suspects[o] = Suspect(float(p[0]), float(p[1]), float(v[0] / sp), float(v[1] / sp), int(t))
                self.log.append((t, "soupçon", o))

    # ------------------------------------------------------------------ épaves
    def _comm_fresh(self, t) -> bool:
        """Radio active et assez fraîche après une sortie de zone sans radio pour que world.drones soit à jour."""
        return self._comm and (t - self._comm_up_t >= COMM_GRACE)

    def _mute_explained(self, o, d) -> bool:
        """Le muet o est entré dans la NoComZone connue (sa dernière position relayée, ou sa lancée)."""
        xy = (d[1], d[2])
        n = self.neigh.get(o)
        if n is not None and n[0] >= d[0] - 10 and float(np.linalg.norm(n[2])) > 0.3:
            return self.nocom.heading_into(xy, n[2])
        return self.nocom.heading_into(xy, None)      # sans sens : la marge couvre DRONE_EVERY pas de marche

    def _confirmed_clusters(self) -> int:
        """Morts déjà expliquées : épaves confirmées (locales + reçues) regroupées de proche en proche."""
        pts = [w.pos for w in self.wrecks if w.confirmed]
        if self.remote is not None:
            pts += [np.array(p, float) for p in self.remote.wrecks()]
        n, seen = 0, [False] * len(pts)
        for i in range(len(pts)):
            if seen[i]:
                continue
            n += 1
            stack, seen[i] = [i], True
            while stack:
                a = pts[stack.pop()]
                for j in range(len(pts)):
                    if not seen[j] and math.hypot(pts[j][0] - a[0], pts[j][1] - a[1]) < WRECK_CLUSTER:
                        seen[j] = True
                        stack.append(j)
        return n

    def _unexplained_mute(self, mute, at=None, t_seen=None) -> list:
        """Drones muets non expliqués par la NoComZone connue ni par une épave déjà confirmée,
        et (si `at`/`t_seen` sont fournis) qui ont physiquement pu atteindre l'épave avant `t_seen`."""
        if not mute:
            return []
        unexp = []
        drones = self.remote.drones if self.remote is not None else {}
        for o in mute:
            d = drones.get(o)
            if d is not None:
                if self._mute_explained(o, d):
                    continue                           # entré dans la zone sans radio connue : vivant là-bas
                if at is not None and t_seen is not None:
                    if d[0] > t_seen + 5:
                        continue                       # encore entendu vivant après l'apparition de cette épave
                    if math.hypot(d[1] - at[0], d[2] - at[1]) > max(0, t_seen - d[0]) * 7.5 + 140.0:
                        continue                       # trop loin lors de sa dernière balise pour être arrivé là
            unexp.append(o)
        if not unexp:
            return []
        return unexp if len(unexp) > self._confirmed_clusters() else []

    def _wrecks(self, t, drone_tracks) -> None:
        """Épave : une piste de drone que personne n'annonce (pas un drone qui parle là) et qui reste à sa place.
        L'observation se cumule d'un passage à l'autre (premier/dernier pas + nombre de pas réellement observés).
        Confirmée en zone radio :
          - dans une bulle de soupçon : si CE drone suspect lui-même est muet (_mute_own ou dans missing) ;
          - sans soupçon : seulement s'il reste un muet inexpliqué pouvant avoir atteint cette place.
        Dans la NoComZone connue, ou vue sans radio fraîche : rouge après NOCOM_CONFIRM / NOCOM_OBS_CONFIRM pas
        effectivement observés, sans orange avant."""
        comm_fresh = self._comm_fresh(t)
        for q in drone_tracks:
            if q.lost or t - getattr(q, "t_sem", q.t) > 2:     # vue par le sémantique : un drone (un amas recalé au
                continue                                       # lidar seul n'en est pas la preuve)
            w = min(self.wrecks, key=lambda w: math.hypot(w.pos[0] - q.pos[0], w.pos[1] - q.pos[1]), default=None)
            if w is None or math.hypot(w.pos[0] - q.pos[0], w.pos[1] - q.pos[1]) >= MATCH_R:
                self.wrecks.append(Wreck(q.pos.copy(), t, t, 1, comm_fresh))
                continue
            if w.confirmed:
                continue                               # confirmée : rien ne la lève
            if (math.hypot(w.pos[0] - q.pos[0], w.pos[1] - q.pos[1]) > STILL_R or t - w.t_last > SEEN_GAP
                    or (self._comm and self.alive_at(q.pos, t))):
                w.t_first, w.pos, w.obs, w.had_comm, w.alert = t, q.pos.copy(), 1, comm_fresh, False
            else:
                if w.t_last != t:
                    w.obs += 1
                if comm_fresh:
                    w.had_comm = True
            w.t_last = t
        keep = []
        raw_mute = self.missing(t) if (self.missing is not None and comm_fresh) else []
        mute_set = set(raw_mute)
        unexp = self._unexplained_mute(raw_mute)
        self._mute = bool(unexp)
        sus = list(self.live_suspects.items())
        for w in self.wrecks:
            if not w.confirmed:
                if self._comm and self.alive_at(w.pos, t):
                    continue                           # un drone vivant émet de là : pas une épave
                seen, obs = w.t_last - w.t_first, w.obs
                w.inside = self.nocom.contains(w.pos, strict=True)
                inb = [(o, s) for o, s in sus if self._on_line(s, w.pos)]
                reach = bool(unexp) and bool(self._unexplained_mute(raw_mute, at=w.pos, t_seen=w.t_first))
                w.alert = bool(inb) or reach
                if w.had_comm and w.alert:
                    life = PROV_LIFE if (seen >= SEEN_MIN and obs >= OBS_SEEN) else 10
                else:
                    life = NOCOM_PRUD_LIFE if (seen >= NOCOM_PRUD and obs >= NOCOM_OBS_PRUD) else 10
                if t - w.t_last > life:
                    continue
                if w.inside or not w.had_comm or not comm_fresh:
                    # dans la zone sans radio connue ou vu sans radio fraîche : seulement une longue immobilité réelle
                    ok = (t - w.t_last == 0) and seen >= NOCOM_CONFIRM and obs >= NOCOM_OBS_CONFIRM
                else:
                    ok = (
                        ((t - w.t_last <= 3) and seen >= SEEN_MIN and obs >= OBS_SEEN
                         and any(self._mute_own(o, t) or o in mute_set for o, _ in inb))
                        or ((t - w.t_last == 0) and reach and seen >= KILL_CONFIRM and obs >= OBS_KILL)
                    )
                if ok:
                    w.confirmed = True                 # il manque quelqu'un : épave confirmée
                    if inb:                            # zone rouge de la coupure jusqu'à l'épave (elle commence là
                        w.cut = tuple(float(v) for v in inb[0][1][:4])   # où il s'est tu) : capsule, dans _discs
                    self.log.append((t, "épave confirmée", tuple(np.round(w.pos).astype(int))))
            keep.append(w)
        self.wrecks = keep

    def _wrecks_v2(self, t, drone_tracks) -> None:
        """Chaîne unique (conception § 6), sur l'état de vie des pistes (cibles.VieDrones), un seul drone suffit :
          - une piste vivante (preuve ce pas ou pas arrêtée) n'est pas une épave : son épave possible tombe ;
          - orange (doute) : glissade vue, ou arrêtée sans preuve de vie ORANGE_OBS pas observés ;
          - rouge : glissade vue puis RED_GLIDE_OBS pas sans preuve ; sinon, sans radio, RED_STILL_OBS pas sans preuve
            (RED_STILL_OBS_MOVED si vue rouler) ; avec radio, RED_MUTE_OBS pas s'il manque quelqu'un qui a pu venir là ;
            ou la bulle d'un soupçon dont le drone est muet. Le battement de vie (body.BEAT_T) garantit qu'un vivant
            ne reste pas immobile aussi longtemps (2026-12-19 : 0 faux rouge sur 6 parties M02 / MapKill04).
        La zone sans radio connue n'intervient plus : les preuves de vie sur la piste remplacent le régime lent.
        Capsule rouge : du point de mort (début de la glissade vue) jusqu'à l'épave."""
        comm_fresh = self._comm_fresh(t)
        state = self.vie.state
        for q in drone_tracks:
            if q.lost or q.t != t:
                continue
            v = state.get(q.id)
            if v is None:
                continue
            if (self.rescue_pos is not None and v.etat != "vivant"      # au centre de secours, on se gare : jamais
                    and math.hypot(q.pos[0] - self.rescue_pos[0], q.pos[1] - self.rescue_pos[1]) < RESCUE_FREE):
                continue                                    # d'épave possible (M02 : 1/3 des faux oranges)
            w = min(self.wrecks, key=lambda w: math.hypot(w.pos[0] - q.pos[0], w.pos[1] - q.pos[1]), default=None)
            near = w is not None and math.hypot(w.pos[0] - q.pos[0], w.pos[1] - q.pos[1]) < MATCH_R
            if v.etat == "vivant":
                if v.t_proof == t:                          # une vraie preuve ce pas (pas une piste neuve qui « bouge » :
                    #                                         centre qui saute sur un tas d'épaves) : ses soupçons tombent
                    gone = [x for x in self.wrecks if not x.confirmed and v.t_proof >= x.t_first
                            and (x.qid == q.id or math.hypot(x.pos[0] - q.pos[0], x.pos[1] - q.pos[1]) < MATCH_R)]
                    for x in gone:
                        if x.orange:
                            self.log.append((t, "orange levé (vivant)", tuple(np.round(x.pos).astype(int))))
                    self.wrecks = [x for x in self.wrecks if not any(x is g for g in gone)]     # preuve de vie : levé (par identité :
                    #                                              Wreck porte des tableaux numpy, == est ambigu)
                continue
            if not near:
                w = Wreck(q.pos.copy(), t, t, 0, comm_fresh, qid=q.id)
                self.wrecks.append(w)
            if w.confirmed:
                continue
            if w.qid == q.id or not OBS_CARRY:
                w.obs = int(v.obs) if (v.obs < w.vobs or not OBS_CARRY) else w.obs + int(v.obs) - w.vobs
            elif math.hypot(w.pos[0] - q.pos[0], w.pos[1] - q.pos[1]) < OBS_CARRY_R:
                w.obs += int(v.obs)                         # même épave, piste refaite (perdue de vue) : le compte suit
                w.qid = q.id
            else:
                w.obs, w.qid = int(v.obs), q.id             # une autre piste un peu plus loin : on repart
            w.vobs = int(v.obs)
            w.pos, w.t_last = q.pos.copy(), t
            w.seen_moving = v.moved_t is not None
            w.had_comm = w.had_comm or comm_fresh
            w.glide = v.glide_t is not None
            if w.glide and v.death is not None and w.cut is None:
                d = w.pos - v.death
                n = float(np.linalg.norm(d))
                if n > 1.0:
                    w.cut = (float(v.death[0]), float(v.death[1]), float(d[0] / n), float(d[1] / n))
        raw_mute = self.missing(t) if (self.missing is not None and comm_fresh) else []
        mute_set = set(raw_mute)
        unexp = self._unexplained_mute(raw_mute)
        self._mute = bool(unexp)
        if comm_fresh and self.remote is not None:   # muets pour l'orange : délai plus court que world.STALE (60)
            me = getattr(self.remote, "me", None)
            short = [o for o, d in self.remote.drones.items() if o != me and t - d[0] > MUTE_STALE]
            if _DBG and short and t % 5 == 0:
                print("MUTEDBG", t, me, short, self._unexplained_mute(short),
                      [(o, self._mute_explained(o, self.remote.drones[o])) for o in short], self._confirmed_clusters())
            self._track_mute(t, self._unexplained_mute(short))
        else:
            self._track_mute(t, [])
        sus = list(self.live_suspects.items())
        keep = []
        for w in self.wrecks:
            if not w.confirmed:
                if t - w.t_last > (ORANGE_GLIDE_LIFE if w.glide else ORANGE_LIFE):
                    if w.orange:
                        self.log.append((t, "orange expiré", tuple(np.round(w.pos).astype(int))))
                    continue
                inb = [(o, s) for o, s in sus if self._on_line(s, w.pos)]
                reach = bool(unexp) and bool(self._unexplained_mute(raw_mute, at=w.pos, t_seen=w.t_first))
                w.alert = bool(inb) or reach
                was = w.orange
                still_obs = ORANGE_OBS_MOVED if w.seen_moving else ORANGE_OBS
                w.orange = w.glide or w.obs >= still_obs or (w.alert and w.obs >= PRUD_MIN)
                if w.orange and not was:
                    why = "glissade" if w.glide else ("immobile" if w.obs >= still_obs else "alerte")
                    self.log.append((t, f"orange ({why})", tuple(np.round(w.pos).astype(int))))
                still_need = RED_STILL_OBS_MOVED if w.seen_moving else (RED_MUTE_OBS if comm_fresh else RED_STILL_OBS)
                still_red = RED_BY_STILL and tracks.DRONES_V2 and w.obs >= still_need and (not comm_fresh or reach)
                why = None
                if w.glide and w.obs >= RED_GLIDE_OBS:
                    why = "glissade"
                elif still_red:
                    why = "immobile" if not comm_fresh else "immobile+muet"
                elif comm_fresh and w.had_comm and t == w.t_last:
                    if w.obs >= OBS_SEEN and any(self._mute_own(o, t) or o in mute_set for o, _ in inb):
                        why = "bulle"
                    # « muet inexpliqué » à OBS_KILL = 15 pas retiré (2026-12-19) : 2 à 7 faux rouges par partie sur M02
                    # (des vivants dans la zone sans radio pas encore connue). Il reste « immobile+muet » : même délai
                    # que sans radio, car un vivant sans radio vu par un drone qui a la radio n'émet pas non plus.
                ok = why is not None
                if ok:
                    self.log.append((t, f"rouge ({why})", tuple(np.round(w.pos).astype(int))))                                      # rouge : l'épave et, si sa glissade a été vue, tout le
                    w.confirmed = True                      # trait depuis son début (w.cut, _wrecks_v2). Un soupçon
                    #                                         radio ne donne jamais de rouge : il reste un orange au
                    #                                         point de coupure, levé au retour du drone (Alexandre)
                    self.log.append((t, "épave confirmée", tuple(np.round(w.pos).astype(int))))
            keep.append(w)
        self.wrecks = keep

    def _track_mute(self, t, unexp) -> None:
        """Orange « il manque quelqu'un » (2026-12-20, F02 : une épave cachée dans la zone mortelle n'est vue par
        personne pendant 900 pas, un 2e drone y meurt). Un drone muet que la zone sans radio n'explique pas, là où la
        radio passait quand il s'est tu (_silenced_near) : disque orange à sa
        dernière position annoncée et devant elle. Gardé jusqu'à une nouvelle de lui ; jamais rouge (règle
        d'Alexandre : un soupçon radio reste orange)."""
        drones = self.remote.drones if self.remote is not None else {}
        for o, d in drones.items():                     # deux dernières positions annoncées : sens de marche
            h = self._last_pos.get(o)
            p = (float(d[1]), float(d[2]))
            if h is None or h[1] != p:
                self._last_pos[o] = (h[1] if h is not None else None, p)
                self._pos_hist.setdefault(o, deque(maxlen=30)).append((int(d[0]), p))
        if self._pos is not None:
            self._my_hist.append((int(t), (float(self._pos[0]), float(self._pos[1])), self._comm))
        for o in list(self._mute_ok):                   # nouvelles de lui : levé
            d = drones.get(o)
            if d is not None and self._mute_explained(o, d):   # entrée sans radio apprise depuis (MapKill04 : l'orange
                del self._mute_ok[o]                    # bouchait l'entrée de la zone sans radio 90 pas)
                self.log.append((t, "orange muet levé", o))
                continue
            if d is not None and d[0] > self._mute_ok[o][0]:
                del self._mute_ok[o]
                if t - d[0] <= MUTE_STALE:              # vraie nouvelle : levé. Une vieille, relayée en retard
                    self.log.append((t, "orange muet levé", o))   # (F02 g7), n'est pas une preuve de vie :
                elif o in unexp:                        # l'orange est reposé aussitôt à cette dernière position
                    self._mute_ok[o] = (int(d[0]), self._mute_centers(o))
        if MUTE_ORANGE and len(unexp) <= MUTE_MAX:      # beaucoup de muets d'un coup : c'est moi qui suis coupé
            for o in unexp:                             # (F02 : un drone loin du réseau voyait tous les autres muets)
                h, d0 = self._last_pos.get(o), drones.get(o)
                if h is None or d0 is None or o in self._mute_ok:
                    continue
                prev, p = h
                if not self._silenced_near(o, d0, p, drones, unexp):
                    continue                            # personne près de lui quand il s'est tu : sortie de portée
                self._mute_ok[o] = (int(d0[0]), self._mute_centers(o))
                self.log.append((t, "orange (muet)", (int(round(p[0])), int(round(p[1])))))
        self._mute_pts = [q for _, pts in self._mute_ok.values() for q in pts]

    def _silenced_near(self, o, d0, p, drones, unexp) -> bool:
        """Quand il s'est tu (pas d0[0] .. + MUTE_STALE), un drone qui parlait encore ensuite (moi avec la radio, ou un
        autre) était à moins de MUTE_NEAR_R de sa dernière position : il était donc à portée radio (250 px) de
        quelqu'un relié à l'essaim, son silence n'est pas une sortie de portée (MapKill04 g7 : un porteur loin des
        autres, vivant, pris pour muet 750 pas)."""
        t0, t1 = int(d0[0]), int(d0[0]) + MUTE_NEAR_T
        for tt, q, comm in self._my_hist:
            if t0 <= tt <= t1 and comm and math.hypot(q[0] - p[0], q[1] - p[1]) < MUTE_NEAR_R:
                return True
        for o2, hist in self._pos_hist.items():
            if o2 == o or o2 in unexp:
                continue
            last = drones.get(o2)
            if last is None or last[0] <= t1:
                continue                                # il doit avoir parlé après le silence
            if any(t0 - 10 <= tt <= t1 and math.hypot(q[0] - p[0], q[1] - p[1]) < MUTE_NEAR_R for tt, q in hist):
                return True
        return False

    def _mute_centers(self, o) -> list:
        """Centres des oranges d'un muet : sa dernière position annoncée et MUTE_AHEAD px devant (sens de marche)."""
        prev, p = self._last_pos[o]
        pts = [p]
        if prev is not None:
            u = np.subtract(p, prev)
            n = float(np.linalg.norm(u))
            if n > 3.0:
                pts.append((p[0] + MUTE_AHEAD * u[0] / n, p[1] + MUTE_AHEAD * u[1] / n))
        return pts

    def confirmed_points(self) -> list:
        """Ce que je publie comme épaves confirmées : chaque épave et les disques de sa capsule de glissade."""
        out = []
        for w in self.wrecks:
            if w.confirmed:
                out.append(w.pos)
                if w.cut is not None:
                    out += self._capsule(w.cut, w.pos)
        return out

    def _on_line(self, s, xy) -> bool:
        """L'épave est sur la lancée du drone qui s'est tu (coupure s : point, sens) : il glisse après sa mort."""
        dx, dy = xy[0] - s[0], xy[1] - s[1]
        a = dx * s[2] + dy * s[3]
        return -20.0 <= a <= SLIDE and abs(-dx * s[3] + dy * s[2]) < SLIDE_LAT

    def _mute_own(self, o, t) -> bool:
        """Un voisin que j'ai entendu se taire (mon soupçon), sans nouvelle relayée depuis MUTE_OWN pas."""
        s = self.suspects.get(o)
        return (self._comm and s is not None and t - s[4] >= MUTE_OWN
                and (self.news is None or self.news(o) <= s[4]))

    @staticmethod
    def _capsule(s, w) -> list:
        """Disques de la coupure à l'épave : le bord du premier passe au point de coupure, un tous les 30 px."""
        p, u = np.array(s[:2], float), np.array(s[2:4], float)
        L = float((np.asarray(w) - p) @ u)
        if L <= KILL_R - 10.0:
            return []
        xs = list(np.arange(KILL_R, max(L - 15.0, KILL_R + 1.0), 30.0))
        return [p + a * u for a in xs]

    def _watch(self, t, pos, carrying: bool = False) -> None:
        """Témoin : le plus proche (non porteur, parmi ceux que j'entends) d'une coupure que j'ai vue, ou d'une épave
        possible que je vois, reste à la regarder jusqu'à ce qu'elle soit confirmée (ou levée, ou WATCH_T pas)."""
        if carrying:
            self.watch = None
            return
        W = self.watch
        if W is not None:
            done = t - W["t0"] > WATCH_T
            if "s" in W:
                s = self.suspects.get(W["s"])
                done |= s is None or any(w.confirmed and self._on_line(s, w.pos) for w in self.wrecks)
            else:
                near = [w for w in self.wrecks if np.linalg.norm(w.pos - W["w"]) < 60.0 and not w.confirmed
                        and (w.orange or not V2)]          # V2 : l'orange levé (vu bouger : un témoin qui bat) libère
                done |= not near
                if near:                                    # elle a pu glisser encore un peu
                    W["w"] = min(near, key=lambda w: float(np.linalg.norm(w.pos - W["w"]))).pos.copy()
            if done:
                self.log.append((t, "témoin fin", W.get("s")))
                self.watch = None
            return
        for o, s in self.suspects.items():
            if s.t == t and self._nearest((s.x, s.y), t, pos, o):
                c = np.array(s.ahead(), float)              # de MON côté de la bulle, hors d'elle : derrière la coupure
                d = pos - c                                 # (WATCH_BACK) envoyait le témoin à travers la zone quand
                n = float(np.linalg.norm(d))                # il arrivait de l'autre côté (M02 g11 : D9 mort en témoin)
                p = c + d / n * (KILL_R + WATCH_BACK) if n > 1.0 else pos.copy()
                self.watch = dict(pt=p, t0=t, s=o, aim=c)
                self.log.append((t, "témoin", o))
                return
        if V2 and self.vie is not None:
            for w in self.wrecks:                           # orange que je vois : je reste pour le valider (seul, sans
                if (not w.confirmed and w.orange and w.glide and w.t_last == t   # radio : personne d'autre ne le
                    #                                    fera) ; seulement une glissade : l'immobilité seule ne va pas au rouge
                        and self._nearest(w.pos, t, pos, None)):
                    pt = self._hist[-1 - WATCH_V2_BACK] if len(self._hist) > WATCH_V2_BACK else pos
                    self.watch = dict(pt=np.array(pt, float), t0=t, w=w.pos.copy(), aim=w.pos.copy())
                    self.log.append((t, "témoin", None))
                    return
            return
        if self._mute and self._comm_fresh(t):
            for w in self.wrecks:
                if (not w.confirmed and w.t_last == t and w.had_comm and SEEN_MIN <= w.t_last - w.t_first < KILL_CONFIRM
                        and w.obs >= OBS_SEEN and not w.inside
                        and self._nearest(w.pos, t, pos, None)):
                    self.watch = dict(pt=pos.copy(), t0=t, w=w.pos.copy())
                    self.log.append((t, "témoin", None))
                    return

    def watch_spot(self, t):
        """Où le témoin se tient : à droite de la ligne vers ce qu'il regarde (comme au retour : le passage reste libre),
        en battant de WATCH_SIDE à WATCH_SIDE - WATCH_BEAT_D tous les WATCH_BEAT pas (vu rouler : pas pris pour mort)."""
        W = self.watch
        if W is None:
            return None
        p = np.asarray(W["pt"], float)
        u = np.asarray(W.get("aim", p), float) - p
        n = float(np.linalg.norm(u))
        if n < 1.0:
            return p
        u = u / n
        side = WATCH_SIDE - (WATCH_BEAT_D if ((t - W["t0"]) // WATCH_BEAT) % 2 else 0.0)
        return p + np.array((u[1], -u[0])) * side

    def _nearest(self, xy, t, pos, skip) -> bool:
        d = math.hypot(pos[0] - xy[0], pos[1] - xy[1])
        return not any(o != skip and t - n[0] < LEASE and not (len(n) > 4 and n[4])
                       and math.hypot(n[1][0] - xy[0], n[1][1] - xy[1]) < d
                       for o, n in self.neigh.items())

    def _has_confirmed_on(self, s) -> bool:
        """Une épave confirmée (locale ou reçue) explique déjà ce soupçon : plus besoin de le garder 600 pas."""
        if any(w.confirmed and self._on_line(s, w.pos) for w in self.wrecks):
            return True
        return self.remote is not None and any(self._on_line(s, p) for p in self.remote.wrecks())

    def _seen_alive(self, o, since) -> bool:
        """V2 : la piste associée à l'émetteur o (balise compatible) a une preuve de vie depuis `since`."""
        if not (V2 and self.vie is not None):
            return False
        return any(v.qui == o and v.t_proof > since for v in self.vie.state.values())

    def _resolved(self, s, t, o) -> bool:
        return self._why_resolved(s, t, o) is not None

    def _why_resolved(self, s, t, o):
        # « vu vivant » (_seen_alive : une piste marquée de son émetteur a une preuve de vie) ne lève plus un soupçon
        # (2026-12-20, F02 g11 : levé 6 pas après la mort, l'étiquette passée à un autre drone, le voisin meurt 30 pas
        # plus tard au même endroit). Sa radio (« nouvelle ») reste la preuve.
        for why, f in (("vu vivant", lambda: SEEN_ALIVE_LIFTS and self._seen_alive(o, s.t)), ("vieux", lambda: t - s.t > PROV_LIFE),
                       ("nouvelle", lambda: self.news is not None and self.news(o) > s.t),
                       ("vivant devant", lambda: self.alive_ahead(s, t)),
                       ("sans radio", lambda: self.nocom.heading_into((s.x, s.y), (s.ux, s.uy))),
                       ("corps passé", lambda: self._body_ahead(s)), ("confirmé", lambda: self._has_confirmed_on(s))):
            if f():
                return why
        return None

    def _body_ahead(self, s) -> bool:
        """Un corps de drone (vivant ensuite : une KillZone tue à l'entrée) est déjà passé au point devant le soupçon,
        à n'importe quel pas (since_t = 0) : là n'est pas une KillZone. Le muet lui-même n'y est pas arrivé avant de
        se taire (AHEAD > COV_BODY_R + sa marche entre deux envois de carte)."""
        return self.body_visited is not None and bool(self.body_visited(Suspect(*s).ahead(), 0))

    def _refresh_suspects(self, t) -> None:
        for o, s in list(self.suspects.items()):
            why = self._why_resolved(s, t, o)
            if why is not None:
                self.suspects.pop(o)                   # trop vieux, nouvelles relayées, preuve de vie, entrée ou déjà confirmé
                self.log.append((t, "soupçon levé", o))
                self.log.append((t, f"soupçon levé ({why})", o))
        live = dict(self.suspects)
        if self.remote is not None:                    # soupçons des autres : le plus récent par origine
            for lst in self.remote.suspects_rx.values():
                for o, *s in lst:
                    s = Suspect(*s)
                    if o != self.remote.me and o not in self.suspects and (o not in live or s.t > live[o].t):
                        live[o] = s
        for o, s in list(live.items()):
            if o in self.suspects:
                continue
            tl = self.neigh.get(o)
            if (tl is not None and tl[0] > s.t) or self._resolved(s, t, o):
                del live[o]                            # reçu, mais résolu (mêmes règles que les miens)
        self.live_suspects = live

    def _discs(self, t) -> None:
        """Rouge : épaves confirmées et leur capsule. Orange (prudence) : épave en alerte vue avec radio fraîche, ou
        drone immobile et muet vu sans radio HORS de la NoComZone connue ; soupçons en cours. Jamais d'orange pour une
        épave possible dans la NoComZone connue."""
        comm_fresh = self._comm_fresh(t)
        d, sh = [], []
        for w in self.wrecks:
            if w.confirmed:
                d.append((float(w.pos[0]), float(w.pos[1]), KILL_R, True))
                if w.cut is not None:
                    d += [(float(c[0]), float(c[1]), KILL_R, True) for c in self._capsule(w.cut, w.pos)]
                continue
            if V2 and self.vie is not None:
                if w.orange:                                # immobile sans glissade : disque plus petit (on ne
                    r = KILL_R if w.glide else ORANGE_STILL_R   # bouche pas un couloir pour un drone garé)
                    mine = [(float(w.pos[0]), float(w.pos[1]), r, False)]
                    if w.cut is not None:                   # glissade vue : la mort est au début du trait,
                        mine += [(float(c[0]), float(c[1]), KILL_R, False) for c in self._capsule(w.cut, w.pos)]
                    d += mine
                    if w.glide or w.obs >= ORANGE_SHARE_OBS:    # partagé : glissade, ou immobile assez longtemps
                        sh += [(x, y, r_, int(w.t_last), -1) for x, y, r_, _ in mine]   # (pas les oranges d'un pas)
                continue
            if w.inside:
                continue
            seen = w.t_last - w.t_first
            if ((comm_fresh and w.had_comm and w.alert and seen >= PRUD_MIN and w.obs >= PRUD_MIN)
                    or (seen >= NOCOM_PRUD and w.obs >= NOCOM_OBS_PRUD)):
                d.append((float(w.pos[0]), float(w.pos[1]), KILL_R, False))
        d += [(*s.ahead(), KILL_R, False) for s in self.live_suspects.values()]
        reds = [(x, y) for x, y, _, c in d if c] + (list(self.remote.wrecks()) if self.remote is not None else [])
        d += [(x, y, KILL_R, False) for x, y in self._mute_pts      # muet déjà expliqué par un rouge : rien
              if not any(math.hypot(x - a, y - b) < WRECK_CLUSTER for a, b in reds)]
        self.discs = d
        if SHARE_ORANGE:                                # oranges « muet » partagés aussi : seul le témoin, isolé avec le
            sh += [(x, y, KILL_R, int(t), int(o)) for o, (_, pts) in self._mute_ok.items()   # mort au moment du
                   for x, y in pts]                                                         # silence, peut les poser
        self.shared = sh if SHARE_ORANGE else []
