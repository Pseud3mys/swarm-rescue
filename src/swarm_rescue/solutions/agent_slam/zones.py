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
  - épave possible : une piste de drone immobile (déplacement moyen, `Wreck.moved`), suivie au sémantique.
Avec une radio (crochets à remplir par la couche com, inactifs sinon) :
  - heard(origine, t, pos, vel) : voisin entendu (balise) ;
  - missing(t) -> origines muettes : une épave possible qu'un drone muet a pu atteindre devient CONFIRMÉE ;
  - news(o) : pas de la dernière nouvelle relayée ; alive(x, y, r, depuis, r_sans_gps) : drone annoncé là ;
  - remote : World (gates(kind), suspects_rx, oranges_rx, wrecks(), wreck_discs(), deaths(), empties(), drones, me).

Fiche de chaque drone (vivant / soupçonné / mort, fleet.py) : `Zones.fleet`. Une épave confirmée porte le numéro du mort si
une seule coupure l'explique ; s'il reparle, le rouge tombe, chez moi et chez les autres. Les oranges des épaves vues sont
partagés comme les soupçons. Un orange expire après ORANGE_T pas ET une fois sa place vue vide par quelqu'un (`_look`).

Zones dans une NoComZone connue : AUCUN disque orange (un collègue qui saisit, attend ou freine n'est pas une épave) ;
le suivi continue en silence et ne passe au rouge qu'après NOCOM_CONFIRM pas, tous observés AVEC radio (NOCOM_OBS_CONFIRM).
Une épave n'est jamais effacée parce qu'elle est près d'une entrée sans radio (une KillZone peut border la NoComZone).

Nom des drones vus (`_name_tracks`) : un drone que j'entends ET que je vois est vivant, même si sa position annoncée est
fausse. Sa piste porte son numéro tant que je la suis ; sans nom, elle prend celui d'un voisin entendu à moins de NAME_R
que je ne vois pas ailleurs. Une piste nommée ne devient ni orange ni rouge. Un rouge déjà posé, lui, reste (décision
d'Alexandre, 2026-12-25). Avant (F01 graine 3) : 39 px d'erreur de position chez un porteur, deux drones qui se voyaient et
s'entendaient se sont mis au rouge l'un l'autre, et le passage est resté interdit.

Seuils, en pas d'immobilité (« radio » = celle du drone qui REGARDE) :
    situation                                                                     orange   rouge
    radio, un voisin vient de se taire (bulle orange aussitôt devant la coupure)  3        10
    radio, sans coupure entendue, un muet annoncé en dernier près de là           3        40
    radio, aucun muet entendu pour la dernière fois près de là (SLIDE)            3        120
    radio, drone immobile et muet, sans rien d'autre                              20       non
    radio, épave possible DANS la NoComZone connue                                jamais   120
    sans radio, partout                                                           jamais   jamais
    radio, le drone vu est reconnu comme un voisin que j'entends                  jamais   jamais
RETIRÉ le 2026-12-25 (décision d'Alexandre) : rouge à 120 pas posé par un observateur SANS radio. Il ne se fiait qu'à
l'immobilité, et un bouchon rend des vivants immobiles : 18 rouges sur des vivants, aucun sur un mort, en 89 parties
enregistrées. Les pas vus sans radio ne comptent pas non plus dans les 120 une fois la radio revenue (`Wreck.obs_comm`).
RETIRÉ le 2026-12-24 (décision d'Alexandre) : orange à 20 pas « sans radio, HORS NoComZone connue ». Pour le remettre :
enlever `self._comm and` dans `_discs` (NOCOM_PRUD = 20 pas, dont NOCOM_OBS_PRUD = 14 réellement observés).
Observateur SANS radio : rien ne distingue vite un mort d'un vivant arrêté, donc aucun orange (il tombait aussi sur des
vivants et pouvait bloquer des drones). Restent les zones apprises avant la coupure. Coût : une KillZone encore
inconnue, vue seulement sans radio, n'est pas évitée. À revoir selon la réponse des organisateurs (une zone mortelle peut-elle toucher une zone sans radio ? docs/BUGS_OUVERTS.md).

Zone confirmée : disque interdit (route) ; provisoire : interdit aussi tant qu'il dure (prudence).
Taille du disque d'une épave : KILL_R si une coupure entendue dit où il est mort (la capsule va de là à l'épave), sinon
BLIND_R, dans tout ce que la goutte (diffuse.py) atteint sans passer par un mur ni par où un vivant est passé. Avant (G01
graine 2, 2026-12-26) : mort sans témoin, épave à 109 px du bord, disque de 90 px : deux drones de plus sont morts au bord.
Le bord de la zone interdite arrête aussi le drone que d'autres poussent, comme un mur (base.Navigator._guard_zone).

    z = Zones(semantic) ; z.step(t, pos, comm_ok, gps_ok, drone_tracks, carrying) ; z.discs -> [(x, y, r, confirmé)]
"""
from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, field
from typing import NamedTuple, Optional

import numpy as np

from .fleet import Fleet
from .semantic_comm import ZCELL

KILL_R = 90.0           # px : disque autour d'une épave / devant un soupçon (swarm : 75 ; un peu plus large)
BLIND_R = 135.0         # px : disque d'une épave que personne n'a entendue mourir. Le bord de la zone passe là où il est mort,
                        # mais on ne voit que là où il s'est arrêté : il glisse de 134 px au plus (151 parties enregistrées)
AHEAD = 50.0            # px : soupçon, centre du disque devant son dernier point
# --- épaves
MATCH_R = 30.0          # px : une piste de drone à moins de ça d'une épave possible est la même
STILL_R = 25.0          # px : ... et elle est restée immobile si elle n'a pas bougé de plus (hystérésis < MATCH_R)
STILL_R_V2 = 12.0       # px : suivi drones v2 (Kalman) : dérive max d'une vraie épave (saut p90 = 2,1 px)
STILL_V = 2.5           # px/pas : suivi drones v2 (n >= 5) : au-delà, un arrêt ne COMMENCE pas à être compté ; ensuite seul
                        # le déplacement le rompt. Pas plus bas : en approchant d'une épave, sa vitesse estimée monte à
                        # 1,2 à 2,5 par bruit ; à 0,65 le compte repartait de 1 pendant 20 à 35 pas (MapKill01)
DRIFT_N = 6             # pas observés par moyenne de position (bruit de position divisé par deux environ)
DRIFT_ROLL = 4.0        # px : deux moyennes qui se suivent plus écartées que ça : il roule (0,65 px/pas)
DRIFT_START = 6         # pas observés : arrêt établi ; avant, la vitesse estimée suffit encore à le rompre
SEEN_GAP = 20           # pas : perdue de vue plus longtemps, l'immobilité recommence à zéro (un drone vivant a pu
                        # partir et un autre, ou lui, revenir là : sinon « vu immobile » comptait toute l'absence)
SEEN_MIN = 10           # pas : épave possible vue au moins ça : confirmable par une bulle de soupçon
OBS_SEEN = 6            # pas réellement observés immobile avant confirmation dans une bulle de soupçon
OBS_KILL = 15           # pas réellement observés immobile avant confirmation sans soupçon (zone comm)
KILL_CONFIRM = 40       # pas d'immobilité avant confirmation sans soupçon (zone comm)
PRUD_MIN = 3            # pas : épave possible en alerte (soupçon / muet) : disque de prudence aussitôt
NOCOM_PRUD = 20         # pas : immobile, muet, sans alerte, HORS NoComZone connue, MA radio active : prudence
NOCOM_OBS_PRUD = 14     # pas réellement observés pour cette prudence
NOCOM_PRUD_LIFE = 45    # pas : mémoire courte hors vue d'une épave possible sans alerte
NOCOM_CONFIRM = 120     # pas : MA radio active, mais épave en NoComZone ou radio pas encore fraîche : confirmée au seul
                        # capteur, filtre lent (était 400). Marge faible : un vivant coincé plus longtemps passe au rouge
NOCOM_OBS_CONFIRM = 120 # pas réellement observés immobile, avec radio, avant ce rouge (était 160)
ORANGE_T = 300          # pas : un orange non confirmé expire après ça, SI sa place a été vue vide depuis. Le temps seul ne
                        # suffit pas : sur F02 (24/12, graines 2 et 3), l'orange est tombé à 600 pas sans que personne
                        # ait regardé, et quatre drones sont morts ensuite au même endroit
LOOK_EVERY = 5          # pas entre deux regards sur les places orange
LOOK_STEP = 10.0        # px : maille des points à voir vides. Un rayon visant à 14 px du centre d'un drone passe à côté ; à
                        # maille 10, un point est toujours à moins de 7 px du centre (mesure : docs/BUGS_OUVERTS.md)
LOOK_FROM = 100         # pas après une coupure : avant, l'épave peut encore glisser dans une place déjà vue vide
LOOK_R = 30.0           # px : autour d'un orange posé sur une épave vue, rayon à voir vide
LOOK_LAT = 40.0         # px : demi-largeur regardée de chaque côté de la ligne de glissade
SAME_PLACE = 25.0       # px : un « vu vide » vaut pour l'orange posé à moins de ça
COMM_GRACE = 25         # pas après retour radio avant de se fier aux silences globaux (world.drones se rafraîchit)
# --- soupçons
LEASE = 4               # pas : un voisin entendu il y a moins que ça parle encore (balise chaque pas à portée ;
                        # à moins de NEAR_HEARD il ne sort pas de portée si vite : 4 pas de silence = coupure)
SILENCE_MAX = 30        # pas : un silence est encore jugé jusque-là (une fois par silence), si MA radio a tenu depuis
NEAR_HEARD = 200.0      # px : distance au voisin quand je l'ai entendu, en deçà un silence est une coupure
ALIVE_R = 35.0          # px : balise récente à moins de ça d'un drone immobile vu : c'est lui, vivant
ALIVE_NOGPS_R = 95.0    # px : preuve de vie élargie quand moi ou le voisin sommes sans GPS (dérive SLAM)
NAME_R = 95.0           # px : un drone vu et un voisin entendu plus loin l'un de l'autre ne sont jamais le même (l'erreur de
                        # position la plus forte mesurée avec GPS est 49 px ; vus de deux drones, les écarts s'ajoutent)
NAME_DV = 3.0           # px/pas : au-delà de ALIVE_R, il faut aussi une vitesse vue proche de la vitesse annoncée
NAME_SWAP = 20.0        # px : une autre piste plus proche d'autant de sa balise prend le nom (deux pistes échangées)
NAME_GAP = 10           # pas : piste pas revue depuis : le nom est oublié
SLIDE = 260.0           # px : un drone tué glisse sur sa lancée : épave cherchée de la coupure jusque-là devant elle
SLIDE_LAT = 60.0        # px : ... à moins de ça de sa ligne de marche
MUTE_OWN = 30           # pas : un voisin que J'AI entendu se taire, sans nouvelle relayée depuis : muet (sans attendre STALE)
# --- NoComZone connue
NOCOM_BACK = 35.0       # px : le lobe commence ça avant le passage (dernière position avec radio)
NOCOM_DEPTH = 240.0     # px : profondeur du lobe derrière une entrée sans radio connue (dans son axe)
NOCOM_LAT = 80.0        # px : demi-largeur du lobe (ne pas avaler un couloir ou une zone mortelle voisine)
ZCELL_R = 30.0          # px : une cellule couvre jusque-là autour de son centre (M02 : KillZone à 20 px du bord)
MERGE = 30.0            # px : deux passages plus proches, tournés pareil = le même
HEAD_LOOK = 75.0        # px : lancée regardée par heading_into (DRONE_EVERY pas x vitesse de croisière)
# --- témoin
WATCH_BACK = 60.0       # px : le témoin attend derrière la coupure (hors de la bulle), face à elle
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


@dataclass(eq=False)                   # comparée par identité : `pos` est un tableau, `list.remove` planterait sur ==
class Wreck:
    """Épave possible (physique : jamais une capsule de glissade)."""
    pos: np.ndarray
    t_first: int                        # premier pas vu immobile ici
    t_last: int                         # dernier pas vu
    obs: int = 1                        # pas réellement observés immobile
    obs_comm: int = 0                   # ... dont pas observés avec MA radio active : les seuls qui comptent au rouge lent
    had_comm: bool = False              # vue au moins une fois avec une radio fraîche
    confirmed: bool = False
    alert: bool = False                 # un soupçon ou un muet inexpliqué l'explique
    inside: bool = False                # dans la NoComZone connue (régime lent, pas d'orange)
    cut: Optional[tuple] = None         # coupure (x, y, ux, uy) qui l'a confirmée : capsule de glissade
    blind: bool = False                 # aucune coupure entendue ne dit où il est mort : disque BLIND_R
    slow: bool = False                  # aucun muet n'a été annoncé près de là : rouge au seuil lent
    proof: Optional[tuple] = None       # (origine, x, y) : assez vue immobile dans la bulle de ce muet ; vaut encore
                                        # hors de vue, le temps que son silence atteigne MUTE_OWN
    who: Optional[int] = None           # numéro du mort, si une seule coupure entendue l'explique (fleet.py)
    t_dead: int = -1                    # pas de cette coupure : s'il reparle après, l'épave n'est pas la sienne
    seen: deque = field(default_factory=lambda: deque(maxlen=2 * DRIFT_N))   # dernières positions vues (x, y)

    @property
    def radius(self) -> float:
        return BLIND_R if self.blind else KILL_R

    def restart(self, pos, t, had_comm, comm) -> None:
        """L'arrêt recommence ici : le drone a bougé, a donné signe de vie, ou est resté trop longtemps hors de vue."""
        self.t_first, self.pos, self.obs, self.had_comm, self.alert = t, pos.copy(), 1, had_comm, False
        self.obs_comm = int(comm)
        self.seen.clear()
        self.seen.append((float(pos[0]), float(pos[1])))

    def moved(self, still_r) -> bool:
        """Déplacement réel, sur des moyennes de DRIFT_N positions : loin du début de l'arrêt, ou en train de rouler."""
        p = list(self.seen)
        n = min(len(p), DRIFT_N)
        ax, ay = sum(q[0] for q in p[-n:]) / n, sum(q[1] for q in p[-n:]) / n
        if math.hypot(ax - self.pos[0], ay - self.pos[1]) > still_r:
            return True
        if len(p) < 2 * DRIFT_N:
            return False
        bx, by = sum(q[0] for q in p[:DRIFT_N]) / DRIFT_N, sum(q[1] for q in p[:DRIFT_N]) / DRIFT_N
        return math.hypot(ax - bx, ay - by) > DRIFT_ROLL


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
        self._names: dict = {}                         # piste de drone -> (numéro du voisin entendu, dernier pas vue)
        self.missing = None                            # crochet radio : t -> [origines muettes] ; None sans radio
        self.news = None                               # crochet : origine -> pas de sa dernière nouvelle (relayée)
        self.alive = None                              # crochet : (x, y, r, depuis, r_sans_gps) -> un drone annoncé là
        self.remote = None                             # crochet : World (gates(kind), suspects_rx, me) ; None sans partage
        self.body_visited = None                       # crochet : (xy, since_t) -> un corps de drone est passé là (COV_BODY)
        self.live_suspects: dict = {}                  # origine -> Suspect : les miens + reçus non levés
        self.fleet = Fleet(self)                       # fiche de chaque drone : vivant / soupçonné / mort
        self.see = None                                # crochet : points -> masque « je le vois libre » (lidar de ce pas)
        self.walls = None                              # crochet : points -> masque « mur » (carte)
        self.empties: list = []                        # [(pas, x, y)] places orange que j'ai vues vides (partagées)
        self._looked: dict = {}                        # orange (x, y, pas) -> points de sa place déjà vus vides
        self.log: list = []                            # (t, quoi, détail)
        self.discs: list = []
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
        if t % LOOK_EVERY == 0:
            self._look(t)
        self._refresh_suspects(t)
        self._name_tracks(t, drone_tracks)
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
            d_proj = math.hypot(p[0] + (t - tl) * v[0] - pos[0], p[1] + (t - tl) * v[1] - pos[1])
            if sp > 0.3 and (d < NEAR_HEARD or (d < 235.0 and d_proj < 225.0)) and not self.nocom.heading_into(p, v):
                self.suspects[o] = Suspect(float(p[0]), float(p[1]), float(v[0] / sp), float(v[1] / sp), int(t))
                self.log.append((t, "soupçon", o))

    # ------------------------------------------------------------------ nom des drones vus
    @staticmethod
    def _track_key(q):
        i = getattr(q, "id", None)
        return i if i is not None else id(q)

    def _name_tracks(self, t, drone_tracks) -> None:
        """Numéro de chaque drone que je vois, parmi les voisins que j'entends ce pas-ci (un voisin, une piste)."""
        self._names = {k: v for k, v in self._names.items() if t - v[1] <= NAME_GAP}
        if not self._comm:
            return
        heard = {o: n for o, n in self.neigh.items() if t - n[0] < LEASE}
        seen = {self._track_key(q): q for q in drone_tracks if not q.lost and t - getattr(q, "t_sem", q.t) <= 2}
        gap = {(k, o): math.hypot(q.pos[0] - n[1][0], q.pos[1] - n[1][1]) for k, q in seen.items() for o, n in heard.items()}
        used = set()
        for k in sorted(seen, key=lambda k: gap.get((k, self._names.get(k, (None,))[0]), math.inf)):
            o = self._names.get(k, (None,))[0]
            if (k, o) not in gap:
                continue                               # sans nom, ou son voisin s'est tu : le nom reste, mais ne prouve rien
            free = [gap[j, o] for j in seen if j != k and j not in self._names]
            if o in used or gap[k, o] >= NAME_R or min(free, default=math.inf) < gap[k, o] - NAME_SWAP:
                del self._names[k]
                continue
            self._names[k] = (o, t)
            used.add(o)
        for (k, o), d in sorted(gap.items(), key=lambda e: e[1]):
            if d >= NAME_R:
                break
            if k in self._names or o in used:
                continue
            v, w = getattr(seen[k], "vel", None), heard[o][2]
            if d >= ALIVE_R and v is not None and math.hypot(v[0] - w[0], v[1] - w[1]) > NAME_DV:
                continue
            self._names[k] = (o, t)
            used.add(o)

    def _name_of(self, q, t):
        """Numéro du voisin que j'entends ce pas-ci et que je reconnais dans cette piste, sinon None."""
        o, last = self._names.get(self._track_key(q), (None, -1))
        return o if o is not None and last == t else None

    # ------------------------------------------------------------------ épaves
    def _comm_fresh(self, t) -> bool:
        """Radio active et assez fraîche après une sortie de zone sans radio pour que world.drones soit à jour."""
        return self._comm and (t - self._comm_up_t >= COMM_GRACE)

    def _cut_known(self, xy) -> bool:
        """Un autre a confirmé cette même épave en sachant où le drone est mort."""
        return self.remote is not None and any(r <= KILL_R and math.hypot(x - xy[0], y - xy[1]) < MATCH_R
                                               for x, y, r in self.remote.wreck_discs())

    def _mute_explained(self, o, d) -> bool:
        """Le muet o est entré dans la NoComZone connue (sa dernière position relayée, ou sa lancée)."""
        xy = (d[1], d[2])
        n = self.neigh.get(o)
        if n is not None and n[0] >= d[0] - 10 and float(np.linalg.norm(n[2])) > 0.3:
            return self.nocom.heading_into(xy, n[2])
        return self.nocom.heading_into(xy, None)      # sans sens : la marge couvre DRONE_EVERY pas de marche

    def _dead_known(self, d) -> bool:
        """Ce muet est mort dans une zone déjà connue : une épave confirmée (la mienne ou reçue) est à portée de
        glissade de sa dernière position. Jugé drone par drone, jamais en comptant les muets et les épaves."""
        pts = [w.pos for w in self.wrecks if w.confirmed]
        if self.remote is not None:
            pts += self.remote.wrecks()
        return any(math.hypot(d[1] - p[0], d[2] - p[1]) < SLIDE for p in pts)

    def _unexplained_mute(self, mute, at=None, t_seen=None) -> list:
        """Drones muets non expliqués par la NoComZone connue ni par une épave déjà confirmée près de leur dernière
        position, et (si `at`/`t_seen` sont fournis) qui ont physiquement pu atteindre l'épave avant `t_seen`.
        Leur nombre ne compte pas : isolé, je n'ai de nouvelle de personne, mais un drone arrêté que je VOIS à portée
        radio sans l'entendre reste suspect (F02, 2026-12-24 : sept morts sans alerte à cause d'un maximum de 2)."""
        if not mute:
            return []
        unexp = []
        drones = self.remote.drones if self.remote is not None else {}
        for o in mute:
            d = drones.get(o)
            if d is not None:
                if self._mute_explained(o, d):
                    continue                           # entré dans la zone sans radio connue : vivant là-bas
                if at is None and self._dead_known(d):
                    continue                           # mort, et sa zone est déjà rouge
                if at is not None and t_seen is not None:
                    if d[0] > t_seen + 5:
                        continue                       # encore entendu vivant après l'apparition de cette épave
                    if math.hypot(d[1] - at[0], d[2] - at[1]) > max(0, t_seen - d[0]) * 7.5 + 140.0:
                        continue                       # trop loin lors de sa dernière balise pour être arrivé là
            unexp.append(o)
        return unexp

    def _wrecks(self, t, drone_tracks) -> None:
        """Épave : une piste de drone que personne n'annonce (pas un drone qui parle là) et qui reste à sa place.
        L'observation se cumule d'un passage à l'autre (premier/dernier pas + nombre de pas réellement observés).
        Confirmée en zone radio :
          - dans une bulle de soupçon : si CE drone suspect lui-même est muet (_mute_own ou dans missing) ;
          - sans soupçon : seulement s'il reste un muet inexpliqué pouvant avoir atteint cette place ; seuil lent si
            aucun n'a été annoncé pour la dernière fois à moins de SLIDE de là.
        Dans la NoComZone connue, ou radio pas encore fraîche : rouge après NOCOM_CONFIRM / NOCOM_OBS_CONFIRM pas
        effectivement observés avec radio, sans orange avant. Sans radio, je ne confirme jamais rien."""
        comm_fresh = self._comm_fresh(t)
        for q in drone_tracks:
            if q.lost or t - getattr(q, "t_sem", q.t) > 2:     # vue par le sémantique : un drone (un amas recalé au
                continue                                       # lidar seul n'en est pas la preuve)
            v2 = getattr(q, "Pk", None) is not None and getattr(q, "n", 0) >= 5
            fast = v2 and math.hypot(float(q.vel[0]), float(q.vel[1])) > STILL_V
            w = min(self.wrecks, key=lambda w: math.hypot(w.pos[0] - q.pos[0], w.pos[1] - q.pos[1]), default=None)
            if w is None or math.hypot(w.pos[0] - q.pos[0], w.pos[1] - q.pos[1]) >= MATCH_R:
                if not fast:
                    w = Wreck(q.pos.copy(), t, t, 1, int(self._comm), comm_fresh)
                    w.seen.append((float(q.pos[0]), float(q.pos[1])))
                    self.wrecks.append(w)
                continue
            if w.confirmed:
                continue                               # confirmée : rien ne la lève
            name = self._name_of(q, t)
            if w.proof is not None and math.hypot(q.pos[0] - w.proof[1], q.pos[1] - w.proof[2]) > STILL_R:
                w.proof = None                         # il est reparti : vivant
            if w.t_last != t:
                w.seen.append((float(q.pos[0]), float(q.pos[1])))
            if v2:                                     # déplacement moyen ; la vitesse seulement avant l'arrêt établi
                moved = w.moved(STILL_R_V2) or (fast and w.obs < DRIFT_START)
            else:
                moved = math.hypot(w.pos[0] - q.pos[0], w.pos[1] - q.pos[1]) > STILL_R
            if moved or t - w.t_last > SEEN_GAP or name is not None or (self._comm and self.alive_at(q.pos, t)):
                w.restart(q.pos, t, comm_fresh, self._comm)
            else:
                if w.t_last != t:
                    w.obs += 1
                    w.obs_comm += self._comm
                if comm_fresh:
                    w.had_comm = True
            w.t_last = t
        for w in [w for w in self.wrecks if w.confirmed and w.who is not None]:
            if self.fleet.last_alive(w.who) > w.t_dead:
                self.wrecks.remove(w)                  # le « mort » reparle : ce n'était pas une épave
                self.log.append((t, "rouge levé", w.who))
        keep = []
        raw_mute = self.missing(t) if (self.missing is not None and comm_fresh) else []
        mute_set = set(raw_mute)
        unexp = self._unexplained_mute(raw_mute)
        self._mute = bool(unexp)
        sus = list(self.live_suspects.items())
        for w in self.wrecks:
            if not w.confirmed:
                if self._comm and self.alive_at(w.pos, t):
                    w.proof = None
                    continue                           # un drone vivant émet de là : pas une épave
                seen, obs = w.t_last - w.t_first, w.obs
                w.inside = self.nocom.contains(w.pos, strict=True)
                inb = [(o, s) for o, s in sus if self._on_line(s, w.pos)]
                who = self._unexplained_mute(raw_mute, at=w.pos, t_seen=w.t_first)
                reach = bool(who)
                w.alert = bool(inb) or reach
                w.blind = not inb and not self._cut_known(w.pos)
                last = self.remote.drones if self.remote is not None else {}
                w.slow = not any(o not in last or math.hypot(last[o][1] - w.pos[0], last[o][2] - w.pos[1]) < SLIDE
                                 for o in who)
                if comm_fresh and not w.inside and t == w.t_last and seen >= SEEN_MIN and obs >= OBS_SEEN:
                    o = next((o for o, s in inb if o in self.suspects), None)
                    if o is not None:
                        w.proof = (o, float(w.pos[0]), float(w.pos[1]))
                if w.had_comm and w.alert:
                    if seen >= SEEN_MIN and obs >= OBS_SEEN:       # vraie épave possible : le temps seul ne la lève pas
                        life = ORANGE_T if self.seen_empty(w.pos, w.t_last) else math.inf
                    else:
                        life = 10
                else:
                    life = NOCOM_PRUD_LIFE if (seen >= NOCOM_PRUD and obs >= NOCOM_OBS_PRUD) else 10
                if t - w.t_last > life:
                    continue
                if w.inside or not w.had_comm or not comm_fresh:
                    # dans la zone sans radio connue ou radio pas encore fraîche : seulement une longue immobilité réelle,
                    # vue avec radio. Sans radio, un vivant arrêté (bouchon) ressemble à un mort : jamais de rouge
                    ok = (self._comm and (t - w.t_last == 0) and seen >= NOCOM_CONFIRM
                          and w.obs_comm >= NOCOM_OBS_CONFIRM)
                else:
                    kill, need = (NOCOM_CONFIRM, NOCOM_OBS_CONFIRM) if w.slow else (KILL_CONFIRM, OBS_KILL)
                    ok = (
                        (w.proof is not None and self._mute_own(w.proof[0], t))
                        or ((t - w.t_last <= 3) and seen >= SEEN_MIN and obs >= OBS_SEEN
                         and any(self._mute_own(o, t) or o in mute_set for o, _ in inb))
                        or ((t - w.t_last == 0) and reach and seen >= kill and obs >= need)
                    )
                if ok:
                    w.confirmed = True                 # il manque quelqu'un : épave confirmée
                    if inb:                            # zone rouge de la coupure jusqu'à l'épave (elle commence là
                        w.cut = tuple(float(v) for v in inb[0][1][:4])   # où il s'est tu) : capsule, dans _discs
                        if len(inb) == 1:              # un seul muet possible : c'est lui. Sinon épave sans numéro
                            w.who, w.t_dead = inb[0][0], int(inb[0][1].t)
                    self.log.append((t, "épave confirmée", tuple(np.round(w.pos).astype(int))))
            keep.append(w)
        self.wrecks = keep

    def confirmed_facts(self) -> list:
        """Ce que je publie comme épaves confirmées : (x, y, numéro du mort ou None, pas de sa coupure, rayon), pour
        chaque épave et les disques de sa capsule de glissade."""
        return [(float(p[0]), float(p[1]), w.who, w.t_dead, w.radius) for w in self.wrecks if w.confirmed
                for p in [w.pos] + (self._capsule(w.cut, w.pos) if w.cut is not None else [])]

    def confirmed_points(self) -> list:
        return [np.array(f[:2]) for f in self.confirmed_facts()]

    # ------------------------------------------------------------------ orange : partage et expiration
    @staticmethod
    def _is_orange(w) -> bool:
        """Épave possible vue avec radio : en alerte, ou immobile et muette assez longtemps hors NoComZone connue."""
        seen = w.t_last - w.t_first
        return (not w.confirmed and not w.inside and w.had_comm
                and ((w.alert and seen >= PRUD_MIN and w.obs >= PRUD_MIN)
                     or (seen >= NOCOM_PRUD and w.obs >= NOCOM_OBS_PRUD)))

    def oranges(self) -> list:
        """Mes oranges d'épaves vues, partagés (World) : [(x, y, pas où je l'ai vue arrêtée, rayon)]. Les soupçons
        ont leur propre canal."""
        return [(float(w.pos[0]), float(w.pos[1]), int(w.t_first), w.radius) for w in self.wrecks if self._is_orange(w)]

    def _heard_oranges(self, t) -> list:
        """Oranges d'épaves vues par les autres, non levés : même règle que les miens."""
        if self.remote is None:
            return []
        return [(x, y, t0, r) for lst in self.remote.oranges_rx.values() for x, y, t0, r in lst
                if not (self.nocom.contains((x, y), strict=True) or (self._comm and self.alive_at((x, y), t))
                        or (t - t0 > ORANGE_T and self.seen_empty((x, y), t0)))]

    def seen_empty(self, xy, since) -> bool:
        """Quelqu'un (moi ou un autre) a vu vide, après le pas `since`, toute la place de l'orange posé en xy."""
        facts = self.empties + (self.remote.empties() if self.remote is not None else [])
        return any(t > since and math.hypot(x - xy[0], y - xy[1]) < SAME_PLACE for t, x, y in facts)

    def _strip(self, s) -> list:
        """Points où peut être l'épave du suspect `s` : sa ligne de glissade jusqu'au premier mur, et ses côtés."""
        A = np.arange(0.0, SLIDE + 1.0, LOOK_STEP)
        B = np.arange(-LOOK_LAT, LOOK_LAT + 1.0, LOOK_STEP)
        p, u, n = np.array((s.x, s.y)), np.array((s.ux, s.uy)), np.array((-s.uy, s.ux))
        P = p + A[:, None, None] * u + B[None, :, None] * n
        wall = np.asarray(self.walls(P.reshape(-1, 2)), bool).reshape(len(A), len(B)) if self.walls is not None \
            else np.zeros((len(A), len(B)), bool)
        mid = len(B) // 2
        out = []
        for i in range(len(A)):
            if wall[i, mid]:
                break
            for side in (range(mid, len(B)), range(mid - 1, -1, -1)):
                for j in side:
                    if wall[i, j]:
                        break
                    out.append(((i, j), P[i, j]))
        return out

    def _disc(self, xy) -> list:
        """Points à voir vides autour d'un orange posé sur une épave vue, hors murs."""
        A = np.arange(-LOOK_R, LOOK_R + 1.0, LOOK_STEP)
        ij = [(i, j) for i in range(len(A)) for j in range(len(A)) if math.hypot(A[i], A[j]) <= LOOK_R]
        P = np.array([(xy[0] + A[i], xy[1] + A[j]) for i, j in ij])
        wall = np.asarray(self.walls(P), bool) if self.walls is not None else np.zeros(len(P), bool)
        return [(k, p) for k, p, w in zip(ij, P, wall) if not w]

    def _look(self, t) -> None:
        """Places orange dans mon champ : les points que mon lidar traverse sont vides (une épave l'arrêterait). Quand
        toute la place a été vue vide, en une ou plusieurs fois, c'est un fait daté, partagé (`empties`)."""
        if self.see is None:
            return
        places = {(s.x, s.y, s.t + LOOK_FROM): s for s in self.live_suspects.values()}
        places.update({(float(w.pos[0]), float(w.pos[1]), w.t_last): None for w in self.wrecks if self._is_orange(w)})
        places.update({o: None for o in self._heard_oranges(t)})
        self._looked = {k: v for k, v in self._looked.items() if k in places}
        for k, s in places.items():
            if t <= k[2] or self.seen_empty(k[:2], k[2]):
                continue
            pts = self._strip(s) if s is not None else self._disc(k[:2])
            if not pts:
                continue
            got = self._looked.setdefault(k, set())
            free = self.see(np.array([p for _, p in pts]))
            got.update(i for (i, _), ok in zip(pts, free) if ok)
            if all(i in got for i, _ in pts):
                self.empties.append((int(t), k[0], k[1]))
                self.log.append((t, "orange vu vide", (round(k[0]), round(k[1]))))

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
                done |= not any(np.linalg.norm(w.pos - W["w"]) < 30.0 and not w.confirmed for w in self.wrecks)
            if done:
                self.log.append((t, "témoin fin", W.get("s")))
                self.watch = None
            return
        for o, s in self.suspects.items():
            if s.t == t and self._nearest((s.x, s.y), t, pos, o):
                # J'arrive du même côté que lui : derrière la coupure, face à elle (il est passé par là : la vue est libre,
                # par exemple dans l'axe d'une porte). Sinon de MON côté de la bulle, hors d'elle : derrière la coupure
                # enverrait le témoin à travers la zone (M02 g11 : D9 mort en témoin).
                c = np.array(s.ahead(), float)
                d = pos - c
                n = float(np.linalg.norm(d))
                if (pos[0] - s.x) * s.ux + (pos[1] - s.y) * s.uy < 0.0:
                    p = np.array((s.x - WATCH_BACK * s.ux, s.y - WATCH_BACK * s.uy))
                else:
                    p = c + d / n * (KILL_R + WATCH_BACK) if n > 1.0 else pos.copy()
                self.watch = dict(pt=p, t0=t, s=o)
                self.log.append((t, "témoin", o))
                return
        if self._mute and self._comm_fresh(t):
            for w in self.wrecks:
                if (not w.confirmed and w.t_last == t and w.had_comm and SEEN_MIN <= w.t_last - w.t_first < (NOCOM_CONFIRM if w.slow else KILL_CONFIRM)
                        and w.obs >= OBS_SEEN and not w.inside
                        and self._nearest(w.pos, t, pos, None)):
                    self.watch = dict(pt=pos.copy(), t0=t, w=w.pos.copy())
                    self.log.append((t, "témoin", None))
                    return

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

    def _resolved(self, s, t, o) -> bool:
        """Des preuves, ou ORANGE_T pas ET sa place vue vide : le temps seul n'en est pas une. Les soupçons tombaient
        après 600 pas, et l'essaim retournait mourir au même endroit (F02, 2026-12-24)."""
        return ((self.news is not None and self.news(o) > s.t)
                or self.alive_ahead(s, t) or self.nocom.heading_into((s.x, s.y), (s.ux, s.uy))
                or self._body_ahead(s) or self._has_confirmed_on(s)
                or (t - s.t > ORANGE_T and self.seen_empty((s.x, s.y), s.t + LOOK_FROM)))

    def _body_ahead(self, s) -> bool:
        """Un corps de drone (vivant ensuite : une KillZone tue à l'entrée) est déjà passé au point devant le soupçon,
        à n'importe quel pas (since_t = 0) : là n'est pas une KillZone. Le muet lui-même n'y est pas arrivé avant de
        se taire (AHEAD > COV_BODY_R + sa marche entre deux envois de carte)."""
        return self.body_visited is not None and bool(self.body_visited(Suspect(*s).ahead(), 0))

    def _refresh_suspects(self, t) -> None:
        for o, s in list(self.suspects.items()):
            if self._resolved(s, t, o):
                self.suspects.pop(o)                   # nouvelles relayées, preuve de vie, entrée ou déjà confirmé
                self.log.append((t, "soupçon levé", o))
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
        drone immobile et muet vu avec radio HORS de la NoComZone connue ; soupçons en cours. Jamais d'orange pour une
        épave possible dans la NoComZone connue, ni quand JE suis sans radio (les soupçons déjà reçus restent)."""
        comm_fresh = self._comm_fresh(t)
        d = []
        for w in self.wrecks:
            if w.confirmed:
                d.append((float(w.pos[0]), float(w.pos[1]), w.radius, True))
                if w.cut is not None:
                    d += [(float(c[0]), float(c[1]), KILL_R, True) for c in self._capsule(w.cut, w.pos)]
                continue
            if w.inside:
                continue
            seen = w.t_last - w.t_first
            if ((comm_fresh and w.had_comm and w.alert and seen >= PRUD_MIN and w.obs >= PRUD_MIN)
                    or (self._comm and seen >= NOCOM_PRUD and w.obs >= NOCOM_OBS_PRUD)):   # sans radio : jamais
                d.append((float(w.pos[0]), float(w.pos[1]), w.radius, False))
        d += [(*s.ahead(), KILL_R, False) for s in self.live_suspects.values()]
        d += [(x, y, r, False) for x, y, _, r in self._heard_oranges(t)]
        self.discs = d
