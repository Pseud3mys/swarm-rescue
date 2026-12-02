"""Format des données partagées entre drones (le "contrat").

Règles de conception (à ne pas casser) :
  1. Chaque donnée a UN SEUL propriétaire (`origin` = identifiant du drone qui l'a produite)
     et une révision croissante (`rev` / `seq`). Fusion = "la révision la plus haute gagne".
     => la fusion est commutative, associative et idempotente : ordre, doublons et
        pertes de messages n'ont aucune importance (c'est un CRDT par propriétaire).
  2. Un drone ne modifie JAMAIS une donnée dont il n'est pas propriétaire : il la relaie.
  3. Tout est immuable (frozen) et les tableaux numpy sont copiés à l'émission,
     pour que deux drones ne partagent jamais la même mémoire dans le simulateur.
  4. Le temps est le pas de simulation (commun à tous les drones, pas d'horloge à synchroniser).

Ce qui circule = la CONTRIBUTION de chaque drone, déjà fusionnée par lui : pour un amer ou un blessé, sa meilleure
estimation (moyenne + covariance) qui résume TOUTES ses observations ; pour la carte, sa couche de log-odds. Le
receveur combine les contributions des différents drones par somme d'informations (sources indépendantes : biais de
pose différents) : tous les drones obtiennent la MÊME estimation globale, et l'incertitude décroît vraiment avec le
nombre de drones. On ne réémet jamais l'estimation globale elle-même : en revenant par un autre chemin radio, elle
serait comptée deux fois (le filtre deviendrait sûr de lui sans information nouvelle).

Révisions = tampons d'un compteur PAR PROPRIÉTAIRE (un pour la carte, un pour les objets), uniques et croissants.
Résumé = vecteur de versions : `known[o]` = "j'ai la dernière version de chaque donnée de `o` dont le tampon est
<= known[o]". L'émetteur envoie les données de `o` par tampons croissants et déclare la plage couverte (lo, hi] ;
le receveur n'avance `known[o]` que si la plage prolonge ce qu'il a déjà (lo <= known[o]) : rien ne se perd.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from enum import IntEnum
from typing import Optional

import numpy as np

MAX_ORIGINS = 16  # identifiants de drones 0..15 (10 en pratique)

Vec = tuple[float, float]


class MissionKind(IntEnum):
    IDLE = 0   # sans tâche : garé à sa place (target), se pousse devant les porteurs ; target None : sur place
    EXPLORE = 1
    GOTO_WOUNDED = 2
    CARRY = 3
    RETURN = 4
    RELAY = 5  # porter une entrée de zone sans radio jusqu'à être entendu (« tell ») ; libre pour le futur rôle relais
    VERIFY = 7  # aller voir, depuis l'extérieur, si un voisin qui s'est tu est mort (modes tasks et plan)
    DROP = 8     # explorateur : prendre le blessé de sa pièce (target) et le déposer à la porte (dest), puis reprendre


class ObjKind(IntEnum):
    WOUNDED = 1
    RESCUE_CENTER = 2
    RETURN_AREA = 3
    DANGER_HINT = 4   # un drone a disparu ici (kill zone probable)
    NOCOM_HINT = 5    # perte de contact ici (no-com zone probable)
    NOGPS_HINT = 6    # GPS/compas incohérents ici
    CORNER = 7        # amer géométrique (coin de mur) pour le recalage de pose


class ObjState(IntEnum):
    """Ordre = treillis : la fusion prend le max (un blessé sauvé ne redevient pas 'vu')."""
    SEEN = 0
    CARRIED = 1
    RESCUED = 2
    TAKEN = 3      # ramassé ICI (n'y est plus) : pierre tombale à l'endroit de la saisie, remplacée par une
                   # observation plus récente si le blessé y est reposé


@dataclass(frozen=True)
class Waypoint:
    x: float
    y: float
    eta: int  # pas de simulation absolu prévu de passage


@dataclass(frozen=True)
class Mission:
    kind: MissionKind = MissionKind.IDLE
    target: Optional[Vec] = None
    started: int = 0
    peer: int = -1      # inutilisé (-1)
    dest: Optional[Vec] = None   # DROP : point de dépose (devant la porte de la pièce, hors de l'axe de passage)
                                 # EXPLORE : ma dernière dépose devant une porte (le plan ne me la redonne pas)


@dataclass(frozen=True)
class AgentState:
    """Ligne propriétaire = `origin`. Sert à la coordination (qui va où, quand)."""
    origin: int
    seq: int
    t: int
    pos: Vec
    vel: Vec
    health: float
    mission: Mission
    route: tuple[Waypoint, ...] = ()
    heard: tuple[int, ...] = ()     # voisins dont j'ai reçu un paquet à ce pas (liens radio réels)
    pos_sigma: float = 0.0          # incertitude de position (px, écart-type) de l'estimateur du drone
    bid: float = float("inf")       # enchère sur ma tâche exclusive : coût restant de mon chemin (px), tasks.py
    trail: tuple = ()               # trace récente ((t, x, y) tous les 10 pas, 30 au plus) : ce que j'ai approché, même
                                    # hors réseau (amas suspects réglés pour tout l'essaim, cf. brain._mark_near)
    task: tuple = ()                # identité stable de cette tâche (tasks.py) : ("w", ...) blessé, ("z", i, j) zone, ("f", meneur)
    kills: tuple = ()               # zones mortelles confirmées par moi ((origine du drone mort, x, y, r), ...)
    suspects: tuple = ()            # voisins tus d'un coup vus par moi ((origine, x, y, ux, uy, t), ...) : à vérifier
    wrecks: tuple = ()              # épaves possibles que je vois, pas encore confirmées ((x, y, t), ...) : prudence
    links: tuple = ()               # liens connus (passage d'entrée, passage de sortie) : même zone sans radio (zones.py)
    safe: tuple = ()                # passages sûrs connus dans les zones mortelles (les miens + reçus, relayés) :
                                    # segments ((x0, y0), (x1, y1)) arrondis à 8 px ; elles ne font que rétrécir
    gates: tuple = ()               # passages de zone sans radio connus (les miens + reçus, relayés) ((x, y, ux, uy), ...),
                                    # u vers l'intérieur de la zone


@dataclass(frozen=True)
class ObjectTrack:
    """Contribution d'un drone sur un objet : SON estimation fusionnée (toutes ses observations) avec covariance.
    L'association entre drones (même blessé vu par deux drones) et la fusion globale sont faites à la lecture
    (world.fuse_tracks : porte de Mahalanobis, ordre déterministe)."""
    origin: int
    local_id: int
    rev: int                           # tampon du compteur d'objets du propriétaire (unique, croissant)
    kind: ObjKind
    pos: Vec
    t_seen: int
    state: ObjState
    cov: tuple = (400.0, 0.0, 400.0)   # covariance de position (xx, xy, yy) de l'estimation FUSIONNÉE du propriétaire

    @property
    def key(self) -> tuple[int, int]:
        return (self.origin, self.local_id)


@dataclass(frozen=True)
class MapPatch:
    """Une tuile (chunk) de la couche d'occupation d'UN drone propriétaire."""
    origin: int
    cx: int
    cy: int
    rev: int                          # tampon du compteur de carte du propriétaire (unique, croissant)
    data: Optional[np.ndarray]        # int8 (chunk, chunk), log-odds de l'origine ; None si tuile uniforme ...
    fill: int = 0                     # ... de valeur `fill` (tuile saturée libre, vide : fréquent, 1 octet)


@dataclass(frozen=True)
class Digest:
    """Résumé de ce que je sais (vecteurs de versions, taille fixe) : le voisin m'envoie seulement ce qui me manque."""
    sender: int
    t: int
    map_known: tuple                    # (MAX_ORIGINS,) : tuiles de l'origine o à jour jusqu'au tampon map_known[o]
    obj_known: tuple                    # (MAX_ORIGINS,) : idem pour les objets
    agent_seq: dict[int, int]


@dataclass(frozen=True)
class Packet:
    """Ce qu'un drone diffuse à chaque pas (broadcast dans les 250 px)."""
    sender: int
    t: int
    digest: Digest
    agents: tuple[AgentState, ...] = ()
    objects: tuple[ObjectTrack, ...] = ()
    patches: tuple[MapPatch, ...] = ()
    obj_ranges: tuple = ()              # ((origin, lo, hi), ...) : TOUS les objets de origin de tampon dans (lo, hi]
    map_ranges: tuple = ()              # idem pour les tuiles


# ---------------------------------------------------------------------------
# Types d'interface entre algorithmes (non transmis par radio)
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class Pose:
    """Sortie de l'estimateur. Repère monde (origine au centre de la carte), px et rad."""
    x: float
    y: float
    theta: float
    vx: float = 0.0           # px / pas
    vy: float = 0.0
    cov: np.ndarray = field(default_factory=lambda: np.eye(3))   # covariance (x, y, theta)
    gps_ok: bool = True

    @property
    def pos(self) -> np.ndarray:
        return np.array((self.x, self.y))

    @property
    def vel(self) -> np.ndarray:
        return np.array((self.vx, self.vy))

    @property
    def sigma(self) -> float:
        """Incertitude de position (px, écart-type moyen)."""
        return float(math.sqrt(max(0.5 * (self.cov[0, 0] + self.cov[1, 1]), 0.0)))


@dataclass(frozen=True)
class Route:
    """Trajectoire grossière : polyligne monde + heure de passage prévue (pas de simulation)."""
    pts: np.ndarray            # (N, 2)
    eta: np.ndarray            # (N,) int
    goal: Optional[Vec]
    t0: int

    def __len__(self) -> int:
        return len(self.pts)

    @property
    def length(self) -> float:
        return float(np.linalg.norm(np.diff(self.pts, axis=0), axis=1).sum()) if len(self.pts) > 1 else 0.0

    def waypoints(self, n: int = 8, pos=None, t: Optional[int] = None,
                  near=(25.0, 50.0, 80.0, 110.0, 150.0, 200.0)) -> tuple:
        """Version compacte pour la diffusion aux autres drones. Avec ma position et le pas : la partie À VENIR de la
        route, points serrés sur les 200 premiers px (ce qui sert à l'évitement : où je vais passer, sur quelle voie),
        puis le but ; heures de passage depuis maintenant à la vitesse de la route. (Avant : n points répartis sur toute
        la route, partie déjà faite comprise : souvent un seul point dans les 150 px utiles.)"""
        if len(self.pts) == 0:
            return ()
        if pos is None or t is None or len(self.pts) < 2:
            idx = np.unique(np.linspace(0, len(self.pts) - 1, min(n, len(self.pts))).astype(int))
            return tuple(Waypoint(float(self.pts[i, 0]), float(self.pts[i, 1]), int(self.eta[i])) for i in idx)
        P = self.pts
        seg = np.diff(P, axis=0)
        L2 = np.maximum((seg ** 2).sum(1), 1e-9)
        u = np.clip(((np.asarray(pos, float) - P[:-1]) * seg).sum(1) / L2, 0.0, 1.0)
        q = P[:-1] + u[:, None] * seg
        k = int(np.argmin(np.linalg.norm(q - np.asarray(pos, float), axis=1)))
        cum = np.r_[0.0, np.cumsum(np.sqrt(L2))]
        s0 = cum[k] + u[k] * float(np.sqrt(L2[k]))
        total = cum[-1]
        v = max(total / max(float(self.eta[-1] - self.eta[0]), 1.0), 0.5)    # vitesse de la route (px/pas)
        out = []
        for dd in list(near)[: n - 1] + [total - s0]:
            sv = min(s0 + dd, total)
            if out and sv - s0 <= 1e-6:
                continue
            x, y = np.interp(sv, cum, P[:, 0]), np.interp(sv, cum, P[:, 1])
            out.append(Waypoint(float(x), float(y), int(t + (sv - s0) / v)))
            if sv >= total:
                break
        return tuple(out)


@dataclass(frozen=True)
class Command:
    forward: float = 0.0
    lateral: float = 0.0
    rotation: float = 0.0
    grasper: int = 0

    def as_dict(self) -> dict:
        return {"forward": float(self.forward), "lateral": float(self.lateral),
                "rotation": float(self.rotation), "grasper": int(self.grasper)}


# ---------------------------------------------------------------------------
# Entrée du cerveau : un instantané des capteurs (le seul format que drone.py doit produire)
# ---------------------------------------------------------------------------
from typing import Any, NamedTuple


class Det(NamedTuple):
    """Détection sémantique. kind in {'wounded', 'rescue', 'drone'}."""
    kind: str
    distance: float
    angle: float          # relatif au cap du drone
    grasped: bool = False


@dataclass
class SensorFrame:
    t: int
    gps: Optional[np.ndarray]          # None si capteur coupé
    compass: Optional[float]
    odom: Optional[np.ndarray]         # (dist, alpha, dtheta)
    lidar: Optional[np.ndarray]
    angles: Optional[np.ndarray]
    semantic: list                     # list[Det]
    carrying: bool
    health: float
    in_return_area: bool
    inbox: list                        # messages reçus tels quels (paquets ou (émetteur, paquet))
    comm_ok: bool = True               # émetteur actif (False dans une zone sans communication)
