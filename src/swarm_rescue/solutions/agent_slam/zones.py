"""Zones spéciales d'un drone seul, prêtes pour une couche radio (reprise compacte de swarm/brain_zones.py).

Sans radio (ce que le drone sait seul) :
  - passages d'une zone sans radio / sans GPS : MON signal se coupe ou revient -> passage = dernière position avec le
    signal, orienté vers l'intérieur (sens de marche des 10 derniers pas) ; envoyé à la sémantique (zone_cross,
    zone_inside) ; entrée puis sortie de la même zone -> lien ;
  - épave possible : une piste de DRONE immobile (catégorie fixe, < 20 px en kill_confirm pas) que rien n'explique
    (pas garée près d'une entrée sans radio connue) -> disque de prudence (provisoire) dans la route.
Avec une radio (crochets à remplir par la couche com, inactifs sinon) :
  - heard(origine, t, pos, vel) : voisin entendu ; un voisin proche (< 200 px de moi QUAND je l'ai entendu, portée
    250 : il ne sort pas de portée en un pas) en marche qui se tait d'un coup alors que MA radio marche -> soupçon :
    disque provisoire juste devant son dernier point ; il reparle -> levé. Juger la distance à ma position du moment
    du silence faisait un soupçon à chaque drone sorti de portée que je suivais ;
  - un drone immobile qu'on entend à sa place (balise récente à moins de ALIVE_R) est vivant : pas une épave (preuve
    de vie, comme swarm/brain_zones.py). Sans ça, tout drone en attente devenait une zone mortelle possible ;
  - missing(t) -> origines muettes : une épave possible qu'un drone muet a pu atteindre devient CONFIRMÉE.
Partage (world.py, crochet `remote`) : mes passages, liens et soupçons sont publiés ; ceux des autres s'ajoutent aux
miens : une entrée connue par un autre compte pour near_entry (swarm : gate_mem), un soupçon reçu est un disque
provisoire levé par les mêmes règles que les miens (swarm : _watch_silences, suspects fusionnés).
Zone confirmée : disque interdit (route) ; provisoire : interdit aussi tant qu'il dure (prudence), oublié après 600 pas.

    z = Zones(semantic) ; z.step(t, pos, comm_ok, gps_ok, carrying, drone_tracks) ; z.discs -> [(x, y, r, confirmé)]
"""
from __future__ import annotations

import math
from collections import deque

import numpy as np

KILL_R = 90.0           # px : disque autour d'une épave / devant un soupçon (swarm : 75 ; un peu plus large)
SEEN_MIN = 10           # pas : épave possible vue au moins ça : gardée, disque de prudence, confirmable par une bulle
OBS_SEEN = 6            # pas réellement observés immobile avant confirmation dans une bulle de soupçon
OBS_KILL = 15           # pas réellement observés immobile avant confirmation sans soupçon (zone comm)
PRUD_MIN = 3            # pas : drone vu immobile, que personne n'annonce : disque de prudence (sans attendre un muet)
NOCOM_DEPTH = 240.0     # px : profondeur derrière une entrée sans radio connue (dans son axe)
NOCOM_LAT = 80.0        # px : demi-largeur de côté (ne pas avaler un couloir ou une zone mortelle voisine)
NOCOM_PRUD = 20         # pas : en zone sans radio, prudence assez tôt pour freiner avant une KillZone (mais > croisement)
NOCOM_OBS_PRUD = 14     # pas réellement observés immobile avant prudence en zone sans radio
NOCOM_PRUD_LIFE = 45    # pas : mémoire courte hors vue d'un disque orange sans radio (pas 600 pas sur un passant)
NOCOM_CONFIRM = 150     # pas : sans radio (je n'entends personne) : épave confirmée au seul capteur, filtre bien plus lent
NOCOM_OBS_CONFIRM = 60  # pas réellement observés immobile avant confirmation rouge en zone sans radio
COMM_GRACE = 25         # pas après retour radio avant de se fier aux silences globaux (world.drones se rafraîchit)
KILL_CONFIRM = 40       # pas d'immobilité avant de dire « épave possible »
STILL_R = 20.0          # px : immobile
MERGE = 30.0            # px : deux passages plus proches, tournés pareil = le même
AHEAD = 50.0            # px : soupçon, centre du disque devant son dernier point
LEASE = 4               # pas : un voisin entendu il y a moins que ça parle encore (balise chaque pas à portée ;
                        # à moins de NEAR_HEARD il ne sort pas de portée si vite : 4 pas de silence = coupure)
PROV_LIFE = 600         # pas : un disque provisoire sans nouvelle tombe
ENTRY_R = 80.0          # px : un drone immobile près d'une entrée sans radio connue est garé, pas une épave
ALIVE_R = 35.0          # px : balise récente à moins de ça d'un drone immobile vu : c'est lui, vivant
ALIVE_NOGPS_R = 95.0    # px : preuve de vie élargie quand moi ou le voisin sommes sans GPS (dérive SLAM)
NEAR_HEARD = 200.0      # px : distance au voisin quand je l'ai entendu, en deçà un silence est une coupure
SLIDE = 260.0           # px : un drone tué glisse sur sa lancée : épave cherchée de la coupure jusque-là devant elle
SLIDE_LAT = 60.0        # px : ... à moins de ça de sa ligne de marche
MUTE_OWN = 30           # pas : un voisin que J'AI entendu se taire, sans nouvelle relayée depuis : muet (sans attendre STALE)
WATCH_BACK = 60.0       # px : le témoin attend derrière la coupure (hors de la bulle), face à elle
WATCH_T = 150           # pas : le témoin abandonne après ça


class Zones:
    def __init__(self, semantic=None):
        self.sem = semantic
        self.gates = {"radio": [], "gps": []}          # (x, y, ux, uy) : passages, vers l'intérieur
        self.links = {"radio": [], "gps": []}          # (entrée, sortie)
        self._in = {"radio": None, "gps": None}        # passage d'entrée de la zone où je suis
        self._prev = {"radio": True, "gps": True}
        self._ok = {"radio": None, "gps": None}        # dernière position avec le signal
        self._hist = deque(maxlen=10)
        self.wrecks: list = []                         # [premier pas, dernier pas, position, confirmée, obs, had_comm]
        self.suspects: dict = {}                       # origine -> (x, y, ux, uy, t)
        self.neigh: dict = {}                          # origine -> (t, pos, vel, distance à moi, carrying, gps_ok)
        self.missing = None                            # crochet radio : t -> [origines muettes] ; None sans radio
        self.news = None                               # crochet : origine -> pas de sa dernière nouvelle (relayée)
        self.alive = None                              # crochet : (x, y, r, depuis) -> un drone annoncé là (relayé)
        self.remote = None                             # crochet : World (gates(kind), suspects_rx, me) ; None sans partage
        self.live_suspects: dict = {}                  # origine -> (x, y, ux, uy, t) : les miens + reçus non levés
        self.log: list = []                            # (t, quoi, détail)
        self.discs: list = []
        self._mute = False                             # il manque quelqu'un (crochet missing), au dernier pas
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
        already_known = kind == "radio" and entering and self.near_gate(x1)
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

    def alive_at(self, xy, t) -> bool:
        """Un drone entendu récemment est là : sa balise, ou sa position relayée (mémoire partagée).
        Tolérance élargie à ALIVE_NOGPS_R si moi ou le voisin sommes sans GPS (dérive SLAM)."""
        x, y = float(xy[0]), float(xy[1])
        for n in self.neigh.values():
            if t - n[0] < LEASE:
                r = ALIVE_R if (self._gps and (len(n) <= 5 or n[5])) else ALIVE_NOGPS_R
                if math.hypot(n[1][0] - x, n[1][1] - y) < r:
                    return True
        if self.alive is None:
            return False
        r = ALIVE_R if self._gps else ALIVE_NOGPS_R
        try:
            return self.alive(x, y, r, t - 25, ALIVE_NOGPS_R)
        except TypeError:
            return self.alive(x, y, r, t - 25)

    def near_entry(self, xy) -> bool:
        """Près d'un passage d'entrée sans radio connu (un drone s'y tait, s'y gare)."""
        return any(math.hypot(g[0] + 30 * g[2] - xy[0], g[1] + 30 * g[3] - xy[1]) < ENTRY_R for g in self.known("radio"))

    def near_gate(self, xy) -> bool:
        """Dans ou à l'entrée d'une zone sans radio connue (dans l'axe du passage, pas dans un couloir voisin)."""
        for g in self.known("radio"):
            dx, dy = xy[0] - g[0], xy[1] - g[1]
            along = dx * g[2] + dy * g[3]
            lat = abs(-dx * g[3] + dy * g[2])
            if -35.0 <= along <= NOCOM_DEPTH and lat <= NOCOM_LAT:
                return True
        return False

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
        for o, (tl, p, v, d, *_) in self.neigh.items():
            if t - tl < LEASE or o in self.suspects or t - tl > LEASE + 5:
                continue                               # parle encore, déjà suspect, ou silence ancien (déjà vu)
            sp = float(np.linalg.norm(v))
            if sp > 0.3 and d < NEAR_HEARD and not self.near_gate(p):
                self.suspects[o] = (float(p[0]), float(p[1]), float(v[0] / sp), float(v[1] / sp), t)
                self.log.append((t, "soupçon", o))

    # ------------------------------------------------------------------ épaves
    def _comm_fresh(self, t) -> bool:
        """Radio active et assez fraîche après une sortie de zone sans radio pour que world.drones soit à jour."""
        return self._comm and (t - self._comm_up_t >= COMM_GRACE)

    def _unexplained_mute(self, mute, at=None, t_seen=None) -> list:
        """Drones muets non expliqués par une entrée sans radio connue ni par une épave déjà confirmée,
        et (si `at`/`t_seen` sont fournis) qui ont physiquement pu atteindre l'épave avant `t_seen`."""
        if not mute:
            return []
        unexp = []
        drones = self.remote.drones if self.remote is not None else {}
        for o in mute:
            d = drones.get(o)
            if d is not None:
                if self.near_gate((d[1], d[2])) or self.near_entry((d[1], d[2])):
                    continue                           # entré par une porte sans radio connue : vivant là-bas
                if at is not None and t_seen is not None:
                    if d[0] > t_seen + 5:
                        continue                       # encore entendu vivant après l'apparition de cette épave
                    if math.hypot(d[1] - at[0], d[2] - at[1]) > max(0, t_seen - d[0]) * 7.5 + 140.0:
                        continue                       # trop loin lors de sa dernière balise pour être arrivé là
            unexp.append(o)
        if not unexp:
            return []
        clusters = []                                  # épaves confirmées déjà connues (locales + reçues)
        pts = [w[2] for w in self.wrecks if w[3]]
        if self.remote is not None:
            pts += [np.array(p, float) for p in self.remote.wrecks()]
        for p in pts:
            if not any(math.hypot(p[0] - c[0], p[1] - c[1]) < 110.0 for c in clusters):
                clusters.append(p)
        return unexp if len(unexp) > len(clusters) else []

    def _wrecks(self, t, drone_tracks) -> None:
        """Épave : une piste de drone que personne n'annonce (pas un drone qui parle là) et qui reste à sa place.
        L'observation se cumule d'un passage à l'autre (premier/dernier pas + nombre de pas réellement observés).
        Confirmée en zone radio :
          - dans une bulle de soupçon : si CE drone suspect lui-même est muet (_mute_own ou dans missing) ;
          - sans soupçon : seulement s'il reste un muet inexpliqué pouvant avoir atteint cette place.
        En zone sans radio (ou sans radio fraîche) : prudence après NOCOM_PRUD/NOCOM_OBS_PRUD, rouge après
        NOCOM_CONFIRM/NOCOM_OBS_CONFIRM pas effectivement observés."""
        comm_fresh = self._comm_fresh(t)
        for q in drone_tracks:
            if q.lost or t - getattr(q, "t_sem", q.t) > 2:     # vue par le sémantique : un drone (un amas recalé au
                continue                                       # lidar seul n'en est pas la preuve)
            w = next((w for w in self.wrecks if math.hypot(w[2][0] - q.pos[0], w[2][1] - q.pos[1]) < 30.0), None)
            if w is None:
                self.wrecks.append([t, t, q.pos.copy(), False, 1, comm_fresh, False])
                continue
            if w[3]:
                continue                               # confirmée : rien ne la lève
            if math.hypot(w[2][0] - q.pos[0], w[2][1] - q.pos[1]) > STILL_R or (self._comm and self.alive_at(q.pos, t)):
                w[0], w[2], w[4], w[5], w[6] = t, q.pos.copy(), 1, comm_fresh, False
            else:
                if w[1] != t:
                    w[4] += 1
                if comm_fresh:
                    w[5] = True
            w[1] = t
        keep = []
        raw_mute = self.missing(t) if (self.missing is not None and comm_fresh) else []
        mute_set = set(raw_mute)
        unexp = self._unexplained_mute(raw_mute)
        self._mute = bool(unexp)
        sus = list(self.live_suspects.items())
        for w in self.wrecks:
            if len(w) < 7:
                w.append(False)
            seen, obs, had_comm = w[1] - w[0], w[4], w[5]
            if not w[3]:
                if self._comm and self.alive_at(w[2], t):
                    continue                           # un drone vivant émet de là : pas une épave
                if seen >= SEEN_MIN and self.near_entry(w[2]):
                    continue                           # garé à l'entrée d'une zone sans radio : vivant
                inb = [(o, s) for o, s in sus if self._on_line(s, w[2])]
                reach = bool(unexp) and bool(self._unexplained_mute(raw_mute, at=w[2], t_seen=w[0]))
                alert = bool(inb) or reach
                w[6] = alert
                if had_comm and alert:
                    life = PROV_LIFE if (seen >= SEEN_MIN and obs >= OBS_SEEN) else 10
                else:
                    life = NOCOM_PRUD_LIFE if (seen >= NOCOM_PRUD and obs >= NOCOM_OBS_PRUD) else 10
                if t - w[1] > life:
                    continue
                if self.near_gate(w[2]) or not had_comm or not comm_fresh:
                    # derrière une entrée sans radio ou vu sans radio fraîche : seulement une longue immobilité réelle
                    ok = (t - w[1] == 0) and seen >= NOCOM_CONFIRM and obs >= NOCOM_OBS_CONFIRM
                else:
                    ok = (
                        ((t - w[1] <= 3) and seen >= SEEN_MIN and obs >= OBS_SEEN
                         and any(self._mute_own(o, t) or o in mute_set for o, _ in inb))
                        or ((t - w[1] == 0) and reach and seen >= KILL_CONFIRM and obs >= OBS_KILL)
                    )
                if ok:
                    w[3] = True                        # il manque quelqu'un : épave confirmée
                    self.log.append((t, "épave confirmée", tuple(np.round(w[2]).astype(int))))
                    for _, s in inb[:1]:               # zone rouge de la coupure jusqu'à l'épave (elle commence là
                        for c in self._capsule(s, w[2]):   # où il s'est tu, pas autour de l'épave)
                            keep.append([w[0], w[1], c, True, obs, had_comm, True])
            keep.append(w)
        self.wrecks = keep

    def _on_line(self, s, xy) -> bool:
        """L'épave est sur la lancée du drone qui s'est tu (coupure s : point, sens) : il glisse après sa mort."""
        dx, dy = xy[0] - s[0], xy[1] - s[1]
        a = dx * s[2] + dy * s[3]
        return -20.0 <= a <= SLIDE and abs(-dx * s[3] + dy * s[2]) < SLIDE_LAT

    def _mute_own(self, o, t) -> bool:
        """Un voisin que j'ai entendu se taire (mon soupçon), sans nouvelle depuis MUTE_OWN pas."""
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
                done |= s is None or any(w[3] and self._on_line(s, w[2]) for w in self.wrecks)
            else:
                done |= not any(np.linalg.norm(w[2] - W["w"]) < 30.0 and not w[3] for w in self.wrecks)
            if done:
                self.log.append((t, "témoin fin", W.get("s")))
                self.watch = None
            return
        for o, s in self.suspects.items():
            if s[4] == t and self._nearest((s[0], s[1]), t, pos, o):
                p = np.array((s[0] - WATCH_BACK * s[2], s[1] - WATCH_BACK * s[3]))
                self.watch = dict(pt=p, t0=t, s=o)
                self.log.append((t, "témoin", o))
                return
        if self._mute and self._comm_fresh(t):
            for w in self.wrecks:
                if (not w[3] and w[1] == t and w[5] and SEEN_MIN <= w[1] - w[0] < KILL_CONFIRM
                        and w[4] >= OBS_SEEN and not self.near_gate(w[2])
                        and self._nearest(w[2], t, pos, None)):
                    self.watch = dict(pt=pos.copy(), t0=t, w=w[2].copy())
                    self.log.append((t, "témoin", None))
                    return

    def _nearest(self, xy, t, pos, skip) -> bool:
        d = math.hypot(pos[0] - xy[0], pos[1] - xy[1])
        return not any(o != skip and t - n[0] < LEASE and not (len(n) > 4 and n[4])
                       and math.hypot(n[1][0] - xy[0], n[1][1] - xy[1]) < d
                       for o, n in self.neigh.items())

    def _has_confirmed_on(self, s) -> bool:
        """Une épave confirmée (locale ou reçue) explique déjà ce soupçon : plus besoin de le garder 600 pas."""
        if any(w[3] and self._on_line(s, w[2]) for w in self.wrecks):
            return True
        return self.remote is not None and any(self._on_line(s, p) for p in self.remote.wrecks())

    def _refresh_suspects(self, t) -> None:
        for o, s in list(self.suspects.items()):
            if (t - s[4] > PROV_LIFE or (self.news is not None and self.news(o) > s[4])
                    or self.alive_ahead(s, t) or self.near_gate(s[:2]) or self._has_confirmed_on(s)):
                self.suspects.pop(o)                   # trop vieux, nouvelles relayées, preuve de vie, entrée ou déjà confirmé
                self.log.append((t, "soupçon levé", o))
        live = dict(self.suspects)
        if self.remote is not None:                    # soupçons des autres : le plus récent par origine
            for lst in self.remote.suspects_rx.values():
                for o, *s in lst:
                    s = tuple(s)
                    if o != self.remote.me and o not in self.suspects and (o not in live or s[4] > live[o][4]):
                        live[o] = s
        for o, s in list(live.items()):
            if o in self.suspects:
                continue
            tl = self.neigh.get(o)
            if (t - s[4] > PROV_LIFE or (self.news is not None and self.news(o) > s[4])
                    or (tl is not None and tl[0] > s[4]) or self.alive_ahead(s, t)
                    or self.near_gate(s[:2]) or self._has_confirmed_on(s)):
                del live[o]                            # reçu, mais résolu (mêmes règles que les miens)
        self.live_suspects = live

    def _discs(self, t) -> None:
        comm_fresh = self._comm_fresh(t)
        d = [(float(w[2][0]), float(w[2][1]), KILL_R, w[3]) for w in self.wrecks
             if w[3]
             or (comm_fresh and w[5] and (len(w) > 6 and w[6]) and not self.near_gate(w[2])
                 and w[1] - w[0] >= PRUD_MIN and w[4] >= PRUD_MIN)
             or (w[1] - w[0] >= NOCOM_PRUD and w[4] >= NOCOM_OBS_PRUD)]
        d += [(s[0] + AHEAD * s[2], s[1] + AHEAD * s[3], KILL_R, False) for s in self.live_suspects.values()]
        self.discs = d

    def alive_ahead(self, s, t) -> bool:
        """Preuve de vie : un drone annoncé devant le soupçon depuis qu'il existe (swarm : _alive_at)."""
        return self.alive is not None and self.alive(s[0] + AHEAD * s[2], s[1] + AHEAD * s[3], ALIVE_R, s[4])
