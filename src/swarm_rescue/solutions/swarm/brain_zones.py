"""Zones spéciales : entrées de zone sans radio, voisins tus (suspects), épaves et zones mortelles (détail : ZONES.md).

Méthodes de Brain (brain.py), déplacées telles quelles : elles utilisent l'état du drone (self)."""
from __future__ import annotations
import math
from collections import deque
import numpy as np
from . import zones
from .pathing import PlanGrid, disc_mask, kill_mask
from .schema import Mission, MissionKind


class ZonesMixin:

    def _nocom_watch(self, t, pose, f) -> None:
        """Zone sans radio : MA radio me dit si je suis dedans (comm_ok). Passage OK -> coupée : passage d'entrée = ma
        dernière position avec radio, orienté dans mon sens de marche (10 derniers pas ; trop peu bougé : la direction de
        ma route). Si je ne suis pas dans la région d'une entrée connue (zones.in_entry ; les soupçons ne comptent pas :
        un soupçon n'est pas une entrée), c'est une zone nouvelle : demi-tour jusqu'à retrouver la radio (_probe, cf.
        _control), pour que l'entrée soit diffusée avant que j'y entre ; ressortir vivant prouve aussi que ce n'est pas
        une zone mortelle. Passage coupée -> OK : passage de sortie (orienté vers l'intérieur) et lien entrée -> sortie
        (même zone). Passages et liens : mémoire fusionnée (world.gate_mem / link_mem), republiée en entier."""
        p, w = self.p, self.world
        for a in w.others():                              # mémoire fusionnée, en ajout seulement
            w.gate_mem.update(a.gates)
            w.link_mem.update(a.links)
        self._phist.append((float(pose.x), float(pose.y)))
        if f.comm_ok:
            self._ok_hist.append((float(pose.x), float(pose.y)))
        if f.comm_ok != self._comm_prev and len(self._phist) == self._phist.maxlen and self._ok_hist:
            u = np.subtract(self._phist[-1], self._phist[0])     # sens de marche (10 derniers pas)
            n = float(np.linalg.norm(u))
            if n <= 5.0:                                    # trop peu bougé (file, rangé) : direction de ma route
                md = self._my_dir(pose)
                u, n = (md, 1.0) if md is not None else (u, n)
            if n > 1e-6:
                u = u / n if not f.comm_ok else -u / n          # vers l'intérieur de la zone
                x1, y1 = self._ok_hist[-1]                      # dernière position avec radio
                ents = zones.entries_of(w.gate_mem, p)
                # entrée connue : dans sa région, ou sur le prolongement de sa ligne (même limite, plus loin)
                known = any(zones.in_entry(e, (x1, y1), p) or zones.on_line(e, (x1, y1), u, p) for e in ents)
                # même entrée qu'un passage connu (moins de nocom_merge_px, même côté) : je le réutilise
                g = next((g for g in sorted(w.gate_mem) if math.hypot(g[0] - x1, g[1] - y1) < p.nocom_merge_px
                          and g[2] * u[0] + g[3] * u[1] > 0.0), None)
                new = g is None
                if new:
                    g = (round(x1, 1), round(y1, 1), round(float(u[0]), 2), round(float(u[1]), 2))
                    self._gates.append(g)
                    w.gate_mem.add(g)
                self._zlog(t, "passage", sens="entrée" if not f.comm_ok else "sortie", xy=(round(x1), round(y1)),
                           u=(round(float(u[0]), 2), round(float(u[1]), 2)), nouveau=new, connu=known)
                if not f.comm_ok:
                    self._nocom_in = g
                elif self._nocom_in is not None:
                    if g != self._nocom_in and (self._nocom_in, g) not in w.link_mem:
                        w.link_mem.add((self._nocom_in, g))     # entré par l'un, sorti par l'autre : même zone
                        self._zlog(t, "lien", entrée=self._nocom_in[:2], sortie=g[:2])
                    self._nocom_in = None
                if not f.comm_ok and not known and p.nocom_probe and not f.carrying:
                    self._probe = ["out", np.array((x1, y1)), u, t]
                    self._zlog(t, "demi-tour", xy=(round(x1), round(y1)))
        if t % 5 == 0:
            self._watch_silences(t, pose, f)
        if t % 10 == 0:                                  # zones sans radio partagées et drones dedans (zones.py)
            dead = set(self._kills) | {z[0] for a in w.others() for z in a.kills}
            room = lambda xy, d: self._wall_room(xy, np.asarray(d, float), p.nocom_room)   # murs de ma carte
            w.nocom_zones = zones.count_drones(zones.group(w.gate_mem, w.link_mem, p, room), w.others(), t, p, dead)
            mz = None                                    # ma zone : celle de mon passage d'entrée, tant que je me tais
            if not f.comm_ok and self._nocom_in is not None:
                mz = next((z.zid for z in w.nocom_zones.values() if self._nocom_in in z.gates), None)
            w.my_nocom_zone = mz
            d = zones.describe(w.nocom_zones)
            if d != getattr(self, "_nocom_desc", None):  # journal : forme des zones quand elle change
                self._nocom_desc = d
                self._zlog(t, "zones sans radio", zones=d)
        pr = self._probe
        if pr is not None and pr[0] == "out" and f.comm_ok and t > pr[3]:
            # radio retrouvée : l'entrée ne sert que si quelqu'un l'entend. Personne à portée -> je prends la route de
            # la base (là où l'essaim passe) jusqu'à en entendre un (gossip : il reçoit mes passages), 3 x
            # nocom_probe_max pas au plus. Avant : vers le dernier point connu d'un voisin, souvent parti (M02 : 300
            # pas d'attente devant l'entrée)
            pr[0], pr[3] = "tell", t
            self._zlog(t, "transmettre", xy=(round(float(pose.x)), round(float(pose.y))), entendu=bool(self.gossip.heard))
            base = self.planner.rescue_point()
            base = base if base is not None else (self._home_xy if self._home_xy is not None else self.planner.home())
            if not self.gossip.heard and base is not None:
                grid = PlanGrid(self.world, p, pose.pos)
                grid.solve()
                r = grid.route_to(np.asarray(base, float), t, self._speed(False))
                if r is not None:
                    self._set_route(t, Mission(MissionKind.RELAY, (float(base[0]), float(base[1])), t), r, "tell")
        if pr is not None and (pr[0] == "out" and t - pr[3] > p.nocom_probe_max
                               or pr[0] == "tell" and (self.gossip.heard or t - pr[3] > 3 * p.nocom_probe_max)):
            if pr[0] == "tell":
                self._zlog(t, "transmis" if self.gossip.heard else "abandon transmettre", après=t - pr[3])
            self._probe = None                         # entrée transmise (ou abandon) : je reprends ma tâche
            self._plan_reason = "stuck"
        self._comm_prev = f.comm_ok

    def _watch_silences(self, t, pose, f) -> None:
        """Coupure vue de l'extérieur : un voisin que j'entendais, proche (< 200 px) et en marche, se tait d'un coup
        (moi avec la radio) -> suspect : entrée probable d'une zone (sans radio OU mortelle) à sa dernière position,
        dans son sens de marche (world.suspect_gates) : zone provisoire (disque kill_radius, _detect_kills) et
        tâche de vérification (tasks.build) ; ce n'est pas une entrée sans radio. Dans la région d'une entrée sans radio
        connue (zones.in_entry), se taire est attendu : pas de soupçon. Il reparle -> zone sans radio (ses propres points d'entrée / sortie prennent le relais), suspect levé.
        Son épave reste vue immobile sur sa lancée -> zone mortelle (_detect_kills), suspect levé."""
        p = self.p
        fresh = set()
        for a in self.world.others():
            age = t - a.t
            if age < p.lease:
                fresh.add(a.origin)
                s = self._suspects.pop(a.origin, None)
                if s is not None:
                    self._zlog(t, "soupçon levé", o=a.origin, xy=(round(s[0]), round(s[1])), règle="il reparle")
                continue
            v = np.asarray(a.vel, float)
            sp = float(np.linalg.norm(v))
            near_gate = self._in_nocom_entry(a.pos)      # se taire là est attendu
            if (f.comm_ok and a.origin in self._fresh and a.origin not in self._kills and sp > 0.3 and not near_gate
                    and math.dist(a.pos, pose.pos) < 200.0):          # portée radio 250 : il n'en sort pas en 10 pas
                if a.origin not in self._suspects:
                    self._zlog(t, "soupçon créé", o=a.origin, xy=(round(float(a.pos[0])), round(float(a.pos[1]))))
                self._suspects[a.origin] = (round(float(a.pos[0]), 1), round(float(a.pos[1]), 1),
                                            round(float(v[0] / sp), 2), round(float(v[1] / sp), 2), t)
        self._fresh = fresh
        dead = set(self._kills) | {z[0] for a in self.world.others() for z in a.kills}
        merged = {}                                    # les miens + ceux diffusés, non résolus
        self._all_sus = list(self._suspects.items()) + [(z[0], z[1:]) for a in self.world.others() for z in a.suspects]
        for o, s in self._all_sus:
            ag = self.world.agents.get(o)
            why = ("épave confirmée" if o in dead else "expiré (600 pas)" if t - s[4] > 600
                   else "il reparle" if (ag is not None and t - ag.t < p.lease) else "c'est moi" if o == self.me
                   else "preuve de vie" if self._alive_at(s[0] + p.nocom_bubble_ahead * s[2], s[1] + p.nocom_bubble_ahead * s[3],
                                                         p.nocom_bubble_r, s[4]) else None)
            if why is not None:
                if o in self._suspects:
                    self._suspects.pop(o)
                    self._zlog(t, "soupçon levé", o=o, xy=(round(s[0]), round(s[1])), règle=why)
                continue
            merged[o] = s[:4]
        self.world.suspects = merged
        verify = {o: merged[o] for o in merged         # à vérifier : silence plus long qu'un demi-tour
                  if t - min(s[4] for oo, s in self._all_sus if oo == o) >= p.verify_delay}
        if p.alloc_mode == "tasks" and set(verify) != set(getattr(self.world, "verify", {})):
            self._plan_reason = "suspect"              # tâche de vérification apparue / résolue : je réévalue
        self.world.verify = verify
        self.world.suspect_gates = sorted(merged.values())

    def _zlog(self, t, kind, **kw) -> None:
        """Journal des décisions de zones (record_debug : zone_why) : création, levée et sa règle, confirmation."""
        self._zone_log.append((t, kind, kw))

    def _zlog_shape(self, t, conf_m, prov_m, known, prov) -> None:
        """Forme des zones rouges (confirmées / provisoires) quand elle change : cases, boîte englobante, disques."""
        def box(mk):
            if mk is None or not mk.any():
                return None
            ix, iy = np.nonzero(mk)
            P = self.world.map.cell_to_world(ix, iy)
            return (int(mk.sum()), int(P[:, 0].min()), int(P[:, 0].max()), int(P[:, 1].min()), int(P[:, 1].max()))
        sh = (box(conf_m), box(prov_m))
        if sh != getattr(self, "_zone_shape", None):
            self._zone_shape = sh
            cells = []                                   # centres des cases de la zone confirmée (px) : la forme exacte
            if conf_m is not None and conf_m.any():
                ix, iy = np.nonzero(conf_m)
                cells = [[int(round(x)), int(round(y))] for x, y in self.world.map.cell_to_world(ix, iy)]
            self._zlog(t, "forme", confirmée=sh[0], provisoire=sh[1], cases=cells, case_px=self.world.map.res,
                       disques=sorted((k, v) for k, v in known.items()), provisoires=sorted(prov),
                       passages_sûrs=len(self.world.kill_safe))

    def _in_nocom_entry(self, xy) -> bool:
        """Dans la région d'une entrée de zone sans radio connue (zones.in_entry : bulle juste après un passage, ou
        rectangle derrière la ligne, court devant) ; un drone vivant s'y tait aussi (en entrant, en faisant demi-tour,
        garé dedans). Une épave possible n'y est pas crédible, un silence n'y est pas suspect ; vérifié à chaque pas,
        aussi pour les épaves déjà vues ou reçues (l'entrée est souvent connue APRÈS : publiée par celui qui ressort).
        Les soupçons ne sont pas des entrées. Historique : rectangle de 300 x 600 px (couvrait la zone mortelle voisine,
        M02 : 4 morts), puis bulle seule (un drone vivant garé plus loin dedans pouvait être pris pour une épave)."""
        p = self.p
        return any(zones.in_entry(e, xy, p) for z in getattr(self.world, "nocom_zones", {}).values() for e in z.entries)

    def _alive_at(self, x, y, r, since, until=None) -> bool:
        """Preuve de vie : un drone VIVANT a été à moins de r px de (x, y) entre les pas `since` et `until` (traces
        publiées et positions annoncées des autres, et ma trace). Une zone orange (hypothèse : « quelque chose est mort
        ici ») tombe alors chez chacun dès que ces traces lui parviennent (elles restaient ~300 pas, même quand le drone
        pris pour une épave était ressorti et reparlait). Soupçon de silence : tout passage vivant depuis le soupçon.
        Épave possible : un drone qui était LÀ pendant qu'on l'observait (c'était lui, garé) ; un simple passage près
        d'une vraie épave ne prouve rien (elle glisse jusqu'à ~100 px hors de la zone mortelle)."""
        def inside(tt, qx, qy):
            return tt >= since and (until is None or tt <= until) and math.hypot(qx - x, qy - y) < r

        if any(inside(tt, qx, qy) for tt, qx, qy in self._trail):
            return True
        for a in self.world.others():
            if a.health <= 0:
                continue
            if inside(a.t, a.pos[0], a.pos[1]) or any(inside(tt, qx, qy) for tt, qx, qy in a.trail):
                return True
        return False

    @staticmethod
    def _still(e) -> bool:
        """Piste immobile : moyenne des 10 dernières positions = moyenne des 10 premières, à 10 px près. Le bruit de la
        piste (direction sémantique arrondie à ~10° : +-12 px à 150 px) est centré ; un porteur lent qui louvoie
        (1-1,5 px/pas) dérive, lui, de ~50 px en 40 pas."""
        return len(e[3]) == 10 and float(np.linalg.norm(np.mean(e[4], axis=0) - e[2])) < 10.0

    def _detect_kills(self, t, pose, f) -> None:
        """Zone mortelle : une ÉPAVE. Le drone tué se tait, glisse sur sa lancée (jusqu'à ~100 px) puis reste sur place,
        VISIBLE au sémantique. Règle (moi avec la radio, sinon je ne sais pas qui parle) : une piste du tracker que
        personne n'annonce (pas un drone qui parle, arrêté là) et qui reste IMMOBILE (< 20 px de sa première position)
        kill_confirm pas (trous de détection tolérés 10 pas) = une épave, même sans suspect préalable (un explorateur
        seul meurt sans témoin : le suivant voit son épave). Rattachée au drone tu dont la dernière marche y mène
        (segment de 120 px). Les suspects (_watch_silences) envoient UN vérificateur la voir (tâche "v").
        Zone bloquée : disque couvrant son dernier point annoncé et l'épave. Diffusée (état publié : kills)."""
        p = self.p
        self._unclaimed = []
        if f.comm_ok:
            claimed = [a.pos for a in self.world.others() if t - a.t < p.lease]   # drones vus mais qui parlent
            vis = [tr for tr in self.tracker.visible(t) if all(math.dist(tr.pos, q) > 50.0 for q in claimed)]
            # il faut qu'il MANQUE quelqu'un : un drone muet qui a pu aller là depuis son dernier état (sinon ce sont
            # des détections multiples d'un drone qui parle, ex. à la base)
            silent = [a for a in self.world.others() if t - a.t >= p.lease and a.origin not in self._kills]
            vis = [tr for tr in vis if any(math.dist(a.pos, tr.pos) < 4.0 * (t - a.t) + 30.0 for a in silent)]
            done = list(self._kills.values()) + [z[1:] for a in self.world.others() for z in a.kills]
            vis = [tr for tr in vis if all(math.dist(tr.pos, z[:2]) > z[2] for z in done)]   # épave déjà connue
            self._wreck = [e for e in self._wreck if all(math.dist(e[2], z[:2]) > z[2] for z in done)]
            # région d'une entrée sans radio connue (bulle, rectangle derrière la ligne) : un drone vivant s'y tait aussi
            # -> pas d'épave cherchée là (une zone mortelle à moins de nocom_depth derrière une entrée n'est pas détectée)
            vis = [tr for tr in vis if not self._in_nocom_entry(tr.pos)]
            for tr in vis:
                e = next((e for e in self._wreck if math.dist(tr.pos, e[2]) < 30.0), None)
                if e is None:   # [début, dernière vue, position (moyenne des 10 premières), 10 premières, 10 dernières]
                    self._wreck.append([t, t, tr.pos.copy(), [tr.pos.copy()], deque([tr.pos.copy()], maxlen=10)])
                    self._zlog(t, "épave possible vue", xy=(round(float(tr.pos[0])), round(float(tr.pos[1]))))
                else:
                    e[1] = t
                    if len(e[3]) < 10:
                        e[3].append(tr.pos.copy())
                        e[2] = np.mean(e[3], axis=0)
                    e[4].append(tr.pos.copy())
            # oubli : 10 pas sans la voir, sauf épave possible déjà observée 10 pas (gardée 300 pas : sa prudence aussi)
            keep = [e for e in self._wreck if t - e[1] <= 10 or (e[1] - e[0] >= 20 and self._still(e) and t - e[1] <= 300)]
            for e in self._wreck:
                if not any(e is k for k in keep):
                    self._zlog(t, "épave possible oubliée", xy=(round(float(e[2][0])), round(float(e[2][1]))),
                               règle="plus vue" if e[1] - e[0] < 20 or not self._still(e) else "plus vue depuis 300 pas")
            self._wreck = keep
            # drones vus, que personne n'annonce, alors qu'il manque quelqu'un : peut-être une épave -> on s'en approche
            # lentement (_control), avant même de savoir s'il est immobile (à 4 px/pas, on arrivait avant la preuve)
            self._unclaimed = [e[2] for e in self._wreck if t - e[1] <= 5]
            # je la vois et elle n'est pas confirmée : je m'arrête pour la regarder (sinon le détour me la faisait perdre
            # de vue avant la confirmation, et la zone n'était jamais diffusée)
            if any(e[1] >= t - 5 and t - e[0] >= 20 and self._still(e) for e in self._wreck):
                self._watch_until = t + 6
            for e in [e for e in self._wreck if e[1] == t and e[1] - e[0] >= p.kill_confirm and self._still(e)]:
                best, bd = None, 30.0
                for a in silent:                                # qui ? distance au segment [pos, pos + 120 u]
                    p0, v = np.asarray(a.pos, float), np.asarray(a.vel, float)
                    sp = float(np.linalg.norm(v))
                    u = v / sp if sp > 0.3 else np.zeros(2)
                    s_ = float(np.clip((e[2] - p0) @ u, 0.0, 120.0))
                    dd = float(np.linalg.norm(e[2] - (p0 + s_ * u)))
                    if dd < bd:
                        best, bd = a, dd
                if best is None:                                # sa marche n'y mène pas (seul, hors réseau avant de
                    reach = [a for a in silent                  # mourir) : un drone tu qui a pu y aller depuis
                             if math.dist(a.pos, e[2]) < 4.0 * (t - a.t) + 30.0]
                    best = min(reach, key=lambda a: math.dist(a.pos, e[2]), default=None)
                c, r = e[2], p.kill_radius                      # zone : goutte d'eau depuis l'épave (kill_mask)
                key = best.origin if best is not None else -1 - (int(e[2][0] // 50) % 1000) * 1000 - int(e[2][1] // 50) % 1000
                self._kills[key] = (round(float(c[0]), 1), round(float(c[1]), 1), round(r, 1))
                self._zlog(t, "épave confirmée", o=key, xy=(round(float(c[0])), round(float(c[1]))), r=round(r),
                           drone=None if best is None else best.origin)
                # Second départ de la zone : là où il s'est TU, seulement si une coupure a été captée (soupçon : un voisin à
                # portée radio l'a entendu se taire d'un coup, en marche ; le mien ou diffusé par un autre). La zone part
                # juste après ce point, dans son sens de marche (la bulle orange). Sans soupçon, seule l'épave compte :
                # son dernier point « entendu » peut être loin et ancien (fausse zone rouge à 170 px, M02 nuit du 01/12).
                # Plusieurs témoins : le soupçon le plus récent (le plus près de la mort). Clé -(10**6) - origine.
                sus = [s for o, s in getattr(self, "_all_sus", ()) if best is not None and o == best.origin]
                if sus:
                    x, y, ux, uy, _ = max(sus, key=lambda s: s[4])
                    a_ = p.nocom_bubble_ahead
                    self._kills[-(10 ** 6) - best.origin] = (round(x + a_ * ux, 1), round(y + a_ * uy, 1), round(r, 1))
                    self._zlog(t, "départ au point de coupure", o=best.origin, xy=(round(x + a_ * ux), round(y + a_ * uy)),
                               témoins=len(sus))

                self._wreck.remove(e)
        known = dict(self._kills)
        dead_ids = set(self._kills)                            # drones morts annoncés (toutes clés, même écartées)
        for a in self.world.others():                          # zones annoncées par les autres
            for z in a.kills:
                k, d = z[0], tuple(z[1:])
                dead_ids.add(k)
                if k in known:
                    continue
                # même épave confirmée sous une autre clé (deux drones l'ont confirmée avant de se l'être transmise :
                # l'un connaît le drone mort, l'autre non) : un seul disque, sinon deux départs décalés agrandissent la
                # zone. Les départs au point de coupure (clé <= -10**6) ne sont pas des épaves : gardés à part.
                if k > -(10 ** 6) and any(kk > -(10 ** 6) and math.hypot(d[0] - v[0], d[1] - v[1]) < 30.0
                                          for kk, v in known.items()):
                    continue
                known[k] = d
        # suspect non résolu : interdit provisoirement devant son dernier point (au plus UN mort par zone mortelle ; le
        # poste d'observation de la vérification, verify_back en retrait, reste dehors). Il reparle : levé.
        # Disque kill_radius autour de la bulle orange : la zone mortelle réelle (90 à 120 px de côté) peut s'étendre de tous côtés
        # (M02 : le vérificateur, routé par l'autre côté d'un disque de 55 px, y est mort)
        prov = [(round(x + p.nocom_bubble_ahead * ux, 1), round(y + p.nocom_bubble_ahead * uy, 1), p.kill_radius)
                for o, (x, y, ux, uy) in getattr(self.world, "suspects", {}).items() if o not in dead_ids]
        # épave possible vue depuis 10 pas (pas encore confirmée) : prudence immédiate, je n'y vais pas (le témoin qui
        # s'approche mourait avant la confirmation). Un drone vivant passé là depuis (souvent elle-même : un drone garé
        # sans radio ressemble à une épave) : ce n'en est pas une, je l'oublie (et ne la diffuse plus)
        keep = []
        for e in self._wreck:
            why = ("preuve de vie" if self._alive_at(e[2][0], e[2][1], p.alive_px, e[0], e[1])
                   else "entrée sans radio" if self._in_nocom_entry(e[2]) else None)
            if why is None:
                keep.append(e)
            else:
                self._zlog(t, "épave possible levée", xy=(round(float(e[2][0])), round(float(e[2][1]))), règle=why)
        self._wreck = keep
        prov += [(round(float(e[2][0]), 1), round(float(e[2][1]), 1), p.kill_radius) for e in self._wreck
                 if e[1] - e[0] >= 20 and self._still(e)]
        conf = list(known.values())                    # épaves possibles diffusées par les autres : même prudence
        prov += [(x, y, p.kill_radius) for a in self.world.others() for x, y, tl in a.wrecks
                 if t - tl < 300 and all(math.hypot(x - c[0], y - c[1]) > 60.0 for c in conf)
                 and not self._alive_at(x, y, p.alive_px, tl - 20, tl) and not self._in_nocom_entry((x, y))]
        discs = sorted(set(known.values()) | set(prov))
        if discs != getattr(self.world, "blocked_discs", None) or (discs and t % 25 == 0):
            # endroits sûrs : les TRAJETS des drones (trace publiée + position) ; ils y étaient vivants. Y compris le
            # drone mort jusqu'à son dernier point entendu (limite de la zone). Seul ce qui passe DANS la zone rouge la
            # rogne ; gardé en mémoire (la trace publiée ne garde que ~300 pas) et DIFFUSÉ (état publié : safe), en ajout
            # seulement : chacun rogne avec les passages vus par tous, la zone converge vers la plus petite et ne fait
            # que rétrécir (avant : mémoire propre à chaque drone, un drone informé plus tard gardait la zone entière).
            paths = [[(x, y) for _, x, y in self._trail] + [tuple(pose.pos)]]
            for a in self.world.others():
                P = [(x, y) for _, x, y in a.trail] + [tuple(a.pos)]
                if a.origin in dead_ids and len(P) >= 2:
                    # drone mort : son trajet sûr s'arrête un peu AVANT son dernier point entendu (marge de 15 px) ;
                    # sinon le couloir sûr (30 px de large) mordait sur le début de la zone mortelle
                    q0, q1 = np.asarray(P[-2], float), np.asarray(P[-1], float)
                    L = float(np.linalg.norm(q1 - q0))
                    P[-1] = tuple(q1 - (q1 - q0) * min(15.0 / L, 1.0)) if L > 1e-6 else P[-1]
                paths.append(P)
            mem, m = self.world.kill_safe, self.world.map
            for a in self.world.others():                      # passages sûrs diffusés par les autres (et relayés)
                mem.update(a.safe)
            # « dans la zone » : la goutte d'eau ENTIÈRE (sans passages sûrs), pas la zone déjà rognée : quand la zone
            # s'agrandit (départ reçu d'un autre drone), un passage déjà fait dans la partie ajoutée compte aussi
            full = kill_mask(m, sorted(set(known.values())), ())

            def inside(q):
                ix, iy = m.world_to_cell(np.asarray(q, float))
                return full is not None and bool(full[int(ix[0]), int(iy[0])])

            r8 = lambda q: (round(float(q[0]) / 8.0) * 8.0, round(float(q[1]) / 8.0) * 8.0)
            for P in paths:
                segs = list(zip(P[:-1], P[1:])) or [(P[0], P[0])]
                for q0, q1 in segs:
                    if math.dist(q0, q1) < 60.0 and (inside(q0) or inside(q1)):
                        mem.add((r8(q0), r8(q1)))
            safe = sorted(mem)
            # confirmée : tracée précisément (goutte d'eau, murs, endroits sûrs) ; provisoire : grand cercle prudent
            conf_m = kill_mask(self.world.map, sorted(set(known.values())), safe)
            prov_m = disc_mask(self.world.map, sorted(set(prov) - set(known.values())))
            self.world.kill_mask_conf = conf_m
            self._zlog_shape(t, conf_m, prov_m, known, prov)
            self.world.kill_mask = prov_m if conf_m is None else (conf_m if prov_m is None else conf_m | prov_m)
        self.world.blocked_discs = discs
