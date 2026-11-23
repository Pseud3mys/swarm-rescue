"""Pourquoi les drones changent de rôle : trace de chaque replanification (sans fenêtre).

    python perf/trace_replans.py --steps 600 --seed 7
    python perf/trace_replans.py --steps 600 --only FOLLOW RELAY      # transitions entre ces rôles seulement

Par changement de mission (type ou cible > 40 px) : pas, drone, raison du replan (period, wounded-change, stuck,
blocked, leader-changed, conflict ...), source (team = plan d'équipe, fallback = choix individuel), ancien -> nouveau,
et composition du plan d'équipe de CE drone (nb meneurs / relais / suiveurs / blessés / base, taille du réseau).
Résumé final : changements par raison et par transition.
"""
from __future__ import annotations

import argparse
import functools
import math
import os
import sys
from collections import Counter

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "src"))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--map", default="MapMedium02")
    ap.add_argument("--steps", type=int, default=600)
    ap.add_argument("--seed", type=int, default=7)
    ap.add_argument("--zones", nargs="*", default=[])
    ap.add_argument("--set", action="append", default=[])
    ap.add_argument("--only", nargs="*", default=[])
    ap.add_argument("--comms", action="append", default=[], metavar="CHAMP=VAL",
                    help="surcharge d'un champ de comms.GossipConfig (ex. meta_period=1)")
    ap.add_argument("--quiet", action="store_true", help="résumé seulement")
    a = ap.parse_args()
    os.environ["SWARM_DEBUG"] = "0"
    os.chdir(ROOT)
    import swarm_rescue.solutions.drone as drone_mod
    from swarm_rescue.solutions.swarm.config import Params
    from swarm_rescue.solutions.swarm import brain as brain_mod
    from bench import find_map
    ov = {k: (v if isinstance(getattr(Params(), k), str) else type(getattr(Params(), k))(float(v)))
          for k, v in (kv.split("=", 1) for kv in a.set)}
    drone_mod.Params = functools.partial(Params, **ov)
    if a.comms:
        from swarm_rescue.solutions.swarm import comms as comms_mod
        for kv in a.comms:
            k, v = kv.split("=")
            f = comms_mod.GossipConfig.__dataclass_fields__[k]
            f.default = type(f.default)(float(v))
        comms_mod.GossipConfig.__init__.__defaults__ = tuple(
            comms_mod.GossipConfig.__dataclass_fields__[n].default for n in comms_mod.GossipConfig.__dataclass_fields__)

    B = brain_mod.Brain
    reason0, replan0, refresh0 = B._replan_reason, B._replan, B._refresh_explore
    rows = []

    def reason(self, *args, **kw):
        r = reason0(self, *args, **kw)
        if r is not None:
            self._dbg_reason = r
        return r

    def snap(self):
        m = self.mission
        return (m.kind.name, None if m.target is None else (round(m.target[0]), round(m.target[1])), m.peer)

    def record(self, t, before, why):
        after = snap(self)
        moved = (before[1] is None) != (after[1] is None) or (
            before[1] is not None and math.dist(before[1], after[1]) > 40)
        if before[0] == after[0] and not moved:
            return
        plan = self.team.last
        comp = Counter(plan.roles.values()) if plan is not None and plan.t == t else None
        rows.append((t, self.me, why, getattr(self, "mission_src", ""), before, after,
                     dict(comp) if comp else None, len(plan.roles) if plan is not None and plan.t == t else None))

    def replan(self, t, pose, f):
        before = snap(self)
        why = getattr(self, "_dbg_reason", "?")
        self._dbg_reason = "?"
        replan0(self, t, pose, f)
        record(self, t, before, why)

    def refresh(self, t, pose, f):
        before = snap(self)
        self._dbg_explore = None
        refresh0(self, t, pose, f)
        d = self._dbg_explore
        if d is None:
            why = "refresh:autre"                # blessé proche pris, plus de frontière, dépose ...
        elif d["n_lane"] == 0:
            why = "refresh:voie-finie"           # plus aucune frontière à moins de lane_sticky_radius de ma cible
        elif d["cur_claim"] and not d["best_claim"]:
            why = "refresh:voie-reservee"        # ma voie est visée par un autre meneur (claim_penalty)
        elif not d["kept"]:
            why = "refresh:moins-cher"           # une autre frontière bat la mienne malgré l'hystérésis
        else:
            why = "refresh:meme-voie"            # même voie, la frontière a reculé de > 40 px
        record(self, t, before, why)

    resolve0 = B._resolve_conflicts
    CONFL = []

    def resolve(self, t, pose):
        before = self.mission
        win, bid = None, float("nan")
        from swarm_rescue.solutions.swarm import tasks as tk   # règle unique : qui tient ma tâche mieux que moi
        tid = self._task if self.p.alloc_mode == "tasks" else self._my_task()
        if tid:
            bid = self._bid(pose)
            h = tk.claims(self.world.others(), self.me, t, self.p.lease).get(tid)
            win = None if tk.mine(tid, bid, self.me, h, True, self.p.claim_margin) else h
        resolve0(self, t, pose)
        if win is not None or (self.mission is not before and self.mission.kind.name == "IDLE"):
            CONFL.append((t, self.me, before.kind.name, before.target and tuple(round(v) for v in before.target),
                          round(bid) if bid == bid else None,
                          win and (win.origin, win.mission.kind.name, round(win.bid), t - win.t)))

    B._replan_reason, B._replan, B._refresh_explore, B._resolve_conflicts = reason, replan, refresh, resolve

    from swarm_rescue.simulation.elements.sensor_disablers import ZoneType
    from swarm_rescue.simulation.gui_map.gui_sr import GuiSR
    from swarm_rescue.solutions.drone import SwarmDrone
    import pyglet
    pyglet.options.dpi_scaling = "real"
    the_map = find_map(a.map)(drone_type=SwarmDrone, zones_config=tuple(ZoneType[z] for z in a.zones), seed=a.seed)
    the_map._max_timestep_limit = a.steps
    gui = GuiSR(the_map=the_map, draw_interactive=False, headless=True)
    the_map.explored_map.reset()
    em = the_map.explored_map
    upd0 = em.update_drones
    C = Counter()                     # mesures de cohérence (tous les 5 pas)
    GUI, RESCUES = {}, []
    AGES = {"trop": [], "manque": []}
    DMIN = []
    dup_log = []

    def components(ds):
        """Vrai réseau radio (simulateur) : composantes connexes."""
        idx = {id(d): d._brain.me for d in ds}
        adj = {d._brain.me: set() for d in ds}
        for d in ds:
            if d.communicator_is_disabled():
                continue
            for c in d.communicator.comms_in_range:
                o = c.agent
                if id(o) in idx and not o.removed and not o.communicator_is_disabled():
                    adj[idx[id(d)]].add(idx[id(o)])
                    adj[idx[id(o)]].add(idx[id(d)])
        comp, seen = {}, set()
        for s0 in adj:
            if s0 in seen:
                continue
            stack, part = [s0], set()
            while stack:
                u = stack.pop()
                if u in part:
                    continue
                part.add(u)
                stack += list(adj[u] - part)
            seen |= part
            for u in part:
                comp[u] = part
        return comp

    def consistency(drones):
        upd0(drones)
        g = GUI.get("gui")
        if g is not None and g._rescued_number != GUI.get("n", 0):
            GUI["n"] = g._rescued_number
            RESCUES.append(drones[0]._t if drones else -1)
        ds = [d for d in drones if getattr(d, "_brain", None) is not None and not d.removed]
        if not ds or ds[0]._t % 5:
            return
        t = ds[0]._t
        comp = components(ds)
        mine = {d._brain.me: d._brain.mission for d in ds}
        for d in ds:
            b = d._brain
            plan = b.team.last
            if plan is None or t - plan.t > 30:
                C["plan_absent_ou_vieux"] += 1
                continue
            C["plans"] += 1
            true_n = len(comp[b.me])
            C["n_plan<n_vrai"] += len(plan.roles) < true_n
            C["n_plan>n_vrai"] += len(plan.roles) > true_n
            members = set(plan.component) if plan.component else set(plan.roles)
            pos = {x._brain.me: x.true_position() for x in ds}
            for o in members - comp[b.me]:            # en trop : cru dans mon réseau, n'y est pas
                a = b.world.agents.get(o)
                age = t - a.t if a is not None else -1
                C["trop"] += 1
                C["trop_age>10"] += age > 10
                AGES["trop"].append(age)
            for o in comp[b.me] - members:            # manquant : dans mon réseau réel, absent du plan
                a = b.world.agents.get(o)
                age = t - a.t if a is not None else 9999
                C["manque"] += 1
                AGES["manque"].append(age)
                dmin = min(math.dist(pos[o], pos[x]) for x in members if x in pos) if members else -1
                DMIN.append(dmin)
                C["manque_busy"] += (o in b.world.agents and b.world.agents[o].mission.kind.name in ("CARRY", "RECEIVE", "DROP"))
            for o, m in plan.missions.items():
                if o == b.me or o not in mine:
                    continue
                C["paires"] += 1
                if m.kind != mine[o].kind:
                    C["desaccord_role"] += 1
        exp = [(d._brain.me, d._brain.mission.target) for d in ds
               if d._brain.mission.kind.name == "EXPLORE" and d._brain.mission.target is not None]
        for i in range(len(exp)):
            for j in range(i + 1, len(exp)):
                if math.dist(exp[i][1], exp[j][1]) < 150:
                    C["voies_en_double"] += 1
                    dup_log.append((t, exp[i][0], exp[j][0], comp[exp[i][0]] is comp[exp[j][0]]))
        C["instants"] += 1
        C["reseaux_vrais"] += len({id(v) for v in comp.values()})

    em.update_drones = consistency
    GUI["gui"] = gui
    gui.run()

    by_reason, by_trans = Counter(), Counter()
    for t, me, why, src, b, af, comp, n in rows:
        tr = (b[0], af[0]) if b[0] != af[0] else (b[0], "cible")
        if a.only and not (b[0] in a.only and af[0] in a.only):
            continue
        by_reason[why] += 1
        by_trans[tr] += 1
        if not a.quiet:
            print(f"t={t:4d} D{me} {why:15s} {src:8s} {b[0]}{b[1]}p{b[2]} -> {af[0]}{af[1]}p{af[2]}  plan={comp} n={n}")
    print("\nPAR RAISON :", dict(by_reason.most_common()))
    print("PAR TRANSITION :", dict(by_trans.most_common(12)))
    print("TOTAL", sum(by_reason.values()))
    print("CONFLITS (t, perdant, sa tâche, cible, son enchère, gagnant (id, tâche, enchère, âge)) :")
    for c in CONFL[:30]:
        print("  ", c)
    print("SAUVETAGES aux pas :", RESCUES, "| conflits :", len(CONFL))
    n = max(C["instants"], 1)
    print(f"\nCOHERENCE (tous les 5 pas, {C['instants']} instants) :")
    print(f"  réseaux radio réels en moyenne : {C['reseaux_vrais'] / n:.2f}")
    print(f"  plans vus : {C['plans']} ; plan plus petit que le vrai réseau : {C['n_plan<n_vrai']} ; "
          f"plus grand : {C['n_plan>n_vrai']} ; absent / > 30 pas : {C['plan_absent_ou_vieux']}")
    print(f"  rôle donné à un autre par MON plan != rôle qu'il suit : {C['desaccord_role']} / {C['paires']} "
          f"({100 * C['desaccord_role'] / max(C['paires'], 1):.0f} %)")
    import numpy as np
    for k in ("trop", "manque"):
        A = np.array(AGES[k]) if AGES[k] else np.zeros(1)
        print(f"  drones {k} dans un plan : {C[k]} ; âge de leur état (pas) : médiane {np.median(A):.0f}, "
              f"p90 {np.percentile(A, 90):.0f}")
    print(f"  manquants qui portent / déposent (exclus volontairement) : {C['manque_busy']}")
    if DMIN:
        D = np.array(DMIN)
        print(f"  manquants : distance réelle au plus proche membre du plan : médiane {np.median(D):.0f} px, "
              f"p90 {np.percentile(D, 90):.0f}")
    same = sum(1 for x in dup_log if x[3])
    late = sum(1 for x in dup_log if x[0] >= 100)
    print(f"  paires de meneurs à < 150 px : {C['voies_en_double']} (même réseau : {same} ; après t=100 : {late}) ; "
          f"ex. {[x for x in dup_log if x[0] >= 100][:6]}")


if __name__ == "__main__":
    main()
