"""Banc de l'essaim agent_slam (PLAN_CERVEAU.md, étape 8) : une partie sans fenêtre, N drones, un cerveau.

    python perf/slam/swarm_bench.py --map MapMedium02 --n 4 --steps 800
    python perf/slam/swarm_bench.py --map MapGrande01 --n 10 --steps 2000 --zones NO_COM_ZONE KILL_ZONE --brain essaim

Tous les --every pas, une ligne :
  - exploration (score du simulateur) ;
  - carte : ce que chaque drone connaît rapporté à ce que l'essaim connaît (union), moyenne et pire ; murs faux
    (cases mur à plus de 6 px d'un vrai mur), médiane et pire ;
  - radio : données par paquet (moyenne, max), données reçues ; calcul : ms/pas par drone (agent, dont radio).
Fin : sauvés, vie perdue, morts.
--rapide : même partie sans affichage ni rendu, environ deux fois plus vite (rapide.py, docs/BANC_RAPIDE.md).
"""
from __future__ import annotations

import argparse
import os
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path[:0] = [os.path.join(ROOT, "src"), os.path.join(ROOT, "perf"), os.path.dirname(os.path.abspath(__file__))]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--map", default="MapMedium02")
    ap.add_argument("--n", type=int, default=0, help="drones gardés (0 : tous)")
    ap.add_argument("--steps", type=int, default=800)
    ap.add_argument("--idle-stop", type=int, default=200, help="arrêt anticipé : tous les drones sans mission depuis "
                    "ce nombre de pas, et tous dans la zone de retour ; sinon jusqu'au bout ; 0 = jamais")
    ap.add_argument("--seed", type=int, default=7)
    ap.add_argument("--zones", nargs="*", default=[], help="NO_COM_ZONE NO_GPS_ZONE KILL_ZONE")
    ap.add_argument("--brain", default=None, help="cerveau (agent_slam/brains)")
    ap.add_argument("--every", type=int, default=200)
    ap.add_argument("--regions", action="store_true", help="mesure des régions partagées et fusionnées (regions_bench.py)")
    ap.add_argument("--walltime", type=float, default=0, help="limite de temps réel (s), pour la partie et pour "
                    "les drones ; 0 : aucune (plusieurs parties à la fois : le temps réel n'y veut rien dire)")
    ap.add_argument("--video", help="vidéo du simulateur (.mp4, lisible à la fin seulement) ; nom seul : debug_export/slam/")
    ap.add_argument("--debug-video", help="vidéo de l'écran de debug (slam_view.py) ; nom seul : debug_export/slam/. "
                    "Se remplit pendant la partie et se lit en route (MP4 fragmenté, une tranche tous les 30 images)")
    ap.add_argument("--dv-every", type=int, default=2, help="une image de debug tous les N pas")
    ap.add_argument("--bb", default="", help="boîte noire (perf/slam/bb.py), écrite à chaque partie : nom (défaut : "
                    "celui de la vidéo de debug, sinon CARTE_graineN) ; « non » : pas de boîte noire")
    ap.add_argument("--rapide", action="store_true", help="sans affichage ni rendu (rapide.py, docs/BANC_RAPIDE.md)")
    ap.add_argument("--sans-repos", action="store_true", help="avec --rapide : les drones garés redécident à chaque pas, "
                    "comme dans une vraie partie (plus lent)")
    a = ap.parse_args()
    if a.rapide and sys.platform.startswith("linux") and not os.environ.get("DISPLAY"):   # avant tout import d'arcade
        os.environ["ARCADE_HEADLESS"] = "True"
    try:
        sys.stdout.reconfigure(encoding="utf-8")
    except Exception:
        pass
    os.environ["SWARM_DEBUG"] = "0"
    os.environ["SWARM_RESCUE_ALLOW_TRUE_STATE"] = "1"
    if a.brain:
        os.environ["SLAM_BRAIN"] = a.brain
    os.chdir(ROOT)

    def out(path):                                       # nom seul : rangé avec les autres vidéos
        if not path:
            return None
        if not os.path.dirname(path):
            path = os.path.join(ROOT, "debug_export", "slam", path)
        os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
        return os.path.abspath(path)
    import numpy as np
    from bench import find_map
    from replay import grid_metrics
    from swarm_rescue.simulation.elements.sensor_disablers import ZoneType
    from swarm_rescue.simulation.gui_map.gui_sr import GuiSR
    from swarm_rescue.solutions.agent_slam.drone import SlamDrone
    import pyglet
    pyglet.options.dpi_scaling = "real"

    R = dict(t=0, truth=None, rows=[], idle=0, gui=None)
    IDLE = {"idle", "home"}          # missions sans tâche (agent_slam/missions.py)

    class Probe(SlamDrone):
        def control(self):
            cmd = super().control()
            self._cmd_bb = list(cmd.values()) if isinstance(cmd, dict) else cmd
            if self is live()[0]:
                R["t"] += 1
                if R["t"] % a.every == 0:
                    checkpoint()
                ds = live()
                all_idle = bool(ds) and all(getattr(d._brain.brain, "state", d._brain.kind) in IDLE
                                            and not getattr(d._brain, "_carrying", False) for d in ds)
                all_parked = all_idle and all(d._brain.nav.goal is None and getattr(d._brain, "_yield", None) is None
                                                 and getattr(d._brain, "_yield_back", None) is None
                                                 and (getattr(d._brain, "kind", None) != "home"     # qui rentre : garé
                                                      or getattr(d._brain, "parked", True)) for d in ds)  # (pas en approche)
                # Arrêt anticipé seulement quand plus rien ne peut changer le score : tous les vivants DANS la zone de
                # retour (capteur officiel), sans tâche ni manœuvre. Sinon la partie va au bout de ses pas, comme une
                # vraie : avant, un arrêt « tous sans mission depuis 700 pas » comptait dehors un drone encore en file.
                all_in = all(bool(getattr(d, "is_inside_return_area", False)) for d in ds)
                R["idle"] = R["idle"] + 1 if all_parked and all_in else 0
                R["idle_any"] = R.get("idle_any", 0) + 1 if all_idle and all_in else 0
                if a.idle_stop and (R["idle"] >= a.idle_stop or R["idle_any"] >= a.idle_stop + 500) \
                        and R["gui"] is not None and not R["gui"]._terminate:
                    print(f"ARRET ANTICIPE pas {R['t']} : tous dans la zone de retour, sans mission", flush=True)
                    checkpoint()
                    R["gui"]._terminate = True
            return cmd

    def live():
        return [d for d in the_map.drones if not d.is_dead and d._brain is not None]

    def checkpoint():
        ds = live()
        if R["truth"] is None:
            img = the_map.explored_map._map_playground
            if img is None:
                return
            img = img[..., 0] if img.ndim == 3 else img
            R["truth"] = dict(walls=(img < 128), map=a.map, size=np.array(the_map._size_area))
        G = [d._brain.slam.render_map() for d in ds]
        K = [np.abs(g.L) > 0.5 for g in G]
        U = np.logical_or.reduce(K)
        share = [k.sum() / max(U.sum(), 1) for k in K]
        p = ds[0]._brain.p
        fausses = [grid_metrics(R["truth"], g, p)["fausses"] for g in G]
        st = [d._brain.net.stats for d in ds]
        byt = sum(s["items_envoyes"] for s in st) / max(sum(s["paquets"] for s in st), 1)
        mx = max(s["max_items"] for s in st)
        rec = sum(s["recus"] for s in st)
        ms = np.mean([np.mean(d.ms[-a.every:]) for d in ds])
        cms = np.mean([np.mean(d._brain.comm_ms[-a.every:]) if d._brain.comm_ms else 0.0 for d in ds])
        # paires reliées par la radio (directement ou par relais, d'après qui entend qui) : part des sous-cartes de j
        # que i a reçues, et à la version du moment ; une paire reliée devrait tout avoir, au délai près
        idx = {d._brain.me: k for k, d in enumerate(ds)}
        comp = list(range(len(ds)))
        def find(x):
            while comp[x] != x:
                x = comp[x]
            return x
        for k, d in enumerate(ds):
            for q in d._brain.net.neighbors(R["t"]):
                if q in idx:
                    comp[find(k)] = find(idx[q])
        has, cur, n_sub = [], [], 0
        for i, di in enumerate(ds):
            for j, dj in enumerate(ds):
                if i == j or find(i) != find(j):
                    continue
                subs = [sm for sm in dj._brain.slam.submaps.all if sm.finished and not getattr(sm, "redundant", False)]
                if not subs:
                    continue
                rem = di._brain.slam.remote
                has.append(np.mean([(dj._brain.me, sm.id) in rem for sm in subs]))
                n_sub += len(subs)
        linked = f"reliés : sous-cartes reçues {100 * np.mean(has):3.0f} % (pire {100 * min(has):3.0f} %)" if has else "reliés : aucune paire"
        expl = the_map.explored_map.score() if hasattr(the_map.explored_map, "score") else float("nan")
        row = (f"pas {R['t']:5d} | explo {100 * expl:5.1f} % | carte connue / essaim : moy {100 * np.mean(share):3.0f} %"
               f" pire {100 * min(share):3.0f} % | murs faux méd {100 * np.median(fausses):4.1f} % pire "
               f"{100 * max(fausses):4.1f} % | {linked} | paquet {byt:5.1f} données max {mx} | reçus {rec} | {ms:5.1f} ms/pas/drone "
               f"(radio {cms:4.2f})")
        states = {}
        for d in ds:
            k = getattr(d._brain.brain, "state", d._brain.kind)
            states[k] = states.get(k, 0) + 1
        row += " | " + " ".join(f"{k} {v}" for k, v in sorted(states.items()))
        print(row, flush=True)
        R["rows"].append(row)
        if a.regions:
            import regions_bench
            r = regions_bench.row(ds, find, R["truth"], p, R["t"])
            print(r, flush=True)
            R["rows"].append(r)
            if R["t"] % a.every == 0:
                regions_bench.png(ds, R["truth"], p, out(f"regions_{a.map}_pas{R['t']}.png"))

    the_map = find_map(a.map)(drone_type=Probe, zones_config=tuple(ZoneType[z] for z in a.zones), seed=a.seed)
    off_steps, off_wall = the_map._max_timestep_limit, the_map._max_walltime_limit
    if a.steps > 0:
        the_map._max_timestep_limit = a.steps
    the_map._max_walltime_limit = a.walltime or None
    for d in the_map.drones:                             # les drones ont lu les limites à la construction de la carte
        d._t_limit, d._wall_limit = the_map._max_timestep_limit, the_map._max_walltime_limit
        d.USE_WALLTIME = bool(a.walltime)
    if a.n:
        for d in list(the_map.drones)[a.n:]:
            the_map.playground.remove(d, definitive=True)
    dv, bb = None, None
    if a.bb != "non":                                    # boîte noire : après tous les drones de chaque pas
        from bb import BlackBox
        stem = a.bb or (os.path.splitext(os.path.basename(a.debug_video))[0] if a.debug_video else f"{a.map}_graine{a.seed}")
        bb = BlackBox(out(stem + ".bb.jsonl"), the_map, carte=a.map, graine=a.seed, zones=a.zones,
                      cerveau=a.brain or "défaut", pas_max=the_map._max_timestep_limit)
    upd_bb = the_map.explored_map.update_drones
    R["last_rescue"] = 0
    R["prev_rescued"] = 0

    def upd_all(drones):
        upd_bb(drones)
        g = R.get("gui")
        if g is not None:
            rn = int(getattr(g, "_rescued_number", getattr(g, "rescued_number", 0)))
            if rn > R["prev_rescued"]:
                R["prev_rescued"] = rn
                R["last_rescue"] = R["t"]
        if bb is not None and R["t"] > 0:
            bb.step(R["t"], list(the_map.drones))
        elif bb is not None:
            bb.start(list(the_map.drones))
    the_map.explored_map.update_drones = upd_all
    if a.debug_video:                                    # après tous les drones de chaque pas (comme record_debug.py)
        from slam_view import Recorder
        em = the_map.explored_map
        explo = {"t": -10 ** 9, "v": 0.0}

        def info():                                      # score du simulateur : ~90 ms, refait tous les 50 pas
            if R["t"] - explo["t"] >= 50:
                explo["t"], explo["v"] = R["t"], em.score()
            return f"explo {100 * explo['v']:.1f} %"
        dv = Recorder(the_map, out(a.debug_video), a.dv_every, info=info)
        upd0 = em.update_drones

        def upd(drones):
            upd0(drones)
            dv.step(R["t"], list(the_map.drones))
        em.update_drones = upd
    if a.rapide:
        from rapide import Boucle
        gui = Boucle(the_map, the_map._max_timestep_limit, repos=not a.sans_repos)
    else:
        gui = GuiSR(the_map=the_map, draw_interactive=False, headless=True,
                    filename_video_capture=out(a.video))
    R["gui"] = gui
    the_map.explored_map.reset()
    hp0 = sum(d.drone_health for d in the_map.drones)
    t0 = time.time()
    gui.run()
    if dv is not None:
        print(dv.close(R["t"]))
    hp = sum(d.drone_health for d in the_map.drones)
    dead = sum(d.is_dead for d in the_map.drones)
    rescued = int(getattr(gui, "rescued_number", 0))
    total = int(getattr(the_map, "number_wounded_persons", 0)) or len(the_map._wounded_persons)   # la liste garde les sauvés
    from swarm_rescue.simulation.reporting.score_manager import ScoreManager
    sm = ScoreManager(number_drones=len(the_map.drones), max_timestep_limit=off_steps,
                      max_walltime_limit=off_wall, total_number_wounded_persons=total)
    explo_pct = 100.0 * (the_map.explored_map.score() if hasattr(the_map.explored_map, "score") else 0.0)
    health_ret = 100.0 * the_map.compute_score_health_returned() if hasattr(the_map, "compute_score_health_returned") else 0.0
    full_t = getattr(gui, "_full_rescue_timestep", 0) or (R["last_rescue"] if rescued >= total and total > 0 else off_steps)
    sc, pr, st = sm.compute_score(rescued, explo_pct, health_ret, full_t if full_t else off_steps)
    hands = [(i, getattr(d._brain, "hand", None)) for i, d in enumerate(the_map.drones) if d._brain is not None]
    sides = {i: [(t, w) for t, w in h.log if isinstance(w, str) and w.split()[0] in ("côté", "bascule", "devant")]
             for i, h in hands if h is not None and getattr(h, "side", "") == "auto"}
    if sides:                                            # côté du blessé porté (SLAM_CARRY_SIDE=auto, carry_side.py)
        print(f"COTE : bascules {sum(h.n_flip for _, h in hands if h is not None)} ; "
              + " ; ".join(f"d{i} {v}" for i, v in sides.items() if v), flush=True)
    print(f"SCORE OFFICIEL : {sc:.2f} (sauvés {pr:.1f}%, explo {explo_pct:.1f}%, santé rendue {health_ret:.1f}%, "
          f"vitesse {st:.1f}%, dernier sauvetage pas {R['last_rescue']})", flush=True)
    print(f"RESULTAT {a.map} {' '.join(a.zones) or 'sans zones'}, {a.n or len(the_map.drones)} drones, cerveau "
          f"{a.brain or 'défaut'} : {R['t']} pas en {time.time() - t0:.0f} s, sauvés {rescued}/{total}, vie perdue "
          f"{hp0 - hp}, morts {dead}")
    if bb is not None:
        print(bb.close(pas=R["t"], sauves=rescued, total=total, vie_perdue=hp0 - hp, morts=dead,
                       score=round(sc, 2), explo=round(explo_pct, 1), sante_rendue=round(health_ret, 1),
                       vitesse=round(st, 1), dernier_sauvetage=R["last_rescue"]), flush=True)
        try:                                             # temps perdu en bouchons (les chocs ne les voient pas)
            import bouchons
            B = bouchons.analyse(bb.path)
            far = [e for e in B["episodes"] if e["len"] >= B["min_len"] and not e["base"]]
            print(f"BOUCHONS (bouchons.py) : pas-drone en bouchon {B['jam']} (porteurs {B['jam_carry']}), hors base "
                  f"{sum(e['steps'] for e in far)} en {len(far)} épisodes (plus long {max((e['len'] for e in far), default=0)} pas), "
                  f"contacts sans pv drone-drone {B['c_dd']} / drone-blessé porté {B['c_dw']}", flush=True)
        except Exception as e:
            print(f"bouchons.py : {e}")


if __name__ == "__main__":
    main()
