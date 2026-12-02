"""Vidéo de l'ÉCRAN DE DEBUG (SwarmDebugView rendu hors écran, tous les panneaux redessinés à chaque image) +
journal des missions / cibles (hésitations) + événements « libre écrit dans un vrai mur ».

    python perf/record_debug.py --seed 7 --steps 1000 --out debug_export/videos
    python perf/record_debug.py --set sm_trim=0 --set int_move_px=0 --set int_max_period=0 --set rot_drift_deg=1e9 \
        --tag avant                                   # même partie avec les anciens réglages

Sorties dans --out : debug_<tag>_seed<N>.avi (MJPG, 30 im/s, une image tous les --every pas),
log_<tag>_seed<N>.json (missions : [t, drone, mission, cible, vraie position] à chaque changement ; wall_events).
En-tête de chaque image : pas, et drones dont le cap estimé est faux de plus de 5°. Analyse : perf/hesitations.py.
"""
from __future__ import annotations

import argparse
import functools
import json
import math
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "src"))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))


def draw_zones(view, the_map, zones) -> None:
    """Zones actives de la carte (vérité terrain, pour référence) en rectangles sur la grande vue du debug :
    jaune = sans communication, gris = sans GPS, rouge = mortelle."""
    import pyqtgraph as pg
    from PySide6.QtWidgets import QGraphicsRectItem
    from swarm_rescue.simulation.elements.sensor_disablers import KillZone, NoComZone, NoGpsZone
    style = {NoComZone: ("NO_COM_ZONE", (200, 170, 0)), NoGpsZone: ("NO_GPS_ZONE", (120, 120, 120)),
             KillZone: ("KILL_ZONE", (220, 0, 0))}
    for name, z in vars(the_map).items():
        st = style.get(type(z))
        # _kill_zone -> _kill_zone_pos ; zones numérotées (finales 2025-26) : _no_com_zone_1 -> _no_com_zone_pos_1
        base, _, num = name.rpartition("_")
        pos = getattr(the_map, name + "_pos", None) or (getattr(the_map, f"{base}_pos_{num}", None) if num.isdigit() else None)
        if st is None or pos is None or (st[0] not in zones and not name.startswith("_test_")):
            continue
        (x, y), _ = pos
        w, h = z.texture.width, z.texture.height
        r = QGraphicsRectItem(x - w / 2, y - h / 2, w, h)
        r.setPen(pg.mkPen(st[1], width=2.5))
        r.setBrush(pg.mkBrush(*st[1], 40))
        r.setZValue(50)
        view._big.plot.addItem(r)


def _bb_collect(BB, drones, t, a) -> None:
    """Une ligne par drone : vérité terrain (position, cap, santé, mort) + instantané interne (brain.bb)."""
    import numpy as np
    for i, d in enumerate(drones):
        b = getattr(d, "_brain", None)
        row = {"t": t, "drone": i, "dead": bool(d.is_dead or d.removed), "health": float(d.drone_health)}
        if not row["dead"]:
            tp = d.true_position()
            row.update(true_x=float(tp[0]), true_y=float(tp[1]), true_th=float(d.true_angle()),
                       grasped=len(d.grasped_wounded_persons()))
        if b is not None and getattr(b, "bb", None) is not None and not row["dead"]:
            row.update(b.bb)
        BB["rows"].append(row)
    if a.bb_lidar and t % a.bb_lidar == 0:
        L = []
        for d in drones:
            v = d.lidar_values() if not (d.is_dead or d.removed) else None
            L.append(np.asarray(v, np.float16) if v is not None else np.full(181, np.nan, np.float16))
        BB["lidar"].append(np.stack([x[:181] if x.size >= 181 else np.pad(x, (0, 181 - x.size)) for x in L]))
        BB["lidar_t"].append(t)
    if a.bb_map and t % a.bb_map == 0:
        b0 = next((d._brain for d in drones if getattr(d, "_brain", None) is not None and not d.is_dead), None)
        if b0 is not None:
            BB["maps"].append(np.clip(b0.world.map.view(), -127, 127).astype(np.int8))
            BB["maps_t"].append(t)
        if getattr(a, "bb_maps_all", False):           # carte de CHAQUE drone + son vecteur de versions de carte
            V, K = [], []                              # (retard de carte : known[o] d'un drone < known[o] de l'origine o)
            for d in drones:
                b = getattr(d, "_brain", None)
                if b is None or d.is_dead or d.removed:
                    V.append(None)
                    K.append(np.full(16, -1, np.int64))
                    continue
                V.append(np.clip(b.world.map.view(), -127, 127).astype(np.int8))
                K.append(np.asarray(b.world.map.known, np.int64)[:16])
            shp = next((v.shape for v in V if v is not None), None)
            if shp is not None:
                BB["maps_all"].append(np.stack([v if v is not None else np.zeros(shp, np.int8) for v in V]))
                BB["known_all"].append(np.stack(K))
                BB["maps_all_t"].append(t)


def _bb_save(BB, path) -> None:
    """Colonnes : nombres en float32 (NaN si absent), chaînes en codes + vocabulaire (<nom>__vocab)."""
    import numpy as np
    rows = BB["rows"]
    keys = sorted({k for r in rows for k in r})
    out = {}
    for k in keys:
        vals = [r.get(k) for r in rows]
        if any(isinstance(v, str) for v in vals):
            vocab = sorted({v for v in vals if isinstance(v, str)})
            idx = {v: j for j, v in enumerate(vocab)}
            out[k] = np.array([idx.get(v, -1) if isinstance(v, str) else -1 for v in vals], np.int16)
            out[k + "__vocab"] = np.array(vocab)
        else:
            out[k] = np.array([np.nan if v is None else float(v) for v in vals], np.float32)
    if BB.get("step_s"):
        out["step_s"] = np.array(BB["step_s"], np.float32)    # pas 2.. (le 1er n'a pas de durée mesurée)
    if BB["lidar"]:
        out["lidar"] = np.stack(BB["lidar"])
        out["lidar_t"] = np.array(BB["lidar_t"], np.int32)
    if BB["maps"]:
        shp = min(m.shape[0] for m in BB["maps"]), min(m.shape[1] for m in BB["maps"])
        out["map_d0"] = np.stack([m[:shp[0], :shp[1]] for m in BB["maps"]])
        out["map_t"] = np.array(BB["maps_t"], np.int32)
    if BB.get("maps_all"):                             # --bb-maps-all : (instantané, drone, ix, iy), (instantané, drone, origine)
        out["maps_all"] = np.stack(BB["maps_all"])
        out["known_all"] = np.stack(BB["known_all"])
        out["maps_all_t"] = np.array(BB["maps_all_t"], np.int32)
    np.savez_compressed(path, **out)


class FfmpegWriter:
    """Vidéo H.264 par ffmpeg (processus à part, la simulation n'attend pas l'encodage) : ~40 fois plus légère que le MJPG.
    MP4 fragmenté : lisible pendant l'enregistrement, et jusqu'au dernier fragment si la partie est coupée."""

    def __init__(self, exe, path, size, fps=30):
        import subprocess
        self.p = subprocess.Popen(
            [exe, "-v", "error", "-y", "-f", "rawvideo", "-pix_fmt", "bgr24", "-s", f"{size[0]}x{size[1]}", "-r", str(fps),
             "-i", "-", "-c:v", "libx264", "-preset", "veryfast", "-crf", "23", "-pix_fmt", "yuv420p", "-g", "30",
             "-threads", "2", "-movflags", "+frag_keyframe+empty_moov+default_base_moof", "-flush_packets", "1", path],
            stdin=subprocess.PIPE)

    def write(self, frame) -> None:
        self.p.stdin.write(frame.tobytes())

    def release(self) -> None:
        self.p.stdin.close()
        self.p.wait()


def open_video(stem, size):
    """H.264 (.mp4) si ffmpeg est installé, sinon MJPG (.avi) comme avant."""
    import shutil
    import cv2
    exe = shutil.which("ffmpeg")
    if exe and size[0] % 2 == 0 and size[1] % 2 == 0:
        return FfmpegWriter(exe, stem + ".mp4", size)
    return cv2.VideoWriter(stem + ".avi", cv2.VideoWriter_fourcc(*"MJPG"), 30, size)


def _timing(TM) -> dict:
    """Temps par pas (s) : moyenne, p90, max, part > 0,2 s (5 pas/s : 2700 pas en 540 s), découpage moyen (ms)."""
    import numpy as np
    st = np.array(TM["steps"] or [0.0])
    n = max(len(TM["steps"]), 1)
    parts = {k: round(1000.0 * v / n, 1) for k, v in TM["parts"].items()}
    parts["sim"] = round(1000.0 * (st.sum() - sum(TM["parts"].values())) / n, 1)
    return dict(total_s=round(float(st.sum()), 1), mean_s=round(float(st.mean()), 3),
                p90_s=round(float(np.percentile(st, 90)), 3), max_s=round(float(st.max()), 3),
                over_02=round(float((st > 0.2).mean()), 3), ms=parts)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--map", default="MapMedium02")
    ap.add_argument("--steps", type=int, default=1000)
    ap.add_argument("--seed", type=int, default=7)
    ap.add_argument("--zones", nargs="*", default=[])
    ap.add_argument("--set", action="append", default=[], metavar="PARAM=VAL")
    ap.add_argument("--every", type=int, default=2, help="une image tous les N pas")
    ap.add_argument("--no-video", action="store_true", help="journal et résumé seulement (beaucoup plus rapide)")
    ap.add_argument("--sim-video", action="store_true", help="vidéo normale du simulateur en plus (drones, carte, comme à "
                    "l'écran) : <out>/sim_<tag>_seed<s>.mp4")
    ap.add_argument("--idle", type=int, default=200, help="arrêt quand tous les drones vivants sont rentrés dans la zone "
                    "de retour et que rien ne progresse pendant N pas (0 : jamais, la partie va jusqu'à sa limite)")
    ap.add_argument("--tag", default="run")
    ap.add_argument("--bb", action="store_true", help="boîte noire : état interne de chaque drone à chaque pas (bb_*.npz)")
    ap.add_argument("--bb-lidar", type=int, default=5, help="lidar complet tous les N pas (0 = jamais)")
    ap.add_argument("--bb-map", type=int, default=250, help="carte de D0 tous les N pas (0 = jamais)")
    ap.add_argument("--bb-maps-all", action="store_true", help="boîte noire : carte et versions de carte de CHAQUE "
                    "drone aux mêmes pas que --bb-map (retard / divergence des cartes entre drones)")
    ap.add_argument("--comm-range", type=float, default=-1.0,
                    help="portée radio des drones en px (simulateur : 250) ; 0 = infinie (tous reliés, sauf dans une "
                         "zone sans radio : l'enlever de --zones pour un réseau toujours connecté) ; -1 = inchangée")
    ap.add_argument("--out", default="debug_export/videos")
    a = ap.parse_args()
    os.environ["SWARM_DEBUG"] = "0"
    os.environ["QT_QPA_PLATFORM"] = "offscreen"
    os.environ.setdefault("QT_QPA_FONTDIR", r"C:\Windows\Fonts")
    os.chdir(ROOT)
    os.makedirs(a.out, exist_ok=True)
    import cv2
    import numpy as np
    import swarm_rescue.solutions.drone as drone_mod
    from swarm_rescue.solutions.swarm.config import Params
    from bench import find_map

    ov = {}
    for kv in a.set:
        k, v = kv.split("=", 1)
        cur = getattr(Params(), k)
        if isinstance(cur, bool):                      # True / False / 1 / 0
            ov[k] = v.strip().lower() in ("1", "true", "vrai", "oui", "yes")
        else:
            ov[k] = v if isinstance(cur, str) else type(cur)(float(v))
    drone_mod.Params = functools.partial(Params, **ov)
    from swarm_rescue.simulation.elements.sensor_disablers import ZoneType
    from swarm_rescue.simulation.gui_map.gui_sr import GuiSR
    from swarm_rescue.solutions.drone import SwarmDrone
    from swarm_rescue.solutions.debug_view import SwarmDebugView
    import pyglet
    pyglet.options.dpi_scaling = "real"

    the_map = find_map(a.map)(drone_type=SwarmDrone, zones_config=tuple(ZoneType[z] for z in a.zones), seed=a.seed)
    if a.comm_range >= 0.0:                            # essai : portée radio modifiée (None = infinie, communicator.py)
        for d in the_map.drones:
            d.communicator._transmission_range = a.comm_range or None
    OFF_STEPS, OFF_WALL = the_map._max_timestep_limit, the_map._max_walltime_limit   # limites officielles (score)
    if a.steps > 0:                                    # 0 : limite de la carte (fin de partie)
        the_map._max_timestep_limit = a.steps
    the_map._max_walltime_limit = 10 ** 9              # pas de limite de temps réel : la vidéo ralentit le calcul ;
    # la coupure officielle (OFF_WALL s) est notée à part : pas où elle serait tombée + score à ce moment-là
    import time as _time
    from swarm_rescue.simulation.reporting.score_manager import ScoreManager
    SM = ScoreManager(number_drones=the_map.number_drones, max_timestep_limit=OFF_STEPS,
                      max_walltime_limit=OFF_WALL, total_number_wounded_persons=the_map.number_wounded_persons)

    def official(rescued, explo, health, full_t):
        sc, pr, st = SM.compute_score(rescued, explo, health, full_t if full_t else OFF_STEPS)
        return dict(final=round(sc, 2), rescued_pct=round(pr, 1), explo=round(explo, 1), health_ret=round(health, 1),
                    time_score=round(st, 1))
    BB = {"rows": [], "lidar": [], "lidar_t": [], "maps": [], "maps_t": [], "maps_all": [], "known_all": [],
          "maps_all_t": []}
    TM = {"wall": 0.0, "steps": [], "drones": [], "parts": {}, "prev": None, "t_out": None, "cut": None}
    em = the_map.explored_map
    upd0 = em.update_drones
    S = {"t": 0, "view": None, "vw": None, "wall": None}
    miss, last, events, reported, therr = [], {}, [], {}, {}

    def grab(win):
        from PySide6.QtGui import QImage
        img = win.grab().toImage().convertToFormat(QImage.Format.Format_RGB888)
        w, h, bpl = img.width(), img.height(), img.bytesPerLine()
        arr = np.frombuffer(img.constBits(), np.uint8, count=h * bpl).reshape(h, bpl)[:, :w * 3].reshape(h, w, 3)
        return cv2.cvtColor(arr, cv2.COLOR_RGB2BGR)

    def upd(drones):
        # temps du pas (simulateur + drones), hors de ce crochet (journal, vidéo) : du crochet précédent à celui-ci
        t_in = _time.perf_counter()
        if TM["t_out"] is not None:
            dt = t_in - TM["t_out"]
            TM["wall"] += dt
            TM["steps"].append(dt)
            tot = {}
            for d in drones:
                b = getattr(d, "_brain", None)
                if b is not None:
                    for k in ("est", "map", "plan", "ctl"):
                        tot[k] = tot.get(k, 0.0) + b.timing.get(k, 0.0)
            if TM["prev"] is not None:
                dd = {k: tot[k] - TM["prev"].get(k, 0.0) for k in tot}
                for k, v in dd.items():
                    TM["parts"][k] = TM["parts"].get(k, 0.0) + v
                TM["drones"].append(sum(dd.values()))
            TM["prev"] = tot
            g = S.get("gui")
            if TM["cut"] is None and OFF_WALL and TM["wall"] > OFF_WALL and g is not None:
                TM["cut"] = dict(t=S["t"], **official(g._rescued_number, em.score() * 100.0,
                                                      the_map.compute_score_health_returned() * 100.0,
                                                      g._full_rescue_timestep))
        try:
            _upd(drones)
        finally:
            TM["t_out"] = _time.perf_counter()

    def _upd(drones):
        upd0(drones)
        S["t"] += 1
        if a.bb:
            for d in drones:
                if getattr(d, "_brain", None) is not None:
                    d._brain.bb_on = True
            _bb_collect(BB, drones, S["t"], a)
        t = S["t"]
        g = S.get("gui")
        if g is not None and g._rescued_number != S.get("n_resc", 0):
            S["n_resc"] = g._rescued_number
            S.setdefault("rescues", []).append(t)
        if a.idle and g is not None and t % 100 == 0:   # partie finie de fait : plus rien ne progresse
            sc, rr = em.score(), g._rescued_number
            # encore du travail en cours (un porteur en route, un blessé connu à aller chercher) : pas fini. Le jeu,
            # lui, va jusqu'à la limite de la carte (7200 pas sur MapFinal_2025_26_02) ; cet arrêt est le nôtre.
            busy = any(not d.is_dead and (d.grasped_wounded_persons() or any(
                o.kind.name == "WOUNDED" and o.state.name == "SEEN" for o in d._brain.world.objects_view()))
                for d in drones if getattr(d, "_brain", None) is not None)
            busy = busy and rr < the_map.number_wounded_persons    # tous sauvés : un blessé « vu » resté dans une carte n'est plus du travail
            ra = getattr(the_map, "_return_area", None)        # et tous les vivants rentrés dans la zone de retour
            home = ra is None or all(d in ra.drone_inside_set for d in drones
                                     if not (d.is_dead or d.drone_health <= 0 or d._brain.me in S.get("dead", {})))
            if busy or not home or sc > S.get("sc", -1) + 0.005 or rr != S.get("rr"):
                S["sc"], S["rr"], S["t_prog"] = sc, rr, t
            elif t - S.get("t_prog", t) >= a.idle:
                g._max_timestep_limit = g._elapsed_timestep
        ds = [d for d in drones if getattr(d, "_brain", None) is not None]
        if not ds:
            return
        for d in ds:
            b = d._brain
            if d.removed or d.is_dead:
                continue
            mk = b.mission.kind.name
            tg = None if b.mission.target is None else [round(float(v)) for v in b.mission.target]
            pv = last.get(b.me)
            if pv is None or pv[0] != mk or (tg is None) != (pv[1] is None) or \
                    (tg is not None and math.hypot(tg[0] - pv[1][0], tg[1] - pv[1][1]) > 40):
                miss.append((t, b.me, mk, tg, [round(float(v)) for v in d.true_position()]))
                last[b.me] = (mk, tg)
            if b.ekf.initialized:
                therr[b.me] = abs(math.degrees((b.ekf.pose().theta - d.true_angle() + math.pi) % (2 * math.pi)
                                               - math.pi))
        for d in ds:                                   # événements de zones (perf/zone_events.py) : changements d'état
            b = d._brain
            if b is None or d.is_dead:
                continue
            st = dict(sus=tuple(sorted(getattr(b, "_suspects", {}))), kills=tuple(sorted(getattr(b, "_kills", {}))),
                      gates=len(getattr(b, "_gates", ())), probe=getattr(b, "_probe", None) is not None,
                      task=tuple(b._task) if getattr(b, "_task", ()) and b._task[0] == "v" else (),
                      comm=not d.communicator_is_disabled(),
                      prov=len([z for z in getattr(b.world, "blocked_discs", ())       # zones provisoires (non confirmées)
                                if z not in set(getattr(b, "_kills", {}).values())
                                | {tuple(k[1:]) for a in b.world.others() for k in a.kills}]))
            pv = S.setdefault("zst", {}).get(b.me)
            if pv != st:
                tp = d.true_position()
                S.setdefault("zone_events", []).append((t, b.me, round(float(tp[0])), round(float(tp[1])),
                                                        {k: v for k, v in st.items() if pv is None or pv[k] != v}))
                S["zst"][b.me] = st
        for d in ds:                                   # décisions de zones, avec leur règle (brain_zones._zlog)
            b = d._brain
            if b is not None and getattr(b, "_zone_log", None):
                S.setdefault("zone_why", []).extend((tt, b.me, k, kw) for tt, k, kw in b._zone_log)
                b._zone_log.clear()
        for d in ds:                                   # morts (zone mortelle : l'épave reste, santé non nulle)
            if (d.is_dead or d.drone_health <= 0) and d._brain.me not in S.setdefault("dead", {}):
                tp = d.true_position()
                S["dead"][d._brain.me] = (t, d._brain.me, round(float(tp[0])), round(float(tp[1])),
                                          d._brain.mission.kind.name)
        for d in ds:                                   # pertes de santé : contexte au pas près (chocs)
            if d._brain is None:
                continue
            hp = float(d.drone_health)
            hp_last = S.setdefault("hp", {}).get(d._brain.me)
            if hp_last is not None and hp < hp_last and not d.removed and not d.is_dead:
                tp = d.true_position()
                others = [o.true_position() for o in ds if o is not d and not o.removed and not o.is_dead]
                dmin = min((math.dist(tp, q) for q in others), default=1e9)
                lid = d.lidar_values()
                wall = float(np.nanmin(lid)) if lid is not None else -1.0
                S.setdefault("hits", []).append((t, d._brain.me, round(hp_last - hp, 2), round(dmin), round(wall),
                                                 bool(d.grasped_wounded_persons()), d._brain.mission.kind.name,
                                                 bool(d.communicator_is_disabled()),
                                                 getattr(d._brain, "ctl_mode", "?")))
            S["hp"][d._brain.me] = hp
        if t % 100 == 0:                               # carte topologique de chaque drone (perf/topo_divergence.py) :
            for d in ds:                               # (t, drone, radio, [(clé, branche, profondeur, attributs)])
                tp = getattr(d._brain.world, "topo", None)
                if d.is_dead or tp is None:
                    continue
                S.setdefault("topo_ts", []).append((t, d._brain.me, not d.communicator_is_disabled(), [
                    (list(r.key), list(r.branch), r.depth,
                     {k: (list(v) if isinstance(v, tuple) else v) for k, v in r.attrs.items() if k != "vu_il_y_a"})
                    for r in tp.regions.values() if r.key]))
        if t % 5 == 0:                                 # erreur de position (perf/pose_errors.py) : (t, drone, err px,
            for d in ds:                               # sigma annoncé, GPS dispo, portant)
                b = d._brain
                if d.is_dead or b is None or not b.ekf.initialized:
                    continue
                e = math.dist(b.ekf.pose().pos, d.true_position())
                S.setdefault("pose", []).append((t, b.me, round(e, 1), round(float(b.ekf.pose().sigma), 1),
                                                 d.measured_gps_position() is not None,
                                                 bool(d.grasped_wounded_persons())))
        if t % 10 == 0:                                # trace pour perf/analyze_run.py : drones et blessés
            for d in ds:
                b = d._brain
                if d.removed or d.is_dead:
                    continue
                tp = d.true_position()
                v = b.ekf.pose().vel if b.ekf.initialized else (0.0, 0.0)
                S.setdefault("trace", []).append((t, b.me, round(float(tp[0])), round(float(tp[1])),
                                                  round(float(math.hypot(v[0], v[1])), 2), b.mission.kind.name,
                                                  None if b.mission.target is None else [round(x) for x in b.mission.target],
                                                  bool(d.grasped_wounded_persons())))
            known = {}
            for d in ds:                               # blessés libres connus d'au moins un drone (position fusionnée)
                for o in d._brain.world.objects_view():
                    if o.kind.name == "WOUNDED" and o.state.name == "SEEN":
                        known.setdefault((round(o.pos[0] / 40), round(o.pos[1] / 40)), [round(o.pos[0]), round(o.pos[1])])
            S.setdefault("wounded", []).append((t, list(known.values())))
        if S["wall"] is None and getattr(em, "_map_playground", None) is not None:
            mp = em._map_playground
            mp = mp[..., 0] if mp.ndim == 3 else mp
            S["wall"] = mp < 128
            S["deep"] = cv2.distanceTransform(S["wall"].astype(np.uint8), cv2.DIST_L2, 5)
        if S["wall"] is not None and t % 5 == 0:
            wall, deep = S["wall"], S["deep"]
            H, W = wall.shape
            for d in ds:
                b = d._brain
                L = b.world.map.layers.get(b.me)
                if L is None:
                    continue
                c = np.argwhere(L <= -3)
                xy = b.world.map.cell_to_world(c[:, 0], c[:, 1])
                col = np.clip((xy[:, 0] + W / 2).astype(int), 0, W - 1)
                row = np.clip((H / 2 - xy[:, 1]).astype(int), 0, H - 1)
                n = int((wall[row, col] & (deep[row, col] > 4)).sum())
                if n > reported.get(b.me, 0) + 2:
                    reported[b.me] = n
                    events.append(dict(t=t, drone=b.me, n_bad=n, cap_err=round(therr.get(b.me, 0.0), 1)))
        if a.no_video:
            return
        if S["view"] is None:
            S["view"] = SwarmDebugView(1)
            S["view"].update(ds, t)
            S["view"]._win.setFixedSize(1600, 1000)
            draw_zones(S["view"], the_map, a.zones)
        if t % a.every:
            return
        v = S["view"]
        v._draw_big(ds, t)
        for i, d in enumerate(ds):
            v._draw_drone(v._panels[i], d, t)
        v._app.processEvents()
        v._restore_gl()
        fr = grab(v._win)
        bad = [f"D{k}:{e:.0f}deg" for k, e in sorted(therr.items()) if e > 5]
        cv2.putText(fr, f"{a.tag} seed {a.seed}  t={t}" + ("   cap faux: " + " ".join(bad) if bad else ""),
                    (10, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 220), 2)
        if S["vw"] is None:
            S["size"] = (fr.shape[1], fr.shape[0])
            S["vw"] = open_video(os.path.join(a.out, f"debug_{a.tag}_seed{a.seed}"), S["size"])
        if (fr.shape[1], fr.shape[0]) != S["size"]:
            fr = cv2.resize(fr, S["size"])
        S["vw"].write(fr)

    em.update_drones = upd
    sim_video = os.path.join(a.out, f"sim_{a.tag}_seed{a.seed}.mp4") if a.sim_video else None
    gui = GuiSR(the_map=the_map, draw_interactive=False, headless=True, filename_video_capture=sim_video)
    S["gui"] = gui
    em.reset()
    gui.run()
    if S["vw"] is not None:
        S["vw"].release()
    summary = dict(steps=S["t"], rescued=int(gui._rescued_number), total=int(the_map.number_wounded_persons),
                   rescues=S.get("rescues", []), explo=round(em.score() * 100, 1),
                   health=round(float(gui.mean_drones_health), 1), destroyed_pct=round(float(gui.percent_drones_destroyed), 1),
                   dead=len(S.get("dead", {})), dead_list=sorted(S.get("dead", {}).values()),
                   health_alive=round(float(np.mean([d.drone_health for d in the_map.drones if not d.is_dead]
                                                    or [0.0])), 1),
                   legs=[int(getattr(getattr(d, "_brain", None), "n_legs", 0)) for d in the_map.drones],
                   score=official(int(gui._rescued_number), em.score() * 100.0,
                                  the_map.compute_score_health_returned() * 100.0, gui._full_rescue_timestep),
                   official_limits=dict(steps=OFF_STEPS, walltime=OFF_WALL),
                   comm_range=a.comm_range,
                   walltime_cut=TM["cut"],
                   timing=_timing(TM),
                   unshared_max=[int(getattr(getattr(d, "_brain", None), "unshared_max", 0)) for d in the_map.drones])
    # carte topologique de chaque drone en fin de partie (clés partagées, profondeur, branche, attributs) : comparer
    # d'un drone à l'autre ce qui doit être commun (topo.TopoMap via keypoints, world.topo)
    topo_end = {}
    for d in the_map.drones:
        tp = getattr(getattr(getattr(d, "_brain", None), "world", None), "topo", None)
        if tp is not None:
            topo_end[d._brain.me] = sorted(
                [list(r.key), r.depth, r.kind, r.area, list(r.branch), {k: (list(v) if isinstance(v, tuple) else v)
                                                                       for k, v in r.attrs.items()}]
                for r in tp.regions.values() if r.key)
    summary["topo_end"] = topo_end
    if a.bb:
        BB["step_s"] = TM["steps"]                    # durée de chaque pas (simulateur + drones), hors journal
        _bb_save(BB, os.path.join(a.out, f"bb_{a.tag}_seed{a.seed}.npz"))
    json.dump(dict(summary=summary, missions=miss, wall_events=events, trace=S.get("trace", []), hits=S.get("hits", []), zone_events=S.get("zone_events", []), zone_why=S.get("zone_why", []), topo_ts=S.get("topo_ts", []), pose=S.get("pose", []),
                   wounded=S.get("wounded", []),
                   carry_log=[dict(e, me=i) for i, d in enumerate(the_map.drones)
                              for e in getattr(getattr(d, "_brain", None), "carry_log", [])]),
              open(os.path.join(a.out, f"log_{a.tag}_seed{a.seed}.json"), "w"))
    print("DONE", a.tag, "steps", S["t"], "rescued", gui._rescued_number, "wall_events", len(events), "mission_changes", len(miss),
          "explo", round(em.score() * 100, 1))


if __name__ == "__main__":
    main()
