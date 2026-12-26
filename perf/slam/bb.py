"""Boîte noire d'une partie agent_slam : ce qui sort de chaque partie de swarm_bench.py, à côté de la vidéo de debug.

Écrite pendant la partie (JSONL, vidée tous les 10 pas : lisible en route), relue après coup, sans simulation :

    python perf/slam/bb.py resume   PARTIE            morts, sauvés, missions, événements (compte)
    python perf/slam/bb.py journal  PARTIE [-d 3] [--t0 --t1] [--quoi saisi]   événements internes, dans l'ordre
    python perf/slam/bb.py morts    PARTIE            zone mortelle : morts, coupures, témoins, épaves confirmées
    python perf/slam/bb.py fantomes PARTIE            blessés imaginaires : cible « blessé » sans vrai blessé libre
    python perf/slam/bb.py video    PARTIE [--t0 --t1 --every 2]   vidéo refaite (vérité + ce que fait chaque drone)
    python perf/slam/bouchons.py    PARTIE            bouchons : temps perdu, où, qui bloque qui, pourquoi (règle B, C…)

PARTIE : chemin du .bb.jsonl, ou nom seul (debug_export/slam/NOM.bb.jsonl).

Contenu, une ligne par pas (après tous les drones) :
  t ; dr : [id, x, y, cap, mort, pv, porte, dans la zone de retour] (vérité) ; wo : [x, y, saisi] (vrais blessés) ;
  ag : {id: est [x, y, cap], vrai [x, y, cap] (vraie pose au moment de est), k mission, g cible, h main, b cerveau, task, cmd [av, lat, rot, pince], radio, gps,
        pk (mission home / idle : [dans la zone (capteur), garé, place, point d'écart, retour d'écart, bloqué]),
        tr (bouchons : |v pilote|, |v après forces|, |cmd|, |cmd après sécurité|, « F » si un drone me retient, lequel),
        ev (nouveaux événements body.events), zl (nouvelles lignes zones.log), watch (témoin),
        tous les 10 pas : wg (blessés connus [x, y, état, pas, sources]), zd (disques interdits [x, y, r, rouge])}.
ERREUR DE POSITION = est - vrai, jamais est - dr. À la ligne t, tout ce qui est dans ag (est, but, commande) date d'avant
le déplacement du pas, dr et wo d'après : est - dr contient en plus un pas de vitesse (jusqu'à 10 px). Les boîtes noires
d'avant le 2026-12-25 n'ont pas `vrai` : c'est le dr de la ligne t - 1, et read() l'ajoute. dr n'a pas changé de sens.
Première ligne : en-tête (carte, graine, zones, cerveau, commit, taille, zones spéciales vraies).
"""
from __future__ import annotations

import argparse
import collections
import gzip
import json
import math
import os
import subprocess
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
SLOW = 10                     # pas entre deux relevés lourds (blessés connus, disques)


def _r(v, k=1):
    """Nombres JSON courts (numpy -> python, arrondis)."""
    if v is None:
        return None
    if isinstance(v, (list, tuple, np.ndarray)):
        return [_r(x, k) for x in v]
    if isinstance(v, (bool, np.bool_)):
        return bool(v)
    if isinstance(v, (int, np.integer)):
        return int(v)
    if isinstance(v, (float, np.floating)):
        return None if not math.isfinite(v) else round(float(v), k)
    return str(v)


# ---------------------------------------------------------------------------------------------------- écriture
class BlackBox:
    def __init__(self, path, the_map, **head):
        self.path, self.m = path, the_map
        self.f = open(path, "w", encoding="utf-8")
        self.before = {}                                   # id -> vraie pose avant le déplacement du pas (`vrai`)
        self.cur = {}                                      # id -> (nb événements, nb lignes zones) déjà écrits
        self.cost, self.n, self.prev, self.last = 0.0, 0, None, 0.0   # coût de la boîte noire, pas écrits, horloge
        try:
            git = subprocess.run(["git", "rev-parse", "--short", "HEAD"], cwd=ROOT, capture_output=True,
                                 text=True).stdout.strip()
        except Exception:
            git = ""
        ra = getattr(the_map, "_return_area_pos", None)          # zone de retour vraie : (centre, taille du dessin)
        ra = None if ra is None or getattr(the_map, "_return_area", None) is None else \
            [_r(ra[0][0]), _r(ra[0][1]), _r(the_map._return_area.width), _r(the_map._return_area.height)]
        self._line(dict(type="tete", git=git, size=_r(the_map._size_area), zones_vraies=self._zones(),
                        zone_retour=ra, **head))

    def _zones(self):
        from swarm_rescue.simulation.elements.sensor_disablers import DisablerZone
        out = []
        for e in getattr(self.m.playground, "elements", []):
            if isinstance(e, DisablerZone):
                try:
                    bb = e._pm_shapes[0].bb if hasattr(e, "_pm_shapes") else e.pm_shapes[0].bb
                    out.append([type(e).__name__, _r((bb.left, bb.bottom, bb.right, bb.top), 0)])
                except Exception:
                    out.append([type(e).__name__, _r(e.position, 0)])
        return out

    def _line(self, d):
        self.f.write(json.dumps(d, ensure_ascii=False, separators=(",", ":")) + "\n")

    def start(self, drones) -> None:
        """Avant le premier pas écrit : vraies poses de départ (`vrai` de la première ligne)."""
        self.before = {int(d.identifier or 0): self._pose(d) for d in drones}

    @staticmethod
    def _pose(d) -> list:
        try:
            p, a = d.true_position(), d.true_angle()
        except Exception:
            p, a = (float("nan"), float("nan")), float("nan")
        return [_r(p[0]), _r(p[1]), _r(a, 2)]

    def step(self, t, drones) -> None:
        t0 = time.perf_counter()
        wall = None if self.prev is None else 1e3 * (t0 - self.prev) - self.last   # durée du pas, boîte noire à part
        m = self.m
        dr, ag = [], {}
        for d in drones:
            me = int(d.identifier or 0)
            now, was = self._pose(d), self.before.get(me)
            self.before[me] = now
            dr.append([me, *now, bool(d.is_dead), int(d.drone_health),
                       bool(d.grasped_wounded_persons()), bool(getattr(d, "is_inside_return_area", False))])
            b = getattr(d, "_brain", None)
            if b is None or d.is_dead or getattr(b, "nav", None) is None:
                continue
            ne, nz = self.cur.get(me, (0, 0))
            ps = getattr(b.nav, "pose", None)
            br = getattr(b, "brain", None)
            z = b.zones
            row = dict(
                est=_r([ps.x, ps.y, ps.theta]) if ps is not None else None, vrai=was, k=str(b.kind),
                g=_r(b.goal), h=str(b.hand.state), b=str(getattr(br, "state", "")),
                task=_r(getattr(br, "task", None)), cmd=_r(getattr(d, "_cmd_bb", None), 2),
                radio=bool(z._prev["radio"]), gps=bool(z._prev["gps"]),
                ms=_r(d.ms[-1]) if getattr(d, "ms", None) else None)
            tr = getattr(b.nav, "tr_dbg", None)              # trace des bouchons (base.Navigator._command_pilots)
            if tr is not None:
                row["tr"] = [_r(tr[0], 2), _r(tr[1], 2), _r(tr[2], 2), _r(tr[3], 2), tr[4],
                             _r(tr[5]) if tr[5] is not None else None]
                b.nav.tr_dbg = None                          # pas de commande ce pas (saisie, dépose…) : pas de trace
            if len(b.events) > ne:
                row["ev"] = _r(b.events[ne:])
            if len(z.log) > nz:
                row["zl"] = _r(z.log[nz:])
            self.cur[me] = (len(b.events), len(z.log))
            if z.watch is not None:
                row["watch"] = _r(z.watch["pt"])
            if str(b.kind) in ("home", "idle"):                # parking : dans la zone (capteur), garé, place, écart
                row["pk"] = [getattr(b, "_in_return", None), bool(getattr(b, "parked", False)),
                             _r(getattr(b, "_park_spot", None)), _r(getattr(b, "_yield", None)),
                             _r(getattr(b, "_yield_back", None)), bool(getattr(b, "_park_stuck", False))]
            if t % SLOW == 0:
                row["wg"] = [[_r(g.pos[0]), _r(g.pos[1]), str(g.state), int(g.t), _r(list(getattr(g, "sources", ()))), str(g.cat)]
                             for g in b.world.wounded(b.slam.tracker.tracks)]
                row["zd"] = _r(z.discs)
                row["zr"] = _r(b.world.wreck_discs())                   # épaves confirmées reçues des autres
            ag[me] = row
        wo = [[_r(w.true_position()[0]), _r(w.true_position()[1]), bool(w.grasped_by)]
              for w in m._wounded_persons if not getattr(w, "removed", False)]   # sauvés : retirés
        if t % SLOW == 0:
            self.f.flush()
        self._line(dict(t=int(t), dr=dr, wo=wo, ag=ag, pas_ms=_r(wall), bb_ms=_r(self.last, 2)))
        self.prev = time.perf_counter()
        self.last = 1e3 * (self.prev - t0)
        self.cost += self.last
        self.n += 1

    def close(self, **fin) -> str:
        fin["bb_ms_moyen"] = round(self.cost / max(self.n, 1), 2)
        self._line(dict(type="fin", **{k: v if isinstance(v, dict) else _r(v) for k, v in fin.items()}))
        self.f.close()
        return f"boîte noire : {self.path}"


# ---------------------------------------------------------------------------------------------------- lecture
def path_of(name):
    if os.path.exists(name):
        return name
    p = os.path.join(ROOT, "debug_export", "slam", name if name.endswith(".jsonl") else name + ".bb.jsonl")
    if not os.path.exists(p):
        sys.exit(f"introuvable : {p}")
    return p


def read(name):
    """-> (en-tête, [pas...], fin ou None). Une partie en cours se lit aussi (dernière ligne coupée ignorée).
    `vrai` (vraie pose au moment de `est`) est ajouté aux boîtes noires qui ne l'ont pas : dr de la ligne d'avant."""
    head, steps, fin = None, [], None
    p = path_of(name)
    opener = gzip.open if p.endswith(".gz") else open
    with opener(p, "rt", encoding="utf-8") as f:
        for ln in f:
            try:
                d = json.loads(ln)
            except json.JSONDecodeError:
                break
            if d.get("type") == "tete":
                head = d
            elif d.get("type") == "fin":
                fin = d
            else:
                d["ag"] = {int(k): v for k, v in d["ag"].items()}
                old = {q[0]: q[1:4] for q in steps[-1]["dr"]} if steps and steps[-1]["t"] == d["t"] - 1 else {}
                for me, a in d["ag"].items():
                    a.setdefault("vrai", old.get(me))      # None : première ligne d'une ancienne boîte noire
                steps.append(d)
    return head, steps, fin


def pose_errors(steps):
    """Erreur de position (px), au même instant : [(pas, drone, erreur, gps)]."""
    return [(s["t"], me, math.hypot(a["est"][0] - a["vrai"][0], a["est"][1] - a["vrai"][1]), bool(a.get("gps", True)))
            for s in steps for me, a in s["ag"].items()
            if a.get("est") and a.get("vrai") and None not in a["est"][:2] + a["vrai"][:2]]


def deaths(steps):
    out = {}
    for s in steps:
        for i, x, y, a, dead, hp, c, *_ in s["dr"]:
            if dead and i not in out:
                out[i] = (s["t"], round(x), round(y))
    return out


def events(steps, drone=None, t0=0, t1=10 ** 9, what=None):
    for s in steps:
        if not t0 <= s["t"] <= t1:
            continue
        for me, r in sorted(s["ag"].items()):
            if drone is not None and me != drone:
                continue
            for src in ("ev", "zl"):
                for e in r.get(src, ()):
                    if what is None or what in str(e[1]):
                        yield me, src, e


def chocs(steps):
    """Perturbations de santé (pv perdus hors mort) : [(pas, drone, x, y, dpv, mission, main, cause)]."""
    prev, out = {}, []
    for s in steps:
        pos = {i: (x, y) for i, x, y, _, dead, _, _, *__ in s["dr"] if not dead and x is not None}
        for i, x, y, _, dead, hp, c, *__ in s["dr"]:
            if not dead and i in prev and hp < prev[i]:
                r = s["ag"].get(i, {})
                d_dr = min((math.hypot(x - ox, y - oy) for oi, (ox, oy) in pos.items() if oi != i), default=1e9)
                cause = "drone" if d_dr < 42.0 else "mur"
                out.append((s["t"], i, round(x), round(y), prev[i] - hp, r.get("k", ""), r.get("h", ""), cause))
            if not dead:
                prev[i] = hp
    return out


def cmd_chocs(a):
    _, steps, _ = read(a.partie)
    hits = [h for h in chocs(steps) if a.t0 <= h[0] <= a.t1]
    by = collections.Counter(h[7] for h in hits)
    print(f"chocs : {len(hits)} (pv perdus {sum(h[4] for h in hits)}) | causes {dict(by)}")
    for t, i, x, y, dpv, k, h, cause in hits:
        print(f"  pas {t:5}  D{i}  ({x:5}, {y:5})  -{dpv} pv  {cause:5}  mission={k}  main={h}")


def cmd_resume(a):
    head, steps, fin = read(a.partie)
    print(f"{head.get('carte')} graine {head.get('graine')} zones {head.get('zones')} cerveau {head.get('cerveau')} "
          f"commit {head.get('git')} : {len(steps)} pas" + ("" if fin else " (en cours ou coupée)"))
    if fin:
        print("fin :", {k: v for k, v in fin.items() if k != "type"})
    pm = [s["pas_ms"] for s in steps if s.get("pas_ms") is not None]
    bm = [s["bb_ms"] for s in steps if s.get("bb_ms") is not None]
    am = [r["ms"] for s in steps for r in s["ag"].values() if r.get("ms") is not None]
    if pm:
        print(f"vitesse : pas {np.mean(pm):.0f} ms (méd {np.median(pm):.0f}, p95 {np.percentile(pm, 95):.0f}) hors boîte "
              f"noire ; boîte noire {np.mean(bm):.2f} ms/pas ({100 * np.mean(bm) / max(np.mean(pm), 1e-9):.1f} %) ; "
              f"agent {np.mean(am):.1f} ms/drone/pas (p95 {np.percentile(am, 95):.0f})")
    for lab, on in (("avec GPS", True), ("sans GPS", False)):
        e = [q[2] for q in pose_errors(steps) if q[3] == on]
        if e:
            print(f"erreur de position {lab} : méd {np.median(e):.1f} px, p95 {np.percentile(e, 95):.1f}, max {max(e):.1f}")
    print("morts :", deaths(steps))
    hits = chocs(steps)
    print(f"chocs : {len(hits)} ({dict(collections.Counter(h[7] for h in hits))})")
    k = collections.Counter(r["k"] for s in steps for r in s["ag"].values())
    print("missions (drone x pas) :", dict(k.most_common()))
    ev = collections.Counter(f"{src}:{e[1]}" for _, src, e in events(steps))
    print("événements :", dict(ev.most_common()))


def cmd_journal(a):
    _, steps, _ = read(a.partie)
    for me, src, e in events(steps, a.drone, a.t0, a.t1, a.quoi):
        print(f"pas {e[0]:5}  D{me}  {'zone ' if src == 'zl' else ''}{e[1]}  {e[2] if len(e) > 2 else ''}")


def cmd_morts(a):
    head, steps, _ = read(a.partie)
    print("vraies zones :", head.get("zones_vraies"))
    print("morts (pas, x, y) :", deaths(steps))
    ev = collections.Counter()
    first = {}
    for me, src, e in events(steps):
        if src == "zl" and e[1] in ("soupçon", "soupçon levé", "épave confirmée", "témoin", "témoin fin"):
            ev[e[1]] += 1
            first.setdefault(e[1], (e[0], me, e[2]))
    print("journal zones (tous drones) :", dict(ev))
    print("premier (pas, drone, détail) :", first)
    last = next((s for s in reversed(steps) if any("zd" in r for r in s["ag"].values())), None)
    if last:
        disc = collections.Counter()
        for r in last["ag"].values():
            for x, y, rr, c in r.get("zd", ()):
                disc[(round(x / 40) * 40, round(y / 40) * 40, "rouge" if c else "prudence")] += 1
        print(f"disques au pas {last['t']} (drones qui l'ont) :", dict(disc.most_common(12)))
        rx = sum(1 for r in last["ag"].values() if r.get("zr"))
        print(f"drones qui ont reçu une épave confirmée : {rx} / {len(last['ag'])}")
    w = collections.Counter(me for s in steps for me, r in s["ag"].items() if "watch" in r)
    print("pas passés en témoin, par drone :", dict(w))


def cmd_fantomes(a):
    _, steps, _ = read(a.partie)
    seen, first = collections.Counter(), {}
    wg_last = {}
    for s in steps:
        free = [(x, y) for x, y, gr in s["wo"] if not gr]
        for me, r in s["ag"].items():
            if "wg" in r:
                wg_last[me] = r["wg"]
            if r["k"] != "wounded" or r["g"] is None or s["t"] % 10 or r["h"] not in ("idle", "", "fini", "echec"):
                continue                                           # (en saisie / porté : le sien, pas un fantôme)
            gx, gy = r["g"]
            dmin = min((math.hypot(gx - x, gy - y) for x, y in free), default=1e9)
            if dmin > 60:
                key = (me, round(gx / 30), round(gy / 30))
                seen[key] += 1
                if key not in first:
                    near = [g for g in wg_last.get(me, ()) if math.hypot(g[0] - gx, g[1] - gy) < 50]
                    first[key] = f"pas {s['t']} D{me} vise ({gx:.0f}, {gy:.0f}) : vrai libre à {dmin:.0f} px ; connus {near}"
    print(f"visées imaginaires (drone, lieu) : {len(seen)}, pas x10 : {sum(seen.values())}")
    for v in list(first.values())[:30]:
        print(" ", v)


COLORS = {"explore": (200, 120, 0), "wounded": (0, 160, 0), "home": (120, 80, 200), "idle": (160, 160, 160),
          "temoin": (0, 0, 220), "rescue": (180, 0, 180), "pose": (40, 120, 200), "depart": (170, 170, 0),
          "aide": (0, 190, 90)}        # BVR ; aide d'un porteur (pair.py) : même vert que slam_view.ROLE


def cmd_video(a):
    import cv2
    sys.path.insert(0, os.path.dirname(HERE))
    from video import even, open_video
    head, steps, _ = read(a.partie)
    bg0 = cv2.imread(os.path.join(ROOT, "map_data", "screenshots", f"{head['carte']}.png"))
    if bg0 is None:
        sz = head.get("size") or [1200, 600]
        bg0 = np.full((int(sz[1]), int(sz[0]), 3), 245, np.uint8)
    else:
        bg0 = cv2.addWeighted(bg0, 0.55, np.full_like(bg0, 255), 0.45, 0)
    H, W = bg0.shape[:2]
    px = lambda x, y: (int(round(x + W / 2)), int(round(H / 2 - y)))
    for zkind, bb in head.get("zones_vraies") or ():
        if isinstance(bb, list) and len(bb) == 4:
            zcol = (0, 0, 200) if "Kill" in zkind else (0, 180, 220) if "Com" in zkind else (200, 120, 0)
            cv2.rectangle(bg0, px(bb[0], bb[3]), px(bb[2], bb[1]), zcol, 2)
    FONT = cv2.FONT_HERSHEY_SIMPLEX
    import unicodedata
    asc = lambda s: unicodedata.normalize("NFKD", s).encode("ascii", "ignore").decode("ascii")
    out = a.out or path_of(a.partie).replace(".bb.jsonl", "_bb.mp4")
    vw, recent, zd, zr, hp_prev = None, collections.deque(maxlen=12), {}, {}, {}
    hit_flash = {}
    helping = {}                                           # aide -> porteur aidé, d'après les événements de pair.py
    for s in steps:
        for me, src, e in events([s]):
            if src == "ev" and e[1] == "aide":
                helping[me] = e[2]
            elif src == "ev" and e[1] == "fin aide":
                helping.pop(me, None)
            recent.append(f"{e[0]} D{me} {'z ' if src == 'zl' else ''}{e[1]} {e[2] if len(e) > 2 else ''}"[:70])
        alive_ids = set()
        for i, x, y, _, dead, hp, _, *__ in s["dr"]:
            if not dead:
                alive_ids.add(i)
                if i in hp_prev and hp < hp_prev[i]:
                    hit_flash[i] = s["t"] + 15
                    recent.append(f"{s['t']} D{i} CHOC -{hp_prev[i] - hp} pv ({round(x)},{round(y)})")
                hp_prev[i] = hp
        for me in list(zd):
            if me not in alive_ids:
                zd.pop(me, None)
                zr.pop(me, None)
        for me, r in s["ag"].items():
            if "zd" in r:
                zd[me] = r["zd"]
            if "zr" in r:
                zr[me] = r["zr"]
        if not a.t0 <= s["t"] <= a.t1 or s["t"] % a.every:
            continue
        img = bg0.copy()
        for x, y, rr, c in {tuple(v) for d in zd.values() for v in d}:
            cv2.circle(img, px(x, y), int(rr), (0, 0, 230) if c else (0, 150, 255), 1)
        for x, y, *rr in {tuple(v) for d in zr.values() for v in d}:      # avant le 2026-12-26 : sans rayon (90 px)
            cv2.circle(img, px(x, y), int(rr[0]) if rr else 90, (0, 0, 230), 2)
        for x, y, gr in s["wo"]:
            cv2.circle(img, px(x, y), 6, (0, 200, 255) if gr else (0, 140, 0), -1)
        for i, x, y, th, dead, hp, c, *_ in s["dr"]:
            if x is None:
                continue
            p = px(x, y)
            if dead:
                cv2.drawMarker(img, p, (90, 90, 90), cv2.MARKER_TILTED_CROSS, 14, 2)
                continue
            r = s["ag"].get(i, {})
            kind = "aide" if i in helping else r.get("k", "")
            col = COLORS.get(kind, (60, 60, 60))
            if r.get("g"):
                g = px(*r["g"])
                cv2.line(img, p, g, col, 1, cv2.LINE_AA)
                cv2.drawMarker(img, g, col, cv2.MARKER_TILTED_CROSS, 9, 2)
            if r.get("watch"):
                cv2.circle(img, p, 18, (0, 0, 220), 2)
            if hit_flash.get(i, -1) >= s["t"]:
                cv2.circle(img, p, 16, (0, 0, 255), 2)
            cv2.circle(img, p, 9, col, 2)
            if i in helping:                               # double anneau : son vert est proche de celui de « wounded »
                cv2.circle(img, p, 14, col, 2)
            if c:
                cv2.circle(img, p, 4, (0, 200, 255), -1)
            lab = f"{i} {f'aide {helping[i]}' if i in helping else kind[:3]} {r.get('h', '')[:4]} {r.get('b', '')[:6]}"
            cv2.putText(img, asc(lab), (p[0] + 11, p[1] - 9), FONT, 0.4, col, 1, cv2.LINE_AA)
        pan = np.full((H, 460, 3), 255, np.uint8)
        cv2.putText(pan, f"t={s['t']}  morts {sum(d[4] for d in s['dr'])}  wo {len(s['wo'])}", (8, 24), FONT, 0.6, (0, 0, 200), 2)
        for k, ln in enumerate(recent):
            cv2.putText(pan, asc(ln), (8, 50 + 18 * k), FONT, 0.38, (40, 40, 40), 1, cv2.LINE_AA)
        fr = np.ascontiguousarray(even(np.hstack([img, pan])))
        if vw is None:
            vw = open_video(os.path.splitext(out)[0], (fr.shape[1], fr.shape[0]), 30)
        vw.write(fr)
    if vw is not None:
        vw.release()
    print("vidéo :", out)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    for n in ("resume", "journal", "morts", "chocs", "fantomes", "video"):
        p = sub.add_parser(n)
        p.add_argument("partie")
        p.add_argument("--t0", type=int, default=0)
        p.add_argument("--t1", type=int, default=10 ** 9)
        if n == "journal":
            p.add_argument("-d", "--drone", type=int)
            p.add_argument("--quoi")
        if n == "video":
            p.add_argument("--every", type=int, default=2)
            p.add_argument("--out", default="")
    a = ap.parse_args()
    try:
        sys.stdout.reconfigure(encoding="utf-8")
    except Exception:
        pass
    globals()["cmd_" + a.cmd](a)


if __name__ == "__main__":
    main()
