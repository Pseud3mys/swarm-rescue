"""Bouchons d'une partie agent_slam, depuis sa boîte noire (swarm_bench.py --bb) : où, combien de temps, qui bloque qui.

    python perf/slam/bouchons.py PARTIE.bb.jsonl[.gz] [AUTRE ...] [--min 15] [--top 12] [--t0 --t1] [--png carte.png]
    python perf/slam/bouchons.py PARTIE --detail 849:962 [--every 5] [--zoom zoom.png]   un épisode, drone par drone

Pourquoi un outil de plus : les chocs (`bb.py chocs`) ne voient pas les bouchons. Toucher un blessé ne coûte rien, et un
porteur pousse son blessé devant lui : un drone qui bute sur un porteur par l'avant ne perd aucun point de vie. Les
compteurs E / F / S / C de swarm_bench comptent des déclenchements de règles, pas du temps perdu, et ne voient ni la règle B
(un porteur freiné à 0 derrière un drone lent) ni le filtre de sécurité (lidar) qui arrête un drone devant un autre.
Ici on mesure le temps perdu, sur la vérité de la boîte noire :

- « lent » : un drone qui VEUT avancer (vitesse voulue par son pilote > 0,5 px/pas, champ `tr` ; boîte noire ancienne sans
  `tr` : un but et une mission autre que idle / retour) et qui avance de moins de SLOW px/pas sur W pas ;
- « bouchon » : des drones lents à moins de NEAR px d'un autre drone (lent ou non : un garé qui ne bouge pas bloque aussi),
  regroupés par voisinage, et suivis dans le temps (un épisode continue tant qu'un de ses drones lents reste lent) ;
- « contact sans pv » : deux drones à moins de 2 x 14 + 3 px, ou un drone contre le blessé porté par un AUTRE (moins de
  14 + 12 + 3 px), sans perte de point de vie ce pas ;
- « qui bloque qui » : pour chaque drone lent, le bloqueur vu par sa règle B (champ `tr`, position estimée rapprochée du
  vrai drone le plus proche) ; sinon le drone (ou blessé porté, attribué à son porteur) le plus proche devant lui, dans
  son sens de marche d'avant le bouchon (± 60°). A -> B et B -> A : face à face. Bloqueur qui ne veut pas bouger : arrêté
  (idle, garé, saisie) ;
- cause, pas par pas, d'après `tr` : règle de trafic en cours (S couloir, C écart au porteur, E face à face, F tas,
  B ancienne règle « ne pas coller », Q « file », G glisser à droite (anciennes parties), F forces des autres drones : vitesse voulue ramenée sous 1 px/pas), « sécurité » (le filtre lidar coupe plus de la
  moitié de la commande), « poussée » (commande de plus de 0,3 gardée, le drone n'avance pas : il pousse un drone, un
  blessé porté à moins de 5 px du contact), « cale » (même chose sans drone ni blessé au contact : mur, ou commande trop
  faible pour avancer), « tremble » (il bouge, plus de 1,5 px/pas de chemin, mais revient sur ses pas), « freiné » (le pilote lui-même commande peu : virage, fin de route).

Une partie ne dit rien seule (le jeu est chaotique : F02 va de 900 à 5 000 pas de porteur lent selon la partie, voir
docs/BUGS_OUVERTS.md § H bis) : comparer plusieurs graines. --png : carte des pas-drone en bouchon (sur les traces de tous
les drones, en gris, qui dessinent les couloirs).
"""
from __future__ import annotations

import argparse
import collections
import gzip
import json
import math
import sys

import numpy as np

W = 10                   # pas : fenêtre de vitesse
SLOW = 0.8               # px/pas : en dessous, lent (un drone à vide roule à 3-5, un porteur à 2-3,6)
WANT = 0.5               # px/pas : vitesse voulue par le pilote au-delà de laquelle le drone veut avancer
NEAR = 70.0              # px : voisin
CONTACT_DD = 2 * 14.0 + 3.0
CONTACT_DW = 14.0 + 12.0 + 3.0
AHEAD_COS = 0.5          # cos 60° : bloqueur devant moi
BASE_R = 150.0           # px du centre de secours : zone de base (dépose, parking)
REST = {"idle", "home", "fini", "attente", "depart", "retour", "parking"}
ROLE = {"rescue": "P", "pose": "P", "explore": "E", "wounded": "B", "idle": "I", "home": "R", "temoin": "T",
        "depart": "0"}


def read(path):
    op = gzip.open if path.endswith(".gz") else open
    rows = []
    with op(path, "rt", encoding="utf-8") as f:
        head = json.loads(f.readline())
        for line in f:
            try:
                r = json.loads(line)
            except ValueError:
                break                                        # partie en cours : dernière ligne coupée
            if "dr" in r:
                rows.append(r)
    return head, rows


def analyse(path, t0=0, t1=10 ** 9, min_len=15, no_tr=False):
    head, rows = read(path)
    rows = [r for r in rows if t0 <= r["t"] <= t1]
    T = len(rows)
    ids = sorted({d[0] for d in rows[0]["dr"]})
    ix = {i: n for n, i in enumerate(ids)}
    N = len(ids)
    P = np.full((T, N, 2), np.nan)
    dead = np.zeros((T, N), bool)
    carry = np.zeros((T, N), bool)
    hp = np.zeros((T, N))
    for k, r in enumerate(rows):
        for d in r["dr"]:
            j = ix[d[0]]
            P[k, j] = d[1:3]
            dead[k, j], hp[k, j], carry[k, j] = d[4], d[5], d[6]
    ts = np.array([r["t"] for r in rows])
    drops = [e[2] for r in rows for a in r.get("ag", {}).values() for e in a.get("ev") or []
             if len(e) > 2 and e[1] == "dépose" and isinstance(e[2], list)]
    centre = np.mean(np.array(drops, float), 0) if drops else None
    has_tr = not no_tr and any("tr" in a for r in rows[: min(T, 400)] for a in r.get("ag", {}).values())

    V = np.zeros((T, N))
    V[W:] = np.linalg.norm(P[W:] - P[:-W], axis=2) / W
    V[:W] = np.inf
    step = np.zeros((T, N))
    step[1:] = np.linalg.norm(np.diff(P, axis=0), axis=2)
    L = np.zeros((T, N))                                     # chemin parcouru sur W pas (aller-retour compris)
    cs = np.nancumsum(step, axis=0)
    L[W:] = (cs[W:] - cs[:-W]) / W
    kind = [[None] * N for _ in range(T)]
    tr = [[None] * N for _ in range(T)]
    wants = np.zeros((T, N), bool)
    for k, r in enumerate(rows):
        for sid, a in r.get("ag", {}).items():
            j = ix.get(int(sid))
            if j is None:
                continue
            kind[k][j] = a.get("b") or a.get("k")
            tr[k][j] = a.get("tr")
            if has_tr:
                wants[k, j] = a.get("tr") is not None and (a["tr"][0] or 0) > WANT
            else:
                wants[k, j] = a.get("g") is not None and str(a.get("k")) not in REST
    alive = ~dead
    # sens de marche : dernier déplacement franc (> 1,5 px/pas sur W pas), gardé pendant l'arrêt
    head_dir = np.zeros((T, N, 2))
    last = np.zeros((N, 2))
    for k in range(W, T):
        d = P[k] - P[k - W]
        n = np.linalg.norm(d, axis=1)
        ok = n > 1.5 * W
        last[ok] = d[ok] / n[ok, None]
        head_dir[k] = last
    # blessés portés : rattachés au porteur le plus proche (vrai)
    carried = []
    for k, r in enumerate(rows):
        lst = []
        for w in r.get("wo", []):
            if w[2]:
                q = np.array(w[:2], float)
                dd = np.linalg.norm(P[k] - q, axis=1)
                dd[~(carry[k] & alive[k])] = np.inf
                j = int(np.argmin(dd))
                if math.isfinite(dd[j]) and dd[j] < 60:
                    lst.append((q, j))
        carried.append(lst)

    slow = wants & alive & (V < SLOW)
    # contacts sans pv
    c_dd = c_dw = 0
    contact = np.zeros((T, N), bool)
    for k in range(1, T):
        lose = hp[k] < hp[k - 1]
        for a in range(N):
            if not alive[k, a]:
                continue
            for b in range(a + 1, N):
                if alive[k, b] and np.linalg.norm(P[k, a] - P[k, b]) < CONTACT_DD and not (lose[a] or lose[b]):
                    c_dd += 1
                    contact[k, a] = contact[k, b] = True
            for q, j in carried[k]:
                if j != a and np.linalg.norm(P[k, a] - q) < CONTACT_DW and not lose[a]:
                    c_dw += 1
                    contact[k, a] = contact[k, j] = True

    # composantes par pas, puis épisodes
    episodes, open_ = [], []
    jam_steps = np.zeros((T, N), bool)
    blocker = {}                                            # (k, j) -> (bloqueur, via)
    for k in range(W, T):
        live = np.where(alive[k])[0]
        sl = [j for j in live if slow[k, j]]
        if not sl:
            open_ = []
            continue
        D = np.linalg.norm(P[k][:, None] - P[k][None], axis=2)
        par = {j: j for j in sl}

        def find(x):
            while par[x] != x:
                par[x] = par[par[x]]
                x = par[x]
            return x
        jam = [j for j in sl if any(D[j, o] < NEAR for o in live if o != j)]
        for a in jam:
            for b in jam:
                if a < b and D[a, b] < 2 * NEAR and any(D[a, o] < NEAR and D[b, o] < NEAR for o in live) or \
                        (a < b and D[a, b] < NEAR):
                    par[find(a)] = find(b)
        comps = collections.defaultdict(list)
        for j in jam:
            comps[find(j)].append(j)
            jam_steps[k, j] = True
        new_open = []
        for members in comps.values():
            ms = set(members)
            # qui bloque qui
            for j in members:
                who, via = None, ""
                t_ = tr[k][j]
                if t_ is not None and t_[5] is not None:
                    q = np.array(t_[5], float)
                    dd = np.linalg.norm(P[k] - q, axis=1)
                    dd[j] = np.inf
                    dd[~alive[k]] = np.inf
                    o = int(np.argmin(dd))
                    if dd[o] < 40:
                        who, via = o, "B"
                if who is None:
                    u = head_dir[k, j]
                    best = None
                    cands = [(P[k, o], o) for o in live if o != j] + [(q, c) for q, c in carried[k] if c != j]
                    for q, o in cands:
                        d = q - P[k, j]
                        n = float(np.linalg.norm(d))
                        if n < NEAR and (np.allclose(u, 0) or float(d @ u) > AHEAD_COS * n):
                            if best is None or n < best[0]:
                                best = (n, o)
                    if best is not None:
                        who, via = best[1], "devant"
                if who is not None:
                    blocker[(k, j)] = (who, via)
            ep = next((e for e in open_ if e["last"] & ms), None)
            if ep is None:
                ep = dict(t0=int(ts[k]), slow=collections.Counter(), all=set(), pts=[], links=collections.Counter(),
                          cause=collections.Counter(), contact=0,
                          cause_c=collections.Counter(), cause_e=collections.Counter(), roles={}, carriers=collections.Counter())
                episodes.append(ep)
            ep["t1"] = int(ts[k])
            ep["last"] = ms
            for j in members:
                ep["slow"][ids[j]] += 1
                ep["pts"].append(P[k, j])
                ep["roles"].setdefault(ids[j], collections.Counter())[
                    ("P" if carry[k, j] else ROLE.get(str(kind[k][j]), str(kind[k][j])[:1]))] += 1
                if carry[k, j]:
                    ep["carriers"][ids[j]] += 1
                ep["contact"] += int(contact[k, j])
                dmin = min([D[j, o] - CONTACT_DD for o in live if o != j] +
                           [float(np.linalg.norm(P[k, j] - q)) - CONTACT_DW for q, c in carried[k] if c != j] +
                           [float(np.linalg.norm(P[k, o] - q)) - CONTACT_DW for q, c in carried[k] if c == j
                            for o in live if o != j])        # porteur : son blessé (devant lui) contre un autre
                cz = cause_of(tr[k][j], V[k, j], L[k, j], dmin < 5.0)
                ep["cause"][cz] += 1
                ep["cause_c" if carry[k, j] else "cause_e"][cz] += 1
                b = blocker.get((k, j))
                if b is not None:
                    ep["links"][(ids[j], ids[b[0]])] += 1
                for o in live:
                    if D[j, o] < NEAR:
                        ep["all"].add(ids[o])
            if ep not in new_open:
                new_open.append(ep)
        open_ = new_open

    out = []
    for e in episodes:
        e["len"] = e["t1"] - e["t0"] + 1
        e["steps"] = sum(e["slow"].values())
        c = np.mean(np.array(e["pts"]), 0)
        e["xy"] = [int(round(c[0])), int(round(c[1]))]
        e["base"] = centre is not None and float(np.linalg.norm(c - centre)) < BASE_R
        out.append(e)
    tot = int(jam_steps.sum())
    tot_c = int((jam_steps & carry).sum())
    cause, cause_c, cause_e = collections.Counter(), collections.Counter(), collections.Counter()
    for e in out:
        cause.update(e["cause"])
        cause_c.update(e["cause_c"])
        cause_e.update(e["cause_e"])
    return dict(path=path, head=head, end=int(ts[-1]), has_tr=has_tr, episodes=out, jam=tot, jam_carry=tot_c,
                slow=int(slow.sum()), slow_carry=int((slow & carry).sum()), c_dd=c_dd, c_dw=c_dw, cause=cause, cause_c=cause_c, cause_e=cause_e,
                P=P, alive=alive, jam_steps=jam_steps, carry=carry, centre=centre, min_len=min_len, ids=ids,
                hp_lost=int(sum(max(0, hp[0, j] - hp[-1, j]) for j in range(N))))


def cause_of(t, v, path_v=0.0, touching=False):
    """Ce qui retient un drone lent ce pas, d'après sa trace `tr` (voir le module)."""
    if t is None:
        return "?"
    if t[4] in ("S", "C", "E", "F"):
        return t[4]                                          # manœuvre de trafic en cours
    if t[1] is not None and t[1] < 1.0:
        return t[4] if t[4] in ("B", "Q", "G", "F") else "trafic"   # vitesse coupée : F (forces) ; B, Q, G : anciennes parties
    if t[2] is not None and t[3] is not None and t[2] > 0.2 and t[3] < 0.5 * t[2]:
        return "sécurité"                                    # filtre lidar
    if path_v > max(1.5, 2.5 * v):
        return "tremble"                                     # bouge, mais d'avant en arrière (commandes qui alternent)
    if t[3] is not None and t[3] > 0.3:
        return "poussée" if touching else "cale"           # contre un drone / blessé porté ; sinon mur ou rien de vu                                     # commande gardée, n'avance pas : contact
    return "freiné"


def links_text(links, n=6):
    """A->B (nb de pas) ; A<->B quand les deux se bloquent (face à face)."""
    done, parts = set(), []
    for (a, b), c in links.most_common():
        if (a, b) in done:
            continue
        back = links.get((b, a), 0)
        if back:
            parts.append(f"D{a}<->D{b} ({c}/{back})")
            done |= {(a, b), (b, a)}
        else:
            parts.append(f"D{a}->D{b} ({c})")
            done.add((a, b))
        if len(parts) >= n:
            break
    return ", ".join(parts)


def report(R, top=12):
    h = R["head"]
    name = R["path"].split("/")[-1]
    print(f"\n== {name} : {h.get('carte')} graine {h.get('graine')} @ {h.get('git')}, fin {R['end']}"
          + ("" if R["has_tr"] else "  (boîte noire sans `tr` : « veut avancer » = a un but, causes inconnues)"))
    long_ = [e for e in R["episodes"] if e["len"] >= R["min_len"]]
    far = [e for e in long_ if not e["base"]]
    print(f"  pas-drone lents {R['slow']} (porteurs {R['slow_carry']}) ; en bouchon {R['jam']} (porteurs {R['jam_carry']})")
    print(f"  épisodes >= {R['min_len']} pas : {len(long_)} (hors base {len(far)}), "
          f"pas-drone {sum(e['steps'] for e in long_)} (hors base {sum(e['steps'] for e in far)}), "
          f"durée médiane {int(np.median([e['len'] for e in long_])) if long_ else 0}, "
          f"plus long {max((e['len'] for e in long_), default=0)}")
    print(f"  contacts sans pv : drone-drone {R['c_dd']} pas-paire, drone-blessé porté {R['c_dw']} ; pv perdus (tous) {R['hp_lost']}")
    for lab, key in (("porteurs", "cause_c"), ("à vide", "cause_e")):
        tot = sum(R[key].values()) or 1
        print(f"  causes, {lab} en bouchon ({sum(R[key].values())} pas-drone) : "
              + ", ".join(f"{k} {100 * v / tot:.0f} %" for k, v in R[key].most_common(7)))
    print(f"  {'pas':>11s} {'durée':>5s} {'p-d':>5s} {'lieu':>12s} {'où':4s}  lents (rôle)                     liens")
    for e in sorted(long_, key=lambda e: -e["steps"])[:top]:
        who = " ".join(f"D{i}{e['roles'][i].most_common(1)[0][0]}:{c}" for i, c in e["slow"].most_common(5))
        print(f"  {e['t0']:5d}-{e['t1']:<5d} {e['len']:5d} {e['steps']:5d} {str(tuple(e['xy'])):>12s} "
              f"{'base' if e['base'] else 'loin':4s}  {who:32s} {links_text(e['links'])}"
              + (f"  contacts {e['contact']}" if e["contact"] else "")
              + "  [" + ", ".join(f"{k} {v}" for k, v in e["cause"].most_common(3)) + "]")


def walls_of(carte):
    """Vrais murs de la carte (booléens, ligne 0 = haut), mis en cache dans debug_export/slam/murs_CARTE.npy. Le premier
    appel construit la carte avec le simulateur (sous xvfb-run sans écran). None si impossible."""
    import os
    root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    cache = os.path.join(root, "debug_export", "slam", f"murs_{carte}.npy")
    if os.path.exists(cache):
        return np.load(cache)
    try:
        sys.path[:0] = [os.path.join(root, "src"), os.path.join(root, "perf")]
        os.environ.setdefault("SWARM_RESCUE_USE_SHADERS", "false")
        from bench import find_map
        from swarm_rescue.simulation.reporting.explored_map import ExploredMap
        from swarm_rescue.solutions.agent_slam.drone import SlamDrone
        m = find_map(carte)(drone_type=SlamDrone)
        em = getattr(m, "explored_map", None) or ExploredMap()
        em.initialize_walls(m.playground)
        w = em._map_playground < 128
        os.makedirs(os.path.dirname(cache), exist_ok=True)
        np.save(cache, w)
        return w
    except Exception as e:                                  # pas d'écran, carte inconnue : traces seules
        print(f"  (murs indisponibles : {e})")
        return None


def draw_walls(ax, head):
    w = walls_of(head.get("carte")) if head.get("carte") else None
    if w is None:
        return
    sx, sy = head.get("size") or (w.shape[1], w.shape[0])
    ax.imshow(np.where(w, 0.35, 1.0), cmap="gray", vmin=0, vmax=1, extent=(-sx / 2, sx / 2, -sy / 2, sy / 2),
              origin="upper", zorder=0)


def png(R, out):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    P, A, J = R["P"], R["alive"], R["jam_steps"]
    fig, ax = plt.subplots(figsize=(12, 8), dpi=110)
    draw_walls(ax, R["head"])
    pts = P[A]
    ax.scatter(pts[::3, 0], pts[::3, 1], s=1, c="0.85", lw=0)
    jc = P[J & R["carry"]]
    je = P[J & ~R["carry"]]
    ax.scatter(je[:, 0], je[:, 1], s=3, c="tab:blue", alpha=0.25, lw=0, label="à vide en bouchon")
    ax.scatter(jc[:, 0], jc[:, 1], s=3, c="tab:orange", alpha=0.35, lw=0, label="porteur en bouchon")
    if R["centre"] is not None:
        ax.add_patch(plt.Circle(R["centre"], BASE_R, fill=False, ls="--", color="tab:green"))
    for e in sorted([e for e in R["episodes"] if e["len"] >= R["min_len"]], key=lambda e: -e["steps"])[:12]:
        ax.annotate(f"{e['t0']}-{e['t1']}\n{e['steps']} p-d", e["xy"], fontsize=7, ha="center")
    ax.set_aspect("equal")
    ax.legend(loc="upper right", fontsize=8, markerscale=4)
    h = R["head"]
    ax.set_title(f"Bouchons {h.get('carte')} graine {h.get('graine')} : pas-drone en bouchon {R['jam']} "
                 f"(porteurs {R['jam_carry']})")
    fig.tight_layout()
    fig.savefig(out)
    print(f"  carte : {out}")


def detail(R, t0, t1, every=5, zoom=None):
    """Un épisode pas à pas : pour chaque drone à moins de NEAR d'un drone lent, position, vitesse, mission, trace `tr`
    (v pilote / après trafic / commande / après sécurité, règle), bloqueur. --zoom : trajectoires sur la fenêtre."""
    head, rows = read(R["path"])
    rows = [r for r in rows if t0 - W <= r["t"] <= t1]
    ids = R["ids"]
    Pall = {r["t"]: {d[0]: d for d in r["dr"]} for r in rows}
    eps = [e for e in R["episodes"] if e["t1"] >= t0 and e["t0"] <= t1]
    main_ = max(eps, key=lambda e: e["steps"]) if eps else None
    involved = set()                                        # drones passés à moins de 150 px du plus gros épisode
    for r in rows:
        if t0 <= r["t"] <= t1 and main_ is not None:
            for d in r["dr"]:
                if not d[4] and math.hypot(d[1] - main_["xy"][0], d[2] - main_["xy"][1]) < 150:
                    involved.add(d[0])
    print(f"\n  détail {t0}-{t1}, drones {sorted(involved)} ; colonnes : D rôle (x, y) v | tr = v pilote > après trafic, "
          f"cmd > après sécurité, règle | bloqueur")
    for r in rows:
        t = r["t"]
        if t < t0 or (t - t0) % every:
            continue
        old = Pall.get(t - W)
        line = []
        for i in sorted(involved):
            d = Pall[t].get(i)
            if d is None or d[4]:
                continue
            v = math.hypot(d[1] - old[i][1], d[2] - old[i][2]) / W if old and i in old else float("nan")
            a = r.get("ag", {}).get(str(i), {})
            role = "P" if d[6] else ROLE.get(str(a.get("b") or a.get("k")), "?")
            tr_ = a.get("tr")
            trs = (f"{tr_[0]:.1f}>{tr_[1]:.1f},{tr_[2]:.2f}>{tr_[3]:.2f}{tr_[4] or ''}" if tr_ else "-")
            line.append(f"D{i}{role}({d[1]:.0f},{d[2]:.0f}) v{v:.1f} [{trs}]")
        print(f"  {t:5d} " + " | ".join(line))
    if zoom:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(figsize=(8, 8), dpi=110)
        draw_walls(ax, head)
        allp = R["P"][R["alive"]]
        ax.scatter(allp[::2, 0], allp[::2, 1], s=1, c="0.88", lw=0)
        cm = plt.get_cmap("tab10")
        box = []
        for n, i in enumerate(sorted(involved)):
            tr_ = [(Pall[t][i][1], Pall[t][i][2], Pall[t][i][6]) for t in sorted(Pall) if t0 <= t <= t1 and i in Pall[t]]
            if not tr_:
                continue
            X = np.array(tr_)
            box.append(X[:, :2])
            ax.plot(X[:, 0], X[:, 1], "-", color=cm(n % 10), lw=1.2, label=f"D{i}" + (" (porte)" if X[:, 2].any() else ""))
            ax.plot(X[0, 0], X[0, 1], "o", color=cm(n % 10), ms=4)
            ax.plot(X[-1, 0], X[-1, 1], ">", color=cm(n % 10), ms=6)
        for t in sorted(Pall):
            if t0 <= t <= t1 and (t - t0) % 20 == 0:
                for w in next(r for r in rows if r["t"] == t).get("wo", []):
                    if w[2]:
                        ax.plot(w[0], w[1], ".", color="tab:red", ms=3)
        if box:
            B_ = np.vstack(box)
            lo, hi = B_.min(0) - 60, B_.max(0) + 60
            ax.set_xlim(lo[0], hi[0])
            ax.set_ylim(lo[1], hi[1])
        ax.set_aspect("equal")
        ax.legend(fontsize=8)
        ax.set_title(f"{head.get('carte')} graine {head.get('graine')}, pas {t0}-{t1} (o début, > fin, rouge : blessés portés)")
        fig.tight_layout()
        fig.savefig(zoom)
        print(f"  zoom : {zoom}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("parties", nargs="+")
    ap.add_argument("--min", type=int, default=15, help="durée minimale d'un épisode listé (pas)")
    ap.add_argument("--top", type=int, default=12)
    ap.add_argument("--t0", type=int, default=0)
    ap.add_argument("--t1", type=int, default=10 ** 9)
    ap.add_argument("--sans-tr", action="store_true", help="« veut avancer » = a un but hors idle / retour, même si la "
                    "boîte noire a `tr` (pour comparer à une boîte noire ancienne)")
    ap.add_argument("--png", help="carte des bouchons (une partie ; plusieurs : suffixe _N)")
    ap.add_argument("--detail", help="T0:T1 : l'épisode pas à pas (une partie)")
    ap.add_argument("--every", type=int, default=5)
    ap.add_argument("--zoom", help="avec --detail : trajectoires de la fenêtre (.png)")
    a = ap.parse_args()
    try:
        sys.stdout.reconfigure(encoding="utf-8")
    except Exception:
        pass
    for n, p in enumerate(a.parties):
        R = analyse(p, a.t0, a.t1, a.min, a.sans_tr)
        report(R, a.top)
        if a.png:
            png(R, a.png if len(a.parties) == 1 else a.png.replace(".png", f"_{n}.png"))
        if a.detail:
            t0, t1 = (int(x) for x in a.detail.split(":"))
            detail(R, t0, t1, a.every, a.zoom)


if __name__ == "__main__":
    main()
