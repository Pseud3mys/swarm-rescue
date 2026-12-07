"""Comparaison LARGE de deux parties (ou deux séries de parties) : balaie tout ce qui est mesurable dans les journaux et
signale ce qui a empiré, pour savoir où creuser. Marche avec les journaux de l'agent réel (perf/record_debug.py :
log_*.json) et ceux des modèles (perf/modele_ref.py log ... : même format, plus l'exploration au cours du temps).

    python perf/compare_runs.py A.json B.json                       # A = référence (avant), B = à juger (après)
    python perf/compare_runs.py --a 'dossier1/log_F02*.json' --b 'dossier2/log_F02*.json'   # séries : moyennes
    options : --tranche 500 (largeur des tranches de temps), --tout (toutes les lignes, pas seulement les écarts)

Mesures (toutes en pas ; « drone-pas » = somme sur les drones) :
  sauvetages      1er, 5e, 10e, 15e, 20e, dernier, moyen ; chaque k-ième sauvetage ; sauvés / total ; score
  découverte      k-ième blessé connu (5e, 10e, dernier) ; attente connu -> pris (moyenne, max) ; blessés connus libres en
                  même temps (max), blessés-pas d'attente
  orphelins       blessé connu libre que personne ne vise (cible à < 60 px) : blessés-pas, plus longue durée
  temps mort      drone-pas sans tâche (IDLE / RELAY) ALORS QU'un blessé orphelin existe
  occupation      part du temps par mission (toute la partie et par tranche) ; drone le plus inoccupé
  mouvement       distance parcourue (totale, par mission, par sauvetage) ; arrêté pendant une mission de déplacement
  hésitations     changements de mission, retours A -> B -> A en moins de 60 pas
  exploration     finale ; pas où 50 / 90 / 97 % (si le journal a la courbe)
  pertes          morts (et quand), chocs
  (journaux du modèle seulement) temps de chaque blessé = découverte + latence d'information + attente + aller + retour,
                  moyenne et dernier sauvé ; cohésion : groupe radio moyen, drones seuls, âge de l'info, blessés sus tard
Une ligne est marquée « PIRE » si B est moins bon que A au-delà d'un seuil (absolu ET relatif), « mieux » dans l'autre
sens. En tête : les écarts classés, du plus gros au plus petit.
"""
from __future__ import annotations

import argparse
import ast
import collections
import glob
import json
import math
import os

import numpy as np

MOVING = {"EXPLORE", "GOTO_WOUNDED", "CARRY", "DROP", "VERIFY", "RECEIVE", "RETURN"}
FREE = {"IDLE", "RELAY"}


def val(x):
    if isinstance(x, str):
        try:
            return ast.literal_eval(x)
        except (ValueError, SyntaxError):
            return x
    return x


def track(series, tol=60.0):
    """Suit les blessés connus libres d'une liste à l'autre (positions à moins de tol px) : [(connu, pris ou None, pos)]."""
    live, out = [], []
    for t, L in series:
        nxt, used = [], set()
        for k, (t0, p) in enumerate(live):
            j = min(((math.dist(p, q), j) for j, q in enumerate(L) if j not in used), default=(1e9, -1))
            if j[0] < tol:
                used.add(j[1])
                nxt.append((t0, L[j[1]]))
            else:
                out.append((t0, t, p))
        for j, q in enumerate(L):
            if j not in used:
                nxt.append((t, q))
        live = nxt
    out += [(t0, None, p) for t0, p in live]
    return out


def profile(path, slice_=500):
    d = json.load(open(path))
    s = {k: val(v) for k, v in d.get("summary", {}).items()}
    tr, miss = d.get("trace", []), d.get("missions", [])
    end = int(s.get("steps") or (max(x[0] for x in tr) if tr else 0))
    P = collections.OrderedDict()
    sec = lambda name: P.setdefault(name, collections.OrderedDict())

    # ---- sauvetages
    r = sorted(int(x) for x in (s.get("rescues") or []))
    total = int(s.get("total") or len(r))
    S = sec("sauvetages")
    for k in (1, 5, 10, 15, 20):
        if total >= k:
            S[f"{k}e sauvetage"] = (r[k - 1] if len(r) >= k else np.nan, -1)
    S["dernier sauvetage"] = (r[-1] if len(r) == total and r else np.nan, -1)
    S["sauvetage moyen"] = (float(np.mean(r)) if r else np.nan, -1)
    S["sauvés"] = (len(r), +1)
    S["total blessés"] = (total, 0)
    sc = s.get("score")
    if isinstance(sc, dict) and sc.get("final") is not None:
        S["score"] = (float(sc["final"]), +1)
        for k, lab in (("rescued_pct", "score : sauvés %"), ("explo", "score : exploration %"),
                       ("health_ret", "score : santé rendue %"), ("time_score", "score : vitesse %")):
            if sc.get(k) is not None:
                S[lab] = (float(sc[k]), +1)
    S["fin de partie"] = (end, 0)
    each = r

    # ---- blessés connus (liste des connus libres toutes les 10 pas)
    W = [(int(t), [tuple(p) for p in L]) for t, L in d.get("wounded", [])]
    D = sec("découverte et attente")
    if W:
        tk = track(W)
        known = sorted(t0 for t0, _, _ in tk)
        for k in (5, 10):
            if len(known) >= k:
                D[f"{k}e blessé connu"] = (known[k - 1], -1)
        D["dernier blessé connu"] = (known[-1] if known else np.nan, -1)
        waits = [(t1 if t1 is not None else end) - t0 for t0, t1, _ in tk]
        D["attente connu -> pris, moyenne"] = (float(np.mean(waits)) if waits else 0.0, -1)
        D["attente connu -> pris, max"] = (max(waits) if waits else 0, -1)
        D["connus libres en même temps, max"] = (max(len(L) for _, L in W), 0)
        D["blessés-pas d'attente"] = (sum(len(L) for _, L in W) * 10, -1)
    # ---- trace : occupation, orphelins, temps mort, distance
    by_t = collections.defaultdict(list)
    for row in tr:
        by_t[int(row[0])].append(row)
    Wd = dict(W)
    occ, occ_sl = collections.Counter(), collections.defaultdict(collections.Counter)
    free_per = collections.Counter()
    dist_k, stop_k = collections.Counter(), collections.Counter()
    last = {}
    orphan_ws, dead_time, streak, best_streak = 0, 0, collections.Counter(), 0
    for t in sorted(by_t):
        rows = by_t[t]
        tg = [row[6] for row in rows if row[6] is not None and row[5] in ("GOTO_WOUNDED", "VERIFY", "EXPLORE")]
        orph = [w for w in Wd.get(t, []) if not any(math.dist(w, g) < 60 for g in tg)]
        orphan_ws += 10 * len(orph)
        cur = set()
        for w in orph:
            key = (round(w[0] / 40), round(w[1] / 40))
            cur.add(key)
            streak[key] += 10
            best_streak = max(best_streak, streak[key])
        for key in list(streak):
            if key not in cur:
                del streak[key]
        for row in rows:
            _, i, x, y, sp, kind = row[:6]
            occ[kind] += 10
            occ_sl[t // slice_][kind] += 10
            if kind in FREE:
                free_per[i] += 10
                if orph:
                    dead_time += 10
            if kind in MOVING and sp is not None and float(sp) < 0.5:
                stop_k[kind] += 10
            if i in last:
                dist_k[kind] += math.dist(last[i], (x, y))
            last[i] = (x, y)
    O = sec("occupation (part du temps)")
    tot = sum(occ.values()) or 1
    for k in ("EXPLORE", "GOTO_WOUNDED", "CARRY", "IDLE", "RELAY", "VERIFY", "DROP", "RETURN"):
        if occ[k]:
            O[f"{k} %"] = (100 * occ[k] / tot, -1 if k in FREE else 0)
    O["sans tâche (IDLE + RELAY) %"] = (100 * sum(occ[k] for k in FREE) / tot, -1)
    O["temps mort : sans tâche avec un blessé orphelin (drone-pas)"] = (dead_time, -1)
    O["drone le plus inoccupé (pas)"] = (max(free_per.values()) if free_per else 0, -1)
    T = sec(f"par tranche de {slice_} pas : sans tâche % / exploration % / portage %")
    for b in sorted(occ_sl):
        c = occ_sl[b]
        n = sum(c.values()) or 1
        T[f"{b * slice_}-{(b + 1) * slice_} sans tâche %"] = (100 * sum(c[k] for k in FREE) / n, -1)
        T[f"{b * slice_}-{(b + 1) * slice_} exploration %"] = (100 * c["EXPLORE"] / n, 0)
        T[f"{b * slice_}-{(b + 1) * slice_} portage %"] = (100 * c["CARRY"] / n, 0)
    Or = sec("blessés orphelins (connus, libres, personne ne les vise)")
    if W:
        Or["blessés-pas orphelins"] = (orphan_ws, -1)
        Or["plus longue durée orphelin"] = (best_streak, -1)
    M = sec("mouvement")
    td = sum(dist_k.values())
    M["distance totale (px)"] = (td, 0)
    for k in ("EXPLORE", "GOTO_WOUNDED", "CARRY", "IDLE", "RELAY"):
        if dist_k[k]:
            M[f"distance {k} (px)"] = (dist_k[k], 0)
    M["distance par sauvetage (px)"] = (td / len(r) if r else np.nan, -1)
    M["arrêté en mission de déplacement (drone-pas)"] = (sum(stop_k.values()), -1)
    H = sec("hésitations")
    H["changements de mission"] = (len(miss), -1)
    seq = collections.defaultdict(list)
    for m in miss:
        seq[m[1]].append((int(m[0]), m[2]))
    flips = sum(1 for L in seq.values() for a, b, c in zip(L, L[1:], L[2:]) if a[1] == c[1] != b[1] and c[0] - a[0] < 60)
    H["retours A -> B -> A en < 60 pas"] = (flips, -1)
    X = sec("exploration")
    if s.get("explo") is not None:
        X["exploration finale %"] = (float(s["explo"]), +1)
    if s.get("explo_double") is not None:
        X["exploration en double % (cases déjà vues par un autre)"] = (float(s["explo_double"]), -1)
    ets = d.get("explo_ts")
    if ets:
        for q in (50, 90, 97):
            X[f"exploré {q} % au pas"] = (next((t for t, c in ets if c >= q), np.nan), -1)
    pb = s.get("par_blesse")                                # journaux du modèle : temps de chaque blessé, cohésion
    if pb:
        T_ = sec("temps par blessé (découverte + latence d'info + attente + aller + retour)")
        rows = list(pb.values())
        names = ("découverte", "latence d'information", "attente", "aller", "retour")
        for k, nm in enumerate(names):
            T_[f"{nm}, moyenne (pas)"] = (float(np.mean([x[k] for x in rows])), -1)
        dern = max(rows, key=lambda x: x[-1])
        for k, nm in enumerate(names):
            T_[f"{nm}, dernier sauvé (pas)"] = (dern[k], -1)
    co = s.get("cohesion")
    if co:
        C_ = sec("cohésion")
        C_["groupe radio moyen d'un drone (drones)"] = (co["groupe"], 0)
        C_["drones seuls %"] = (co["seul"], 0)
        C_["âge de ce qu'un drone sait d'un autre (pas)"] = (co["age"], -1)
        C_["blessés sus tard % (latence > 100 pas)"] = (co["tard"], -1)
        if "trouveur" in co:
            C_["blessés portés par leur trouveur %"] = (co["trouveur"], 0)
    L_ = sec("pertes")
    dl = s.get("dead_list") or []
    L_["morts"] = (int(s.get("dead") or len(dl)), -1)
    for k, x in enumerate(sorted(x[0] for x in dl)):
        L_[f"mort n°{k + 1} au pas"] = (x, 0)
    if "hits" in d:
        L_["chocs"] = (len(d["hits"]), -1)
    return P, each, str(s.get("source", os.path.basename(path)))


def mean_profiles(paths, slice_):
    Ps = [profile(p, slice_) for p in paths]
    out = collections.OrderedDict()
    for P, _, _ in Ps:
        for sname, sec in P.items():
            o = out.setdefault(sname, collections.OrderedDict())
            for k, (v, dirn) in sec.items():
                o.setdefault(k, ([], dirn))[0].append(v)
    for sname in out:
        out[sname] = collections.OrderedDict((k, (float(np.nanmean(v)) if not all(np.isnan(v)) else np.nan, d, len(v)))
                                             for k, (v, d) in out[sname].items())
    n = max(len(e) for _, e, _ in Ps)
    each = [float(np.mean([e[i] for _, e, _ in Ps if len(e) > i])) if any(len(e) > i for _, e, _ in Ps) else np.nan for i in range(n)]
    return out, each, [src for _, _, src in Ps]


def judge(a, b, d, name):
    """(gravité = écart en nombre de seuils, positif si B pire ; écart relatif ; étiquette)."""
    if d == 0 or np.isnan(a) or np.isnan(b):
        return 0.0, 0.0, ""
    worse = (b - a) * (-d)                                  # > 0 : B pire
    if name.startswith("score"):
        tol = 0.5
    elif "%" in name and "pas" not in name.split("%")[-1]:
        tol = 2.0
    elif "pas" in name or "attente" in name or "sauvetage" in name or "connu" in name:
        tol = max(50.0, 0.05 * abs(a))
    else:
        tol = max(1.0, 0.15 * abs(a))
    rel = worse / max(abs(a), 1e-9)
    if abs(worse) <= tol:
        return worse / tol, rel, ""
    return worse / tol, rel, "PIRE" if worse > 0 else "mieux"


def fmt(x):
    if x is None or (isinstance(x, float) and np.isnan(x)):
        return "-"
    return f"{x:.1f}" if abs(x) < 100 and x != int(x) else f"{x:.0f}"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("files", nargs="*")
    ap.add_argument("--a", nargs="*", default=[])
    ap.add_argument("--b", nargs="*", default=[])
    ap.add_argument("--tranche", type=int, default=500)
    ap.add_argument("--tout", action="store_true")
    a = ap.parse_args()
    ga = sorted(f for g in (a.a or a.files[:1]) for f in glob.glob(g))
    gb = sorted(f for g in (a.b or a.files[1:2]) for f in glob.glob(g))
    if not ga or not gb:
        raise SystemExit("il faut A et B (fichiers ou motifs)")
    A, ea, sa = mean_profiles(ga, a.tranche)
    B, eb, sb = mean_profiles(gb, a.tranche)
    print(f"A ({len(ga)}) : " + " ; ".join(sa))
    print(f"B ({len(gb)}) : " + " ; ".join(sb))
    rows = []
    for sname in list(A) + [s for s in B if s not in A]:
        for k in list(A.get(sname, {})) + [k for k in B.get(sname, {}) if k not in A.get(sname, {})]:
            va, d, _ = A.get(sname, {}).get(k, (np.nan, 0, 0))
            vb, d2, _ = B.get(sname, {}).get(k, (np.nan, 0, 0))
            g, rel, tag = judge(va, vb, d or d2, k)
            rows.append((sname, k, va, vb, g, rel, tag))
    flagged = sorted((r for r in rows if r[6]), key=lambda r: (r[6] != "PIRE", -abs(r[4])))
    print("\n=== Écarts marqués : PIRE d'abord (B moins bon que A), puis mieux ; classés par nombre de seuils dépassés")
    for sname, k, va, vb, g, rel, tag in flagged:
        print(f"  {tag:5s} {k:58s} A {fmt(va):>8s}  B {fmt(vb):>8s}  ({f"{100 * rel:+.0f} %" if va else "était 0"}, x{abs(g):.1f} seuil)   [{sname}]")
    if not flagged:
        print("  aucun")
    print("\n=== Détail")
    cur = None
    for sname, k, va, vb, g, rel, tag in rows:
        if not (a.tout or tag or sname in ("sauvetages", "découverte et attente", "pertes")):
            continue
        if sname != cur:
            print(f"-- {sname}")
            cur = sname
        dv = vb - va if not (np.isnan(va) or np.isnan(vb)) else np.nan
        print(f"  {k:60s} A {fmt(va):>8s}  B {fmt(vb):>8s}  B-A {fmt(dv):>8s}  {tag}")
    print("\n-- chaque sauvetage (k-ième : A / B / B-A)")
    n = max(len(ea), len(eb))
    line = []
    for i in range(n):
        x = ea[i] if i < len(ea) else np.nan
        y = eb[i] if i < len(eb) else np.nan
        line.append(f"{i + 1:>2}: {fmt(x)}/{fmt(y)} ({'+' if y - x >= 0 else ''}{fmt(y - x)})" if not (np.isnan(x) or np.isnan(y))
                    else f"{i + 1:>2}: {fmt(x)}/{fmt(y)}")
    for k in range(0, n, 5):
        print("  " + "   ".join(line[k:k + 5]))


if __name__ == "__main__":
    main()
