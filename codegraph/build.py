"""Carte du dépôt (v2) : extraction -> hiérarchie stable -> importance, noms, voisins, santé des fichiers -> un modèle
JSON (pour les agents : codegraph/query.py) et une page (codegraph/carte.html).

    python -m codegraph.build              # met à jour codegraph/out/state.json (stabilité) et écrit la page
    python -m codegraph.build --fresh      # repart de zéro (oublie la partition précédente)

Réglages propres au dépôt : codegraph/config.json (facultatif)
  "names": {"g5": "Agent"}               nom donné à la main à un groupe (suit le groupe : identifiants stables)
  "views": [{"file": "...", "title": "...", "href": "..."}]   vue écrite à la main rattachée au groupe du fichier
  "exclude": ["TD_slam"]                 dossiers retirés de la carte. Sans ce réglage, ce qui n'est relié au reste par
                                         aucun lien de code est montré à part (projets à part, fichiers isolés).
"""
from __future__ import annotations

import argparse
import datetime
import json
import subprocess
import sys
from collections import Counter, defaultdict
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
OUT = HERE / "out"
PAGE = HERE / "carte.html"
VIEWER = HERE / "viewer"                     # page.html + style.css + core.js, layout.js, flow_core.js, ui.js, flow_ui.js
CONFIG = HERE / "config.json"


def _git(*args) -> str:
    try:
        return subprocess.run(["git", "-C", str(ROOT), *args], capture_output=True, text=True, timeout=10,
                              encoding="utf8", errors="replace").stdout.strip()
    except Exception:
        return ""


def build(fresh: bool = False, use_git: bool = True) -> dict:
    from codegraph import cluster as C
    from codegraph.extract import extract, file_graph
    from codegraph.metrics import file_metrics

    if not use_git:                                    # le cœur ne dépend pas de git : liste des fichiers par le disque,
        import codegraph.extract as X                  # pas de co-changements, pas de révision
        import codegraph.metrics as M
        X.list_files = lambda root, _f=X.list_files: _f(root, git=False)
        M.cochange = lambda *a, **k: ({}, {})
        globals()["_git"] = lambda *a: ""
    cfg = json.loads(CONFIG.read_text(encoding="utf8")) if CONFIG.exists() else {}
    excl = tuple(d.strip("/") + "/" for d in cfg.get("exclude", []))
    if excl:
        import codegraph.extract as X
        X.list_files = lambda root, _f=X.list_files, **k: [f for f in _f(root, **k) if not f.startswith(excl)]
    g = extract(ROOT)
    state_path = OUT / "state.json"
    state = {} if fresh else C.load_state(state_path)
    h = C.hierarchy(g, state)
    B, A, apart = h["B"], h["A"], h["apart"]

    def nm(cid, auto):                                         # config.json > automatique (petit modèle : à la fin)
        return cfg.get("names", {}).get(cid) or auto
    pr_f = C.pagerank_files(g)
    DG = C.build_graph(g, hub_damp=False, directed=True)
    role = C.roles(DG)
    pr_s = C.pagerank_symbols(g)
    rank_f = {f: i + 1 for i, f in enumerate(sorted(pr_f, key=lambda f: -pr_f[f]))}

    # ---- groupes
    members = defaultdict(list)
    for f, gid in B.items():
        members[gid].append(f)
    groups = {}
    for gid, fs in members.items():
        fs.sort(key=lambda f: -pr_f.get(f, 0))
        auto = C.auto_name(fs, pr_f)
        central = C.representative(DG, fs, pr_f)
        desc = next((g["files"][f]["doc"] for f in fs if g["files"][f]["doc"]), "")
        groups[gid] = {"id": gid, "auto": auto, "name": nm(gid, auto), "arch": A[gid],
                       "files": fs, "central": central, "desc": desc,
                       "lines": sum(g["files"][f]["lines"] for f in fs),
                       "dirs": Counter(C.dir_of(f) for f in fs).most_common()}
    archs = defaultdict(list)
    for gid, a in A.items():
        archs[a].append(gid)
    arch_out = {}
    for a, gids in archs.items():
        gids.sort(key=lambda x: -len(groups[x]["files"]))
        afiles = [f for x in gids for f in groups[x]["files"]]
        arch_out[a] = {"id": a, "groups": gids, "name": nm(a, C.coarse_name(afiles)),
                       "files": sum(len(groups[x]["files"]) for x in gids)}
    names = {gid: x["name"] for gid, x in groups.items()}

    # ---- arbre complet : dépôt -> blocs -> groupes -> sous-groupes ... -> fichiers ; chaque écran de la page
    # montre une boîte et ses deux niveaux suivants
    T = h["T"]
    path = {f: ["root", A[B[f]], B[f]] + T.get(f, []) for f in B}
    clusters = {}

    def info(cid, fs, parent, name, gid, children, direct):
        fs = sorted(fs, key=lambda f: -pr_f.get(f, 0))
        clusters[cid] = {"id": cid, "name": name, "parent": parent, "g": gid, "children": children,
                         "files": sorted(direct), "n": len(fs), "lines": sum(g["files"][f]["lines"] for f in fs),
                         "central": C.representative(DG, fs, pr_f),
                         "desc": next((g["files"][f]["doc"] for f in C.representative(DG, fs, pr_f, 5) + fs
                                       if g["files"][f]["doc"]), ""),
                         "dirs": Counter(C.dir_of(f) for f in fs).most_common(6)}

    by_prefix = defaultdict(list)                      # id -> fichiers dessous
    for f, p_ in path.items():
        for cid in p_:
            by_prefix[cid].append(f)
    for f, p_ in path.items():
        for d in range(len(p_)):
            cid = p_[d]
            if cid in clusters:
                continue
            fs = by_prefix[cid]
            kids = sorted({path[x][d + 1] for x in fs if len(path[x]) > d + 1},
                          key=lambda k: (-len(by_prefix[k]), k))
            direct = [x for x in fs if len(path[x]) == d + 1]
            if d == 0:
                name, gid, parent = ROOT.name, None, None
            elif d == 1:
                name, gid, parent = ("À part" if cid in apart else arch_out[cid]["name"]), None, "root"
            elif d == 2:
                name, gid, parent = ("Fichiers isolés" if apart.get(cid) == "isolé" else groups[cid]["name"]), cid, p_[1]
            else:
                parent = p_[d - 1]
                name = nm(cid, C.sub_name(fs, by_prefix[parent], pr_f, DG))
                gid = p_[2]
            info(cid, fs, parent, name, gid, kids, direct)
            if d in (1, 2) and cid in apart:
                clusters[cid]["apart"] = apart[cid]

    # ---- vues écrites à la main rattachées
    for v in cfg.get("views", []):
        gid = B.get(v.get("file"))
        if gid:
            groups[gid].setdefault("views", []).append({"title": v["title"], "href": v["href"]})

    # ---- fichiers et symboles
    health = file_metrics(g, B, ROOT, names)
    nb_text = C.text_neighbours(g)
    syms_by_file = defaultdict(list)
    for sid, s in g["symbols"].items():
        syms_by_file[s["file"]].append(sid)
    files = {}
    for f, info in g["files"].items():
        files[f] = {"g": B[f], "path": path[f], "role": role.get(f, "isolé"), "lines": info["lines"], "doc": info["doc"], "pr": round(pr_f.get(f, 0), 6),
                    "rank": rank_f.get(f), "syms": sorted(syms_by_file[f], key=lambda s: g["symbols"][s]["line"]),
                    "text": nb_text.get(f, []), "health": health[f], "error": info["error"], "sk": info.get("sk", [])}
    symbols = {sid: {"n": s["name"], "q": s["qual"], "k": s["kind"], "l": s["line"], "e": s["end"], "d": s["doc"],
                     "f": s["file"], "pr": round(pr_s.get(sid, 0), 6),
                     **({"sk": s["sk"]} if s.get("sk") else {}), **({"st": s["st"]} if s.get("st") else {})} for sid, s in g["symbols"].items()}
    fg = file_graph(g)
    fedges = [[a, b, dict(k)] for (a, b), k in sorted(fg.items()) if not b.startswith("artifact:")]
    sedges = [[e["src"], e["dst"], e["w"], e["kind"][0]] for e in g["edges"] if e["kind"] in ("uses", "inherits")]
    artifacts = defaultdict(list)
    for e in g["edges"]:
        if e["kind"] == "data":
            artifacts[e["dst"][len("artifact:"):]].append(e["src"])
    rev = _git("log", "-1", "--format=%h %cs")
    dirty = bool(_git("status", "--porcelain", "--", "*.py"))
    model = {
        "meta": {"generated": datetime.datetime.now().strftime("%Y-%m-%d %H:%M"),
                 "rev": rev + (" + modifications locales" if dirty else ""), "root": str(ROOT).replace("\\", "/"),
                 "method": h["method"], "moved": h["moved"], "repo": ROOT.name},
        "archs": arch_out, "groups": groups, "clusters": clusters, "files": files, "symbols": symbols,
        "fedges": fedges, "sedges": sedges, "artifacts": dict(artifacts),
    }
    from codegraph.describe import apply_descriptions        # noms / résumés du petit modèle, s'il y en a
    model["meta"]["described"] = apply_descriptions(model, fixed=set(cfg.get("names", {})) | {c for c, k in apart.items() if k != "projet"})
    OUT.mkdir(parents=True, exist_ok=True)
    state_path.write_text(json.dumps(C.new_state(g, h), ensure_ascii=False, indent=0, sort_keys=True),
                          encoding="utf8")
    return model


def render(model: dict) -> str:
    tpl = (VIEWER / "page.html").read_text(encoding="utf8")
    for key, name in [("STYLE", "style.css"), ("CORE", "core.js"), ("LAYOUT", "layout.js"), ("FLOWCORE", "flow_core.js"),
                      ("UI", "ui.js"), ("FLOWUI", "flow_ui.js"),
                      ("CHANGESUI", "changes_ui.js")]:
        tpl = tpl.replace(f"/*__{key}__*/\n", (VIEWER / name).read_text(encoding="utf8"))
    from codegraph.docmap import page_model
    model = page_model(model)                          # la page montre aussi les docs, par sections
    payload = json.dumps(model, ensure_ascii=False, separators=(",", ":")).replace("</", "<\\/")
    return tpl.replace("/*__DATA__*/null", payload)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--fresh", action="store_true", help="oublie la partition précédente")
    ap.add_argument("--out", type=Path, default=PAGE)
    ap.add_argument("--no-git", action="store_true", help="sans git (liste des fichiers par le disque, sans historique)")
    a = ap.parse_args(argv)
    m = build(a.fresh, use_git=not a.no_git)
    (OUT / "model.json").write_text(json.dumps(m, ensure_ascii=False), encoding="utf8")
    a.out.write_text(render(m), encoding="utf8")
    if not a.no_git:
        from codegraph import changes
        changes.write_js()                               # l'onglet Changements de la page
    n_h = sum(1 for f in m["files"].values() if f["health"]["score"] > 0)
    print(f"{len(m['files'])} fichiers, {len(m['symbols'])} symboles, {len(m['groups'])} groupes dans "
          f"{len(m['archs'])} blocs ({m['meta']['method']}) ; {len(m['meta']['moved'])} fichier(s) ont changé de "
          f"groupe depuis la dernière fois ; {n_h} fichiers avec au moins un indice de rangement")
    for a_ in sorted(m["archs"].values(), key=lambda x: -x["files"]):
        print(f"  {a_['id']} {a_['name']} ({a_['files']} fichiers)")
        for gid in a_["groups"]:
            gr = m["groups"][gid]
            print(f"     {gid:>4} {gr['name']:<45} {len(gr['files']):>3} fichiers  centraux : "
                  + ", ".join(f.rsplit("/", 1)[-1] for f in gr["central"]))
    deep = Counter(len(f["path"]) - 3 for f in m["files"].values())
    print("profondeur sous les groupes : " + ", ".join(f"{k} niveau(x) {v} fichiers" for k, v in sorted(deep.items()))
          + f" ; {len(m['clusters'])} boîtes en tout, la plus grosse a "
          f"{max(len(c['children']) + len(c['files']) for c in m['clusters'].values())} éléments directs")
    from codegraph.describe import rel
    print(f"écrit : {rel(a.out)} et {rel(OUT / 'model.json')}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
