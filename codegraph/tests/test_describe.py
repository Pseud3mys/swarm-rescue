"""Tests du framework de noms / descriptions (codegraph/describe.py), sans modèle : le « petit modèle » est simulé
(mock_answer ne voit que le texte des paquets, comme un chat), avec ou sans réponses défectueuses.

    .venv312/Scripts/python -m pytest codegraph/tests -q
"""
from __future__ import annotations

import copy
import json
from collections import Counter

import pytest

from codegraph import describe as D


@pytest.fixture(scope="module")
def model():
    return D.load_model()


def box_of_size(model, lo, hi, leaf=False):
    """Une boîte de lo à hi fichiers (les identifiants changent avec la partition : on choisit par la taille)."""
    C = model["clusters"]
    ok = [c for c, K in C.items() if c != "root" and lo <= K["n"] <= hi and (not leaf or not K["children"])
          and (leaf or K["children"])]
    return sorted(ok, key=lambda c: (C[c]["n"], c))[0]


@pytest.fixture(scope="module")
def full(model):
    """Un passage complet sur tout le dépôt, avec contrôle de l'ordre et des tailles à chaque paquet."""
    d = D.Describer(model, cache={})
    seen_tasks = []

    def answer(text):
        ids = [line.split()[2] for line in text.splitlines() if line.startswith("### tâche ")]
        for j in ids:
            assert all(d.done(x) for x in d.jobs[j]["deps"]), f"{j} demandé avant ses dépendances"
        seen_tasks.extend(ids)
        return D.mock_answer(text)

    journal = D.run(d, answer, log=lambda *a: None)
    return d, journal, seen_tasks


def test_graphe_des_taches(model):
    d = D.Describer(model, cache={})
    for j in d.jobs.values():
        for x in j["deps"]:
            assert x in d.jobs, (j["id"], x)
    # sans cycle : chaque tâche a une profondeur finie
    depth = {}

    def dep(j, stack=()):
        assert j not in stack, "cycle"
        if j not in depth:
            depth[j] = 1 + max((dep(x, stack + (j,)) for x in d.jobs[j]["deps"]), default=0)
        return depth[j]
    for j in d.jobs:
        dep(j)
    # chaque boîte, chaque fichier, chaque classe a sa tâche ; les fonctions sans tâche sont petites ou spéciales
    assert all("b:" + c in d.jobs for c in model["clusters"])
    assert all("f:" + f in d.jobs for f in model["files"])
    for sid, s in model["symbols"].items():
        if s["k"] == "class":
            assert "c:" + sid in d.jobs
        elif "s:" + sid not in d.jobs:
            assert d.is_trivial(sid)


def test_passage_complet(full, model):
    d, journal, seen = full
    assert not d.pending()
    assert len(seen) == len(set(seen)) == len(d.jobs), "chaque tâche demandée une seule fois"
    assert len(journal) <= 12
    names = d.compile()["boxes"]
    for c, K in model["clusters"].items():
        if c != "root":
            assert names[c].get("name"), c
        kids = [names[x]["name"].casefold() for x in K["children"]]
        assert len(kids) == len(set(kids)), f"noms en double sous {c}"


def test_budgets(full):
    d, _, _ = full
    over = []
    for j, job in d.jobs.items():
        t = D.tokens(d.render(j))
        if t > D.BUDGET[job["k"]] * 1.15 + 30:
            over.append((j, t))
    assert not over, over[:5]
    for p in d.packs(list(d.jobs)):
        assert p["tokens"] <= D.PACK_TOKENS + max(D.BUDGET.values()) * 1.2


def test_contexte_utile(full, model):
    """Ce que voit le modèle à chaque niveau : le code d'une fonction, les résumés des enfants, les sœurs à nommer."""
    d, _, _ = full
    meth = next(s for s in model["symbols"] if "s:" + s in d.jobs and model["symbols"][s]["k"] == "method")
    t = d.render("s:" + meth)
    assert "code :" in t and "autres méthodes de la classe" in t
    cls = next(j["ref"] for j in d.jobs.values() if j["k"] == "c" and len(j["deps"]) >= 3)
    t = d.render("c:" + cls)
    assert "méthodes (résumées" in t
    assert any(d.summary(x)[:30] in t for x in d.jobs["c:" + cls]["deps"])
    big = max((c for c in model["clusters"]), key=lambda c: len(model["clusters"][c]["children"]))
    t = d.render("b:" + big)
    for x in model["clusters"][big]["children"]:
        assert f"sous-boîte {x} " in t
    assert "à nommer : " + ", ".join(model["clusters"][big]["children"]) in t


def test_rien_a_refaire(full, model):
    d, _, _ = full
    d2 = D.Describer(model, cache=copy.deepcopy(d.cache))
    assert d2.ready() == [] and d2.pending() == []


def _deep_method(model, d):
    """Une méthode non triviale dans un fichier profond de la carte (beaucoup de boîtes au-dessus)."""
    cands = [s for s in model["symbols"] if "s:" + s in d.jobs and model["symbols"][s]["k"] == "method"]
    return max(cands, key=lambda s: (len(model["files"][model["symbols"][s]["f"]]["path"]), s))


def test_increment_ligne_vide(full, model):
    """Une ligne vide ajoutée dans une méthode ne change pas son contexte : rien à redemander."""
    d, _, _ = full
    sid = _deep_method(model, d)
    s = model["symbols"][sid]
    lines = d.source(s["f"])[:]
    at = s["l"] + 1                                   # 0-based : après la deuxième ligne de la méthode
    lines.insert(at, "")
    m2 = copy.deepcopy(model)                         # ce que referait build : les lignes suivantes descendent d'un cran
    for x in m2["symbols"].values():
        if x["f"] == s["f"]:
            x["l"] += x["l"] > at
            x["e"] += x["e"] > at
    d2 = D.Describer(m2, sources={s["f"]: "\n".join(lines)}, cache=copy.deepcopy(d.cache))
    assert d2.pending() == []


def test_increment_remonte_le_chemin(full, model):
    """Une méthode modifiée : elle seule est redemandée, puis seulement ses ancêtres dont le contexte a changé."""
    d, _, _ = full
    sid = _deep_method(model, d)
    s = model["symbols"][sid]
    lines = d.source(s["f"])[:]
    lines[s["e"] - 1] += "  # verification_altitude_drone"
    d2 = D.Describer(model, sources={s["f"]: "\n".join(lines)}, cache=copy.deepcopy(d.cache))
    assert d2.ready() == ["s:" + sid]
    asked = []

    def answer(text):
        ids = [x.split()[2] for x in text.splitlines() if x.startswith("### tâche ")]
        asked.extend(ids)
        return D.mock_answer(text)
    D.run(d2, answer, log=lambda *a: None)
    cls = "c:" + s["f"] + "::" + s["q"].rsplit(".", 1)[0]
    chain = ["s:" + sid, cls, "f:" + s["f"]] + ["b:" + c for c in reversed(model["files"][s["f"]]["path"])]
    assert asked[0] == "s:" + sid
    assert set(asked) <= set(chain), set(asked) - set(chain)
    # « précédent » montré pour garder les mots
    d3 = D.Describer(model, sources={s["f"]: "\n".join(lines)}, cache=copy.deepcopy(d.cache))
    assert "précédent :" in d3.render("s:" + sid)


def test_increment_contenu_identique(full, model):
    """Le voisinage change (un nouvel appelant), pas le code : la réponse est gardée ; en mode strict, redemandée."""
    d, _, _ = full
    sid = _deep_method(model, d)
    other = next(x for x in model["symbols"] if x != sid and model["symbols"][x]["k"] == "function"
                 and x not in d.callers[sid])
    m2 = copy.deepcopy(model)
    m2["sedges"].append([other, sid, 1, "u"])
    d2 = D.Describer(m2, cache=copy.deepcopy(d.cache))
    assert d2.hash("s:" + sid) != d.hash("s:" + sid)          # le contexte a bien changé
    assert "s:" + sid in d2.kept() and d2.pending() == []
    d3 = D.Describer(m2, cache=copy.deepcopy(d.cache), strict=True)
    assert "s:" + sid in d3.pending()


def test_journal_et_cout(tmp_path):
    D.log_round(3, 35000, 3500, {"acceptées": 10}, out=tmp_path)
    D.log_round(1, 7000, 700, {"acceptées": 2}, out=tmp_path)
    c = D.journal_cost(tmp_path)
    assert c["tours"] == 2 and c["paquets"] == 4 and c["jetons entrée"] == 12000 and c["jetons sortie"] == 1200
    assert c["équivalent API ($)"] == round(12000e-6 * D.PRICE_IN + 1200e-6 * D.PRICE_OUT, 3)


def test_lecture_robuste():
    txt = """Bien sûr ! Voici :
```json
{"id": "a", "resume": "un"}
{"id": "b", "resume": "deux", "noms": {"g1": "Cartes", "g2": "Drones"}}
{"id": "c", "resume": "cassé"
```
{"reponses": [{"id": "d", "resume": "quatre"}]}
{
  "id": "e",
  "resume": "sur plusieurs lignes"
}
J'espère que cela aide."""
    ids = [a["id"] for a in D.parse_answers(txt)]
    assert ids == ["a", "b", "d", "e"]
    assert D.parse_answers(txt)[1]["noms"]["g2"] == "Drones"


def test_refus_puis_repli(model):
    d = D.Describer(model, cache={})
    parent = next(c for c, K in model["clusters"].items() if len(K["children"]) >= 2 and c != "root")
    jid = "b:" + parent
    kids = model["clusters"][parent]["children"]
    bad = json.dumps({"id": jid, "resume": "Une boîte de test pour la carte.",
                      "noms": {x: "Même nom" for x in kids}}, ensure_ascii=False)
    st = d.ingest(bad, expected=[jid])
    assert st == {"refusées": 1}
    t = d.render(jid)
    assert "⚠ réponse précédente refusée" in t and "double" in t
    d.ingest(bad, expected=[jid])
    assert d.cache[jid]["tries"] == 2 and not d.done(jid)
    d.ingest("", expected=[jid])                                # sans réponse : compte aussi
    assert d.cache[jid]["by"] == "repli" and d.done(jid)
    assert "name" not in d.compile()["boxes"].get(kids[0], {})  # le repli ne remplace pas les noms automatiques
    # une bonne réponse avec un mot vide est refusée elle aussi
    d2 = D.Describer(model, cache={})
    noms = {x: f"Partie {i}" for i, x in enumerate(kids)}
    noms[kids[0]] = "Divers"
    st = d2.ingest(json.dumps({"id": jid, "resume": "Une boîte de test.", "noms": noms}), expected=[jid])
    assert st == {"refusées": 1} and "mot vide" in d2.cache[jid]["fb"][0]


def test_reponses_defectueuses_convergent(model):
    """30 % de réponses défectueuses (oublis, doublons, noms trop longs, prose, JSON cassé) sur une partie de la carte."""
    scope = box_of_size(model, 25, 60)
    d = D.Describer(model, cache={}, scope=scope)
    journal = D.run(d, lambda t: D.mock_answer(t, faults=0.3), log=lambda *a: None)
    assert not d.pending()
    refused = sum(r.get("refusées", 0) + r.get("sans réponse", 0) for r in journal)
    fallback = sum(1 for j in d.scope if d.cache[j].get("by") == "repli")
    assert refused > 0
    assert fallback <= 0.05 * len(d.scope), (fallback, len(d.scope))
    assert len(journal) <= 20


def test_portee(model):
    box = box_of_size(model, 3, 8, leaf=True)
    parent = model["clusters"][box]["parent"]
    d = D.Describer(model, cache={}, scope=box)
    assert all(model["files"][d.jobs[j]["ref"]]["path"][-1] == box for j in d.scope if j.startswith("f:"))
    assert "b:" + parent not in d.scope and "b:" + box in d.scope
    D.run(d, D.mock_answer, log=lambda *a: None)
    assert not d.pending() and "b:root" not in d.cache


def test_parallele_identique(model):
    box = box_of_size(model, 8, 20)
    a = D.Describer(model, cache={}, scope=box)
    b = D.Describer(model, cache={}, scope=box)
    D.run(a, D.mock_answer, log=lambda *x: None, workers=1)
    D.run(b, D.mock_answer, log=lambda *x: None, workers=4)
    assert a.compile() == b.compile()


def test_export_import_par_fichiers(model, tmp_path, monkeypatch):
    """Le chemin « chat / sous-agent » : next écrit les paquets, quelqu'un écrit reponse_XX.txt, import relit."""
    monkeypatch.setattr(D, "OUT", tmp_path)
    box = box_of_size(model, 3, 8, leaf=True)
    for _ in range(12):
        D.main(["next", "--scope", box])
        pdir = tmp_path / "paquets"
        packs = sorted(pdir.glob("paquet_*.md"))
        if not packs:
            break
        for p in packs:
            (pdir / p.name.replace("paquet_", "reponse_").replace(".md", ".txt")).write_text(
                D.mock_answer(p.read_text(encoding="utf8")), encoding="utf8")
        D.main(["import", "--scope", box])
    d = D.Describer(model, cache=D.load_cache(tmp_path / "cache.json"), scope=box)
    assert not d.pending()
    ref = D.Describer(model, cache={}, scope=box)
    D.run(ref, D.mock_answer, log=lambda *a: None)
    assert d.compile() == ref.compile()


def test_cout_du_depot(full):
    """Pas un test de justesse : garde un œil sur la taille (Haiku 5.5 : 0,10 $ / 0,50 $ par million de jetons)."""
    d, journal, _ = full
    tin = sum(r["jetons"] for r in journal)
    assert tin < 1_200_000
    kinds = Counter(j["k"] for j in d.jobs.values())
    assert kinds["s"] < 2500


def test_titres_de_fichiers_departages(model):
    """Deux fichiers sœurs avec le même titre (vu avec Haiku sur g7.1) : la boîte doit les départager."""
    d = D.Describer(model, cache={})
    box = next(c for c, K in model["clusters"].items() if len(K["files"]) >= 2 and not K["children"]
               and len({D.stem(f) for f in K["files"]}) == len(K["files"]))     # pas deux __init__.py
    f1, f2 = model["clusters"][box]["files"][:2]
    for f in model["clusters"][box]["files"]:
        d.cache["f:" + f] = {"h": d.hash("f:" + f), "out": {"titre": "Titre " + D.stem(f), "resume": "Un fichier."}}
    for f in (f1, f2):
        d.cache["f:" + f]["out"]["titre"] = "Lancement du modèle"
    d.changed()
    jid = "b:" + box
    assert "titres en double" in d.render(jid)
    st = d.ingest(json.dumps({"id": jid, "resume": "Une boîte de test.", "noms": {}}), expected=[jid])
    assert st == {"refusées": 1} and "titres de fichiers encore en double" in d.cache[jid]["fb"][0]
    ok = {"id": jid, "resume": "Une boîte de test.", "noms": {}, "titres": {D.stem(f2): "Lancement en ligne de commande"}}
    assert d.ingest(json.dumps(ok), expected=[jid]) == {"acceptées": 1}
    assert d.file_title(f2) == "Lancement en ligne de commande" and d.file_title(f1) == "Lancement du modèle"
    assert d.compile()["files"][f2]["titre"] == "Lancement en ligne de commande"
    # le simulateur, qui ne voit que le texte, sait aussi le faire
    d2 = D.Describer(model, cache=copy.deepcopy(d.cache))
    del d2.cache[jid]
    d2.changed()
    p = d2.packs([jid])[0]
    assert d2.ingest(D.mock_answer(p["text"]), expected=p["ids"]) == {"acceptées": 1}


def test_arbre_coherent(model):
    """Chaque boîte est sous son parent (bug vu : une sous-boîte g1.7 rangée sous g3 en reprenant un ancien id)."""
    C = model["clusters"]
    for c, K in C.items():
        if K["parent"] and K["parent"].startswith("g"):
            assert c.startswith(K["parent"] + "."), (c, K["parent"])
        for x in K["children"]:
            assert C[x]["parent"] == c, (c, x)


def test_noms_suivent_le_contenu(model):
    """Un nom donné à un ensemble de fichiers revient à la boîte qui a ce contenu, même sous un autre identifiant."""
    big = max((c for c, K in model["clusters"].items() if len(K["children"]) >= 2 and c != "root"),
              key=lambda c: len(model["clusters"][c]["children"]))
    d = D.Describer(model, cache={})
    D.run(d, D.mock_answer, log=lambda *a: None)
    m2 = copy.deepcopy(model)
    kids = m2["clusters"][big]["children"]
    want = {x: d.box_name(x) for x in kids}
    # renommer les identifiants des sous-boîtes (comme une autre partition) : les noms doivent suivre
    ren = {x: x + "9" for x in kids}
    for f in m2["files"].values():
        f["path"] = [ren.get(c, c) for c in f["path"]]
    m2["clusters"] = {ren.get(c, c): dict(K, id=ren.get(c, c), children=[ren.get(x, x) for x in K["children"]])
                      for c, K in m2["clusters"].items()}
    D.apply_descriptions(m2, cache=d.cache)
    for x in kids:
        assert m2["clusters"][ren[x]]["name"] == want[x]
