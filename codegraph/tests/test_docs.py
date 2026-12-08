"""La doc dans le graphe (codegraph.docs), sur un petit dépôt écrit pour le test : sections, citations, noms
introuvables, renvois du code vers la doc, boîte de chaque doc, vérifications."""
from __future__ import annotations

from codegraph.docs import Docs, first_sentence, norm


def model(root):
    """Un modèle minimal : deux boîtes (moteur, outils) sous la racine."""
    files = {
        "pkg/moteur.py": {"path": ["root", "a", "a.1"], "rank": 1, "role": "cœur", "lines": 30},
        "pkg/plan.py": {"path": ["root", "a", "a.1"], "rank": 2, "role": "socle", "lines": 20},
        "outils/aide.py": {"path": ["root", "b"], "rank": 3, "role": "socle", "lines": 10},
    }
    syms = {
        "pkg/moteur.py::Moteur": {"n": "Moteur", "q": "Moteur", "k": "class", "f": "pkg/moteur.py", "l": 3, "e": 20},
        "pkg/moteur.py::Moteur.marche": {"n": "marche", "q": "Moteur.marche", "k": "method", "f": "pkg/moteur.py",
                                         "l": 5, "e": 9},
        "pkg/plan.py::PlanMixin._route": {"n": "_route", "q": "PlanMixin._route", "k": "method", "f": "pkg/plan.py",
                                          "l": 2, "e": 5},
        "outils/aide.py::aide": {"n": "aide", "q": "aide", "k": "function", "f": "outils/aide.py", "l": 1, "e": 2},
    }
    for i in range(5):                                # un nom très commun : step, dans cinq classes
        syms[f"outils/aide.py::C{i}.step"] = {"n": "step", "q": f"C{i}.step", "k": "method", "f": "outils/aide.py",
                                              "l": 3 + i, "e": 3 + i}
    clusters = {"root": {"parent": None, "n": 3}, "a": {"parent": "root", "n": 2}, "a.1": {"parent": "a", "n": 2},
                "b": {"parent": "root", "n": 1}}
    return {"meta": {"root": str(root), "rev": "abc"}, "files": files, "symbols": syms, "clusters": clusters}


def repo(tmp_path):
    w = lambda p, t: ((tmp_path / p).parent.mkdir(parents=True, exist_ok=True), (tmp_path / p).write_text(t, "utf8"))
    w("pkg/moteur.py", '"""Moteur. Voir pkg/MOTEUR.md."""\nVITESSE = 3\n\nclass Moteur:\n    def marche(self):\n        pass\n')
    w("pkg/plan.py", "class PlanMixin:\n    def _route(self):\n        pass\n")
    w("outils/aide.py", "def aide():\n    pass\n")
    w("pkg/MOTEUR.md", "# Le moteur\n\nIl avance pas à pas sur la grille. Puis il s'arrête.\n\n## Marche\n\n"
                       "`Moteur.marche` appelle `aide()` ; la vitesse est `moteur.VITESSE`.\n"
                       "Le tracé passe par `moteur._route`.\n\n## Ancien\n\n`Moteur.recule` a disparu.\n"
                       "`step` est partout.\n")
    w("docs/GUIDE.md", "# Guide\n\n| Quoi | Où |\n|---|---|\n| aide | `outils/aide.py` |\n| moteur | "
                       "[ici](../pkg/MOTEUR.md) |\n")
    w("docs/ORPHELIN.md", "# Rien\n\nAucun lien.\n")
    return tmp_path


def test_helpers():
    assert norm("docs/GUIDE.md", "../pkg/MOTEUR.md") == "pkg/MOTEUR.md"
    assert norm("docs/GUIDE.md", "./a/b.md") == "docs/a/b.md"
    assert first_sentence(["Il avance pas à pas sur la grille. Puis il s'arrête."]) == "Il avance pas à pas sur la grille."
    assert first_sentence(["| A | B |", "|---|---|", "| un | 1 |", "| deux | 2 |"]) == "tableau : un, deux"


def test_sections_and_citations(tmp_path):
    D = Docs(model(repo(tmp_path)), cache=None)
    assert set(D.docs) == {"pkg/MOTEUR.md", "docs/GUIDE.md", "docs/ORPHELIN.md"}
    m = D.docs["pkg/MOTEUR.md"]
    assert m["title"] == "Le moteur"
    marche = next(s for s in m["sections"] if s["h"] == "Marche")
    assert "pkg/moteur.py::Moteur.marche" in marche["syms"]
    assert "outils/aide.py::aide" in marche["syms"]
    assert "pkg/plan.py::PlanMixin._route" in marche["syms"]       # brain._x -> la méthode du mixin du dossier
    missing = {r for _, r in m["missing"]}
    assert "Moteur.recule" in missing                               # renommé ou supprimé : signalé
    assert "moteur.VITESSE" not in missing                          # constante du module : pas une fausse alerte
    assert not any("step" in r for r in missing)                    # nom trop commun : ni relié ni signalé
    g = D.docs["docs/GUIDE.md"]
    assert "outils/aide.py" in g["files"] and "pkg/MOTEUR.md" in g["docs_out"]
    assert "docs/GUIDE.md" in D.docs["pkg/MOTEUR.md"]["docs_in"]


def test_code_to_doc_and_boxes(tmp_path):
    D = Docs(model(repo(tmp_path)), cache=None)
    assert "pkg/moteur.py" in D.docs["pkg/MOTEUR.md"]["code_in"]    # renvoi du code vers la doc
    assert D.docs["pkg/MOTEUR.md"]["box"] == "a.1"                  # posée à côté de son code
    assert D.docs["docs/ORPHELIN.md"]["box"] == "root"
    hits = D.about({"pkg/moteur.py"}, {"pkg/moteur.py::Moteur.marche"})
    assert hits and hits[0][0]["h"] == "Marche"                     # la section la plus précise d'abord


def test_checks(tmp_path):
    D = Docs(model(repo(tmp_path)), cache=None)
    out = dict(D.checks(["pkg/moteur.py", "pkg/plan.py", "outils/aide.py"]))
    miss = next(v for k, v in out.items() if k.startswith("noms de code"))
    assert any("Moteur.recule" in x for x in miss)
    iso = next(v for k, v in out.items() if k.startswith("docs isolées"))
    assert iso == ["docs/ORPHELIN.md"]


def test_cache_roundtrip(tmp_path):
    root = repo(tmp_path)
    cache = tmp_path / "cache"
    cache.mkdir()
    a = Docs(model(root), cache=cache)
    b = Docs(model(root), cache=cache)                              # relu depuis le cache
    assert (cache / "docs.pickle").exists()
    assert {p: d["box"] for p, d in a.docs.items()} == {p: d["box"] for p, d in b.docs.items()}
    (root / "docs/GUIDE.md").write_text("# Guide\n\nRien.\n", "utf8")
    c = Docs(model(root), cache=cache)                              # une doc change : le cache est refait
    assert not c.docs["docs/GUIDE.md"]["files"]
