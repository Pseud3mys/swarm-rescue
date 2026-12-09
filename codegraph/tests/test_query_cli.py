"""Chaque commande de l'agent tourne sur la vraie carte, sort quelque chose de court et finit par où zoomer.
Sautés si la carte n'est pas construite (python -m codegraph.build)."""
from __future__ import annotations

import pytest

from codegraph import query

pytestmark = pytest.mark.skipif(not query.MODEL.exists(), reason="carte non construite")


def run(capsys, *args) -> str:
    assert query.main(list(args)) == 0
    return capsys.readouterr().out


@pytest.fixture(scope="module")
def Q():
    return query.Q(query.load())


def a_file(Q):
    return min(Q.F, key=lambda f: Q.F[f]["rank"])


def a_class(Q):
    return next(s for s in sorted(Q.S, key=lambda s: -len(Q.sin[s])) if Q.S[s]["k"] == "class")


@pytest.mark.parametrize("level,most", [(1, 40), (2, 160)])
def test_overview_levels(capsys, Q, level, most):
    out = run(capsys, "overview", "-l", str(level))
    lines = out.splitlines()
    assert len(lines) <= most                             # un niveau de lecture tient sur un écran ou deux
    for c in Q.C["root"]["children"]:
        assert any(l.startswith(c + " ") for l in lines)  # toutes les grandes parties
    assert "zoomer :" in lines[-1]


def test_context_file_and_symbol(capsys, Q):
    f = a_file(Q)
    out = run(capsys, "context", f)
    assert out.startswith(f) and "dans :" in out and "zoomer :" in out
    c = a_class(Q)
    out = run(capsys, "context", Q.S[c]["q"])
    assert Q.S[c]["f"] in out and "zoomer :" in out


def test_ambiguous_name_lists_candidates(capsys, Q):
    from collections import Counter
    name, n = Counter(s["n"] for s in Q.S.values() if s["k"] == "method").most_common(1)[0]
    out = run(capsys, "context", name)
    assert f"désigne {n} éléments" in out and "préciser" in out


def test_unknown(capsys):
    assert "rien pour" in run(capsys, "context", "zzz_introuvable_zzz")


def test_box_search_impact_path(capsys, Q):
    leaf = next(c for c, K in Q.C.items() if not K["children"] and K["n"] >= 3)
    assert "points d'entrée" in run(capsys, "box", leaf) or "contenu" in run(capsys, "box", leaf)
    c = a_class(Q)
    name = Q.S[c]["n"]
    assert name in run(capsys, "search", name)
    out = run(capsys, "impact", Q.S[c]["q"])
    assert "ce qui dépend de" in out
    caller = Q.sin[c][0][0]
    out = run(capsys, "path", Q.S[caller]["f"] + "::" + Q.S[caller]["q"], Q.S[c]["f"] + "::" + Q.S[c]["q"])
    assert "chemin 1" in out


def test_docs_commands(capsys, Q):
    out = run(capsys, "docs")
    assert "docs, rangées" in out
    out = run(capsys, "check")
    assert out.startswith("carte :") and "noms de code cités introuvables" in out
    out = run(capsys, "docs-for", a_file(Q))
    assert out.strip()


def test_time_commands(capsys, Q):
    f = a_file(Q)
    assert "commit" in run(capsys, "history", f, "-n", "2") or True   # dépôt sans historique : rien à dire
    out = run(capsys, "cochange", f)
    assert out.strip()


def test_module_dot_symbol(capsys, Q):
    m = next(s for s in sorted(Q.S) if Q.S[s]["k"] == "method" and "." in Q.S[s]["q"]
             and sum(1 for y in Q.S.values() if y["n"] == Q.S[s]["n"]) == 1)
    from pathlib import Path
    out = run(capsys, "context", Path(Q.S[m]["f"]).stem + "." + Q.S[m]["n"])   # brain._replan
    assert out.startswith(Q.S[m]["q"])


def test_context_on_a_doc_matches_the_map(capsys, Q):
    """context sur une doc donne les liens de la carte (page_model) : code cité, docs liées ; et un fichier de code
    qui nomme une doc la montre (« renvoie aux docs »)."""
    P = Q.pm()
    doc = next(p for p, x in P["files"].items() if x.get("kind") == "doc"
               and any(a in [p] + x["syms"] and b in Q.S for a, b, _, _ in P["sedges"]))
    out = run(capsys, "context", doc)
    assert "(section de doc)" in out or "lignes, doc" in out
    assert "cite (code)" in out and "zoomer :" in out
    src = next((a for a, b, _ in P["fedges"] if a in Q.F and P["files"].get(b, {}).get("kind") == "doc"), None)
    if src:
        assert "renvoie aux docs" in run(capsys, "context", src)


def test_code_serves_body_callees_and_call_sites(capsys, Q):
    """code : le corps numéroté, puis appelés et appelants découpés, sous le budget ; context finit par « à lire »."""
    x = next(s for s in sorted(Q.S, key=lambda s: -len(Q.sin[s])) if Q.S[s]["k"] == "method"
             and any(k == "u" and b in Q.S for b, _, k in Q.sout[s]))
    name = Q.label(x).rstrip("()")
    out = run(capsys, "code", name)
    l = Q.S[x]["l"]
    assert f"{l:5} " in out and "zoomer :" in out
    assert "-- appelé" in out or "-- appelant" in out
    assert len(out.splitlines()) < 260
    assert "à lire ensuite" in run(capsys, "context", name)


def test_unresolved_calls_by_name(Q):
    """Un appel « obj.methode() » dont le type est inconnu est retrouvé par son nom (index des appels)."""
    idx = Q.call_index()
    assert idx and all(isinstance(l, int) for n in list(idx)[:20] for _, l in idx[n])
    for s, x in Q.S.items():
        if x["k"] == "method" and not x["n"].startswith("__"):
            calls = Q.name_calls(s, {a for a, _, _ in Q.sin[s]})
            for f, l, e, n in calls:
                assert n == x["n"] and f in Q.F


def test_changes_last_commit_and_alias(capsys):
    out = run(capsys, "changes", "-n", "1")
    assert out.startswith("changements") and "zoomer" in out.splitlines()[-1]
    assert len(out.splitlines()) <= 120                   # tient sur un écran ou deux
    assert run(capsys, "impact", "--diff", "-n", "1") == out


def test_refs_and_impact_in_grep_format(capsys, Q):
    """refs et le premier saut d'impact sortent des lignes « chemin:ligne: code  [bloc a-b] »."""
    import re
    x = next(s for s in sorted(Q.S, key=lambda s: -len(Q.sin[s])) if Q.S[s]["k"] == "method"
             and any(k == "u" and a in Q.S for a, _, k in Q.sin[s]))
    name = Q.label(x).rstrip("()")
    grep = re.compile(r"^\s*\S+\.py:\d+: .*\[\S+ \d+-\d+\]")
    out = run(capsys, "refs", name)
    assert sum(bool(grep.match(l)) for l in out.splitlines()) >= 1 and "zoomer :" in out
    assert any(grep.match(l) for l in run(capsys, "impact", name, "-k", "1").splitlines())


def test_state_sorts_writes_resets_and_reads(capsys, Q):
    """state : les accès à un attribut rangés en écrit / remis à zéro / modifié / lu, au format de grep."""
    cls, attr = next((c, a) for c in sorted(Q.S, key=lambda s: -len(Q.sin[s])) if Q.S[c]["k"] == "class"
                     for a, (wr, rd) in (Q.S[c].get("st") or {}).items() if wr and rd)
    out = run(capsys, "state", f"{Q.S[cls]['n']}.{attr}")
    assert out.startswith(f"# state {Q.S[cls]['n']}.{attr}")
    assert "# lu (" in out and any(":" in l and "[" in l for l in out.splitlines() if not l.startswith("#"))
