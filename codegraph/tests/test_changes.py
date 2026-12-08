"""Ce qui a changé (codegraph/changes.py) : sur un petit dépôt git jetable, fonctions ajoutées, modifiées,
supprimées, par commit et dans le travail en cours, et la fusion de plusieurs commits."""
import shutil
import subprocess

import pytest

from codegraph import changes as C

pytestmark = pytest.mark.skipif(shutil.which("git") is None, reason="git absent")

V1 = '''import os


class A:
    def keep(self):
        return 1

    def touch(self):
        return 1


class B:
    pass


def f():
    return 1
'''

V2 = '''import os


class A:
    def keep(self):
        return 1

    def touch(self):
        return 2


def f():
    return 1


def g():
    return 3
'''


def run(root, *args):
    subprocess.run(["git", "-C", str(root), *args], check=True, capture_output=True)


@pytest.fixture
def repo(tmp_path):
    run(tmp_path, "init", "-q")
    run(tmp_path, "config", "user.email", "t@t")
    run(tmp_path, "config", "user.name", "t")
    run(tmp_path, "config", "core.autocrlf", "false")
    (tmp_path / "m.py").write_text(V1, encoding="utf8")
    run(tmp_path, "add", ".")
    run(tmp_path, "commit", "-qm", "premier")
    (tmp_path / "m.py").write_text(V2, encoding="utf8")
    (tmp_path / "doc.md").write_text("# doc\n", encoding="utf8")
    run(tmp_path, "add", ".")
    run(tmp_path, "commit", "-qm", "second")
    return tmp_path


def test_commits_symbols(repo):
    cs = C.commits(repo, 5, cache_file=None)
    assert [c["title"] for c in cs] == ["second", "premier"]
    sec = cs[0]["files"]
    assert sec["m.py"]["st"] == "M"
    syms = sec["m.py"]["syms"]
    assert syms.get("A.touch") == "~" and syms.get("g") == "+" and syms.get("B") == "-"
    assert "A.keep" not in syms and "f" not in syms
    assert sec["doc.md"]["st"] == "A"
    first = cs[1]["files"]["m.py"]                       # le premier commit : tout est nouveau
    assert first["st"] == "A" and first["syms"].get("A") == "+"


def test_wip_and_untracked(repo):
    assert C.wip(repo) is None                          # rien en cours
    (repo / "m.py").write_text(V2.replace("return 3", "return 4"), encoding="utf8")
    (repo / "n.py").write_text("def h():\n    pass\n", encoding="utf8")
    w = C.wip(repo)
    assert w["id"] == "wip"
    assert w["files"]["m.py"]["syms"] == {"g": "~"}
    assert w["files"]["n.py"]["st"] == "A" and w["files"]["n.py"]["syms"].get("h") == "+"


def test_merge_keeps_last_word(repo):
    cs = C.commits(repo, 5, cache_file=None)
    m = C.merge(cs)                                      # du plus récent au plus ancien
    assert m["m.py"]["st"] == "A"                        # nouveau sur la plage
    assert m["m.py"]["syms"]["A.touch"] == "+"           # ajouté puis modifié : reste ajouté
    assert m["m.py"]["syms"]["B"] == "-"                 # ajouté puis supprimé


def test_cache_file(repo, tmp_path_factory):
    cache = tmp_path_factory.mktemp("c") / "cache.json"
    a = C.commits(repo, 5, cache_file=cache)
    assert cache.exists()
    b = C.commits(repo, 5, cache_file=cache)            # relu du cache : même résultat
    assert [x["files"] for x in a] == [x["files"] for x in b]
